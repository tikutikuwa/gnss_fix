#include <asm/termbits.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

#include "nmea.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ubx.hpp"

namespace gnss_fix
{
namespace
{

constexpr char default_port[] =
  "/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00";
constexpr std::size_t max_sentence_length = 256;

/// @brief Own a Linux file descriptor and close it on scope exit.
class FileDescriptor
{
public:
  /// @brief Take ownership of a descriptor returned by a system call.
  /// @param fd System call result. A negative value is treated as a failure.
  /// @param operation Description included in the system error on failure.
  /// @throws std::system_error If fd is negative, using the current errno.
  FileDescriptor(int fd, const char * operation)
  : fd_(fd)
  {
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), operation);
    }
  }

  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor & operator=(const FileDescriptor &) = delete;

  ~FileDescriptor() {::close(fd_);}

  int get() const {return fd_;}

private:
  int fd_;
};

void check_system_call(int result, const char * operation)
{
  if (result < 0) {
    throw std::system_error(errno, std::generic_category(), operation);
  }
}

/// @brief Take an advisory lock and configure the receiver port for raw 8N1 input.
/// @throws std::system_error If locking the port or applying its settings fails.
void configure_serial(int fd, unsigned int baud)
{
  check_system_call(::flock(fd, LOCK_EX | LOCK_NB), "Lock serial port");

  // Linux termios2 supports custom baud rates in addition to the standard ones.
  termios2 settings{};
  check_system_call(::ioctl(fd, TCGETS2, &settings), "Get serial settings");
  settings.c_iflag = 0;
  settings.c_oflag = 0;
  settings.c_lflag = 0;
  settings.c_cflag = BOTHER | CLOCAL | CREAD | CS8;
  settings.c_ispeed = settings.c_ospeed = baud;
  settings.c_cc[VMIN] = 1;
  settings.c_cc[VTIME] = 0;
  check_system_call(::ioctl(fd, TCSETS2, &settings), "Set serial settings");
}

int wait_for_events(pollfd * descriptors, nfds_t count, int timeout_ms)
{
  int result;
  do {
    result = ::poll(descriptors, count, timeout_ms);
  } while (result < 0 && errno == EINTR);
  check_system_call(result, "Wait for serial input");
  return result;
}

/// @brief Write the receiver configuration request to the open serial port.
/// @return True when all request bytes were written. Receiver acceptance is determined
/// by the subsequent navigation output.
bool enable_usb_navigation_messages(int fd, bool disable_uart1_nmea)
{
  const auto configuration = usb_navigation_configuration(disable_uart1_nmea);
  std::size_t sent = 0;
  while (sent < configuration.size()) {
    const auto count = ::write(fd, configuration.data() + sent, configuration.size() - sent);
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count <= 0) {
      return false;
    }
    sent += static_cast<std::size_t>(count);
  }
  return true;
}

/// @brief A publishable position and evidence of CLAS use for its navigation epoch.
struct RoutedPosition
{
  Position position;
  bool clas_used = false;
};

/// @brief Decode interleaved UBX and NMEA data for one serial connection.
/// @details NAV-PVT and NAV-SIG are associated by GPS time of week at NAV-EOE.
/// A buffered GGA can provide a position when the UBX epoch is unavailable.
class NavigationStream
{
public:
  /// @param requested_ubx Whether to initially wait for a UBX epoch after receiving GGA.
  explicit NavigationStream(bool requested_ubx)
  : wait_for_epoch_(requested_ubx)
  {
    sentence_.reserve(max_sentence_length);
  }

  /// @brief Consume a serial byte and return a position when one is ready to publish.
  /// @return A completed sample, or std::nullopt while collecting more data.
  std::optional<RoutedPosition> push(uint8_t byte)
  {
    const auto ubx_result = ubx_.push(byte);
    if (ubx_result != UbxStream::Result::other) {
      sentence_.clear();
      if (ubx_result == UbxStream::Result::complete) {
        return process_ubx(ubx_.message());
      }
      return std::nullopt;
    }

    if (byte == '$') {
      sentence_.assign(1, '$');
    } else if (byte == '\n') {
      auto gga = parse_gga(sentence_);
      sentence_.clear();
      if (gga) {
        return process_gga(std::move(*gga));
      }
    } else if (!sentence_.empty()) {
      if (sentence_.size() == max_sentence_length) {
        sentence_.clear();
      } else {
        sentence_.push_back(static_cast<char>(byte));
      }
    }
    return std::nullopt;
  }

  /// @brief Give the serial poll loop the time remaining before the GGA fallback.
  /// @return Timeout in milliseconds. Returns -1 to wait indefinitely when no GGA is pending.
  int poll_timeout_ms() const
  {
    if (!gga_) {
      return -1;
    }
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(
      gga_deadline_ - Clock::now());
    return timeout.count() > 0 ? static_cast<int>(timeout.count()) : 0;
  }

  /// @brief Release a buffered GGA after the 100 ms wait for UBX data has expired.
  /// @return The fallback sample when due, or std::nullopt while it is absent or pending.
  std::optional<RoutedPosition> expire_gga()
  {
    if (!gga_ || Clock::now() < gga_deadline_) {
      return std::nullopt;
    }
    RoutedPosition result{std::move(*gga_)};
    gga_.reset();
    wait_for_epoch_ = false;
    nmea_forwarded_ = true;
    return result;
  }

private:
  using Clock = std::chrono::steady_clock;

  std::optional<RoutedPosition> process_gga(Position position)
  {
    if (!wait_for_epoch_) {
      nmea_forwarded_ = true;
      return RoutedPosition{std::move(position)};
    }

    // EOE follows the NMEA sentences for this epoch. If UBX is unavailable,
    // forward the GGA after a bounded wait and resume streaming NMEA directly.
    std::optional<RoutedPosition> previous;
    if (gga_) {
      previous = RoutedPosition{std::move(*gga_)};
      nmea_forwarded_ = false;
    }
    gga_ = std::move(position);
    gga_deadline_ = Clock::now() + std::chrono::milliseconds(100);
    return previous;
  }

  std::optional<RoutedPosition> process_ubx(const UbxMessage & message)
  {
    if (message.group != 0x01) {
      return std::nullopt;
    }
    switch (message.id) {
      case 0x07:  // NAV-PVT
        pvt_ = parse_pvt(message.payload);
        break;
      case 0x43:  // NAV-SIG
        signals_ = parse_signals(message.payload);
        break;
      case 0x61:  // NAV-EOE
        if (auto tow = parse_end_of_epoch(message.payload)) {
          return finish_epoch(*tow);
        }
        break;
      default:
        break;
    }
    return std::nullopt;
  }

  /// @brief Resolve an end-of-epoch marker and clear state before collecting the next epoch.
  /// @details A CLAS observation is attributed only to a position with the same GPS time
  /// of week. A GGA previously forwarded for the epoch suppresses a second publication.
  std::optional<RoutedPosition> finish_epoch(uint32_t tow)
  {
    std::optional<RoutedPosition> result;
    if (pvt_ && pvt_->tow == tow) {
      wait_for_epoch_ = true;
      if (!nmea_forwarded_) {
        const bool have_signals = signals_ && signals_->tow == tow;
        if (have_signals) {
          pvt_->position.message.status.service = signals_->service;
        }
        result = RoutedPosition{
          std::move(pvt_->position), have_signals && signals_->clas_used
        };
      }
    } else if (gga_ && !nmea_forwarded_) {
      result = RoutedPosition{std::move(*gga_)};
    }

    nmea_forwarded_ = false;
    gga_.reset();
    pvt_.reset();
    signals_.reset();
    return result;
  }

  UbxStream ubx_;
  std::string sentence_;
  std::optional<Position> gga_;
  Clock::time_point gga_deadline_{};
  std::optional<NavigationPosition> pvt_;
  std::optional<NavigationSignals> signals_;
  bool wait_for_epoch_;
  bool nmea_forwarded_ = false;
};

}  // namespace

/// @brief Read a serial GNSS receiver and publish sensor_msgs/msg/NavSatFix samples.
/// @details Each sample goes to exactly one relative ROS topic.
/// - `gnss` carries samples without an RTK FIXED solution.
/// - `gnss/fix` carries RTK FIXED samples without confirmed CLAS use.
/// - `gnss/clas` carries RTK FIXED samples with confirmed CLAS use in the same epoch.
///
/// Read-only startup parameters are `port` (receiver device), `baud` (serial baud rate,
/// 115200 by default), `frame_id` (antenna frame, default `gps_link`),
/// `configure_ubx_usb` (request UBX output in receiver RAM, default true), and
/// `disable_uart1_nmea` (suppress UART1 NMEA as part of that request, default false).
class GnssFixNode : public rclcpp::Node
{
public:
  /// @brief Declare parameters, create publishers, and start the serial reader thread.
  GnssFixNode()
  : Node("gnss_fix"),
    stop_event_(::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK), "Create serial shutdown event")
  {
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    port_ = declare_parameter<std::string>("port", default_port, read_only);
    baud_ = declare_parameter<std::int64_t>("baud", 115200, read_only);
    frame_id_ = declare_parameter<std::string>("frame_id", "gps_link", read_only);
    configure_ubx_usb_ = declare_parameter<bool>("configure_ubx_usb", true, read_only);
    read_only.description =
      "Disable receiver UART1 NMEA output in RAM when configuring UBX over USB";
    disable_uart1_nmea_ = declare_parameter<bool>("disable_uart1_nmea", false, read_only);
    gnss_ = create_publisher<sensor_msgs::msg::NavSatFix>("gnss", 10);
    fixed_ = create_publisher<sensor_msgs::msg::NavSatFix>("gnss/fix", 10);
    clas_ = create_publisher<sensor_msgs::msg::NavSatFix>("gnss/clas", 10);
    reader_ = std::thread(&GnssFixNode::read_loop, this);
  }

  /// @brief Wake and join the serial reader before destroying its ROS publishers.
  ~GnssFixNode() override
  {
    while (::eventfd_write(stop_event_.get(), 1) < 0 && errno == EINTR) {
    }
    reader_.join();
  }

private:
  void read_loop()
  {
    const auto context = get_node_base_interface()->get_context();
    rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    while (rclcpp::ok(context)) {
      try {
        if (baud_ <= 0 || baud_ > std::numeric_limits<unsigned int>::max()) {
          throw std::invalid_argument("Baud rate is out of range");
        }
        const FileDescriptor serial(
          ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC), "Open serial port");
        configure_serial(serial.get(), static_cast<unsigned int>(baud_));
        const bool requested_ubx = configure_ubx_usb_ &&
          enable_usb_navigation_messages(serial.get(), disable_uart1_nmea_);
        if (configure_ubx_usb_ && !requested_ubx) {
          RCLCPP_WARN(get_logger(), "Could not request UBX navigation messages on %s", port_.c_str());
        }
        RCLCPP_INFO(get_logger(), "Reading GNSS from %s", port_.c_str());
        read_serial(serial.get(), requested_ubx);
        return;
      } catch (const std::exception & error) {
        if (!rclcpp::ok(context)) {
          return;
        }
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000, "Cannot read %s: %s", port_.c_str(), error.what());
      }

      pollfd stop{stop_event_.get(), POLLIN, 0};
      if (wait_for_events(&stop, 1, 1000) != 0) {
        return;
      }
    }
  }

  /// @brief Stamp a decoded position and publish it according to its RTK and CLAS state.
  void publish(RoutedPosition & result)
  {
    auto & message = result.position.message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    if (!result.position.rtk_fixed) {
      gnss_->publish(message);
    } else if (result.clas_used) {
      clas_->publish(message);
    } else {
      fixed_->publish(message);
    }
  }

  /// @brief Decode and publish positions until shutdown or a serial error.
  /// @details Waits for serial input or a shutdown event and uses a timed wait only
  /// while a GGA fallback is pending.
  void read_serial(int fd, bool requested_ubx)
  {
    pollfd events[] = {{stop_event_.get(), POLLIN, 0}, {fd, POLLIN, 0}};
    std::array<uint8_t, 4096> data;
    NavigationStream stream(requested_ubx);

    for (;;) {
      if (auto fallback = stream.expire_gga()) {
        publish(*fallback);
      }
      if (wait_for_events(events, 2, stream.poll_timeout_ms()) == 0) {
        continue;
      }
      if (events[0].revents != 0) {
        return;
      }
      if ((events[1].revents & POLLIN) == 0) {
        throw std::runtime_error("Serial device disconnected");
      }

      const auto count = ::read(fd, data.data(), data.size());
      if (count < 0 && (errno == EAGAIN || errno == EINTR)) {
        continue;
      }
      if (count < 0) {
        throw std::system_error(errno, std::generic_category(), "Read serial port");
      }
      if (count == 0) {
        throw std::runtime_error("Serial device disconnected");
      }
      for (ssize_t i = 0; i < count; ++i) {
        if (auto position = stream.push(data[i])) {
          publish(*position);
        }
      }
    }
  }

  FileDescriptor stop_event_;
  std::string port_;
  std::int64_t baud_;
  std::string frame_id_;
  bool configure_ubx_usb_;
  bool disable_uart1_nmea_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fixed_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr clas_;
  std::thread reader_;
};

}  // namespace gnss_fix

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gnss_fix::GnssFixNode>());
  rclcpp::shutdown();
}
