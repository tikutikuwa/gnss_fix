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
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nmea.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "ubx.hpp"

namespace gnss_fix
{
namespace
{

using SteadyClock = std::chrono::steady_clock;
using NavSatFix = sensor_msgs::msg::NavSatFix;
using NavSatStatus = sensor_msgs::msg::NavSatStatus;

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
bool write_configuration(int fd, const std::vector<uint8_t> & configuration)
{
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
  bool matching_nav_sig = false;
  NavigationMetadata metadata{};
};

/// @brief Most recent correction input report and its receipt times.
struct CorrectionObservation
{
  CorrectionInput input;
  SteadyClock::time_point received;
  int64_t stamp_ros_ns;
};

/// @brief Decode interleaved UBX and NMEA data for one serial connection.
/// @details NAV-PVT and NAV-SIG are associated by GPS time of week at NAV-EOE.
/// A buffered GGA can provide a position when the UBX epoch is unavailable.
class NavigationStream
{
public:
  /// @param requested_ubx Whether to initially wait for a UBX epoch after receiving GGA.
  /// @param clock ROS clock used for the local receipt time of complete messages.
  NavigationStream(bool requested_ubx, rclcpp::Clock::SharedPtr clock)
  : clock_(std::move(clock)), wait_for_epoch_(requested_ubx)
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

  /// @brief Last valid NAV-SIG reception on this connection, measured by the steady clock.
  SteadyClock::time_point last_nav_sig() const {return last_nav_sig_;}

  /// @brief Latest RXM-COR observation on this connection, if available.
  const std::optional<CorrectionObservation> & correction_input() const
  {
    return correction_input_;
  }

  /// @brief Give the serial poll loop the time remaining before the GGA fallback.
  /// @return Timeout in milliseconds. Returns -1 to wait indefinitely when no GGA is pending.
  int poll_timeout_ms() const
  {
    if (!gga_) {
      return -1;
    }
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(
      gga_deadline_ - SteadyClock::now());
    return timeout.count() > 0 ? static_cast<int>(timeout.count()) : 0;
  }

  /// @brief Release a buffered GGA after the 100 ms wait for UBX data has expired.
  /// @return The fallback sample when due, or std::nullopt while it is absent or pending.
  std::optional<RoutedPosition> expire_gga()
  {
    if (!gga_ || SteadyClock::now() < gga_deadline_) {
      return std::nullopt;
    }
    RoutedPosition result{std::move(*gga_)};
    gga_.reset();
    wait_for_epoch_ = false;
    nmea_forwarded_ = true;
    return result;
  }

private:
  std::optional<RoutedPosition> process_gga(Position position)
  {
    position.message.header.stamp = clock_->now();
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
    gga_deadline_ = SteadyClock::now() + std::chrono::milliseconds(100);
    return previous;
  }

  std::optional<RoutedPosition> process_ubx(const UbxMessage & message)
  {
    if (message.group == 0x02 && message.id == 0x34) {  // RXM-COR
      if (auto input = parse_correction_input(message.payload)) {
        correction_input_ = CorrectionObservation{
          *input, SteadyClock::now(), clock_->now().nanoseconds()
        };
      }
      return std::nullopt;
    }
    if (message.group != 0x01) {
      return std::nullopt;
    }
    switch (message.id) {
      case 0x07:  // NAV-PVT
        pvt_ = parse_pvt(message.payload);
        if (pvt_) {
          pvt_->position.message.header.stamp = clock_->now();
        }
        break;
      case 0x36:  // NAV-COV
        covariance_ = parse_covariance(message.payload);
        break;
      case 0x43:  // NAV-SIG
        signals_ = parse_signals(message.payload);
        if (signals_) {
          last_nav_sig_ = SteadyClock::now();
        }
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
        auto & fix = pvt_->position.message;
        if (have_signals) {
          fix.status.service = signals_->service;
        }
        if (covariance_ && covariance_->tow == tow && std::isfinite(fix.altitude)) {
          fix.position_covariance = covariance_->position_enu;
          fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_KNOWN;
        }
        result = RoutedPosition{
          std::move(pvt_->position), have_signals && signals_->clas_used, have_signals,
          std::move(pvt_->metadata)
        };
      }
    } else if (gga_ && !nmea_forwarded_) {
      result = RoutedPosition{std::move(*gga_)};
    }

    nmea_forwarded_ = false;
    gga_.reset();
    pvt_.reset();
    covariance_.reset();
    signals_.reset();
    return result;
  }

  rclcpp::Clock::SharedPtr clock_;
  UbxStream ubx_;
  std::string sentence_;
  std::optional<Position> gga_;
  SteadyClock::time_point gga_deadline_{};
  std::optional<NavigationPosition> pvt_;
  std::optional<NavigationCovariance> covariance_;
  std::optional<NavigationSignals> signals_;
  SteadyClock::time_point last_nav_sig_{};
  std::optional<CorrectionObservation> correction_input_;
  bool wait_for_epoch_;
  bool nmea_forwarded_ = false;
};

/// @brief Snapshot of the serial connection and the most recent position.
struct ReceiverStatus
{
  bool connected = false;
  std::string error;
  SteadyClock::time_point last_input{};
  SteadyClock::time_point last_position{};
  SteadyClock::time_point last_nav_sig{};
  std::optional<CorrectionObservation> correction_input;
  uint64_t position_count = 0;
  int64_t position_stamp_ns = 0;
  const char * fix_mode = "unknown";
  bool valid_position = false;
  bool matching_nav_sig = false;
  bool clas_used = false;
};

const char * fix_mode(const RoutedPosition & result)
{
  const auto status = result.position.message.status.status;
  if (status < NavSatStatus::STATUS_FIX) {
    return "no_fix";
  }
  if (result.position.rtk_fixed) {
    return result.clas_used ? "clas_fixed" : "rtk_fixed";
  }
  return status == NavSatStatus::STATUS_GBAS_FIX ? "rtk_float" : "gnss";
}

const char * correction_protocol(uint8_t protocol)
{
  switch (protocol) {
    case 1:
      return "rtcm3";
    case 2:
      return "spartn";
    case 29:
      return "spartn_l_band";
    case 30:
      return "qzss_l6";
    default:
      return "unknown";
  }
}

const char * correction_usage(uint8_t use_status)
{
  switch (use_status) {
    case 1:
      return "not_used";
    case 2:
      return "used";
    default:
      return "unknown";
  }
}

double age_seconds(SteadyClock::time_point now, SteadyClock::time_point last)
{
  if (last == SteadyClock::time_point{}) {
    return -1.0;
  }
  return std::chrono::duration<double>(now - last).count();
}

}  // namespace

/// @brief Read a serial GNSS receiver and publish sensor_msgs/msg/NavSatFix samples.
/// @details Each sample goes to exactly one of the three classification topics.
/// - `gnss` carries samples without an RTK FIXED solution.
/// - `gnss/fix` carries RTK FIXED samples without confirmed CLAS use.
/// - `gnss/clas` carries RTK FIXED samples with confirmed CLAS use in the same epoch.
/// `gnss/best` also carries every sample with a valid position.
/// `gnss/velocity` carries valid 3D velocity in local ENU, and `gnss/time_reference`
/// pairs valid receiver UTC with the local receipt time.
///
/// Read-only startup parameters are `port` (receiver device), `baud` (serial baud rate,
/// 115200 by default), `frame_id` (antenna frame, default `gps_link`),
/// `configure_ubx_usb` (request UBX output in receiver RAM, default true), and
/// `disable_uart1_nmea` (suppress UART1 NMEA as part of that request, default false).
/// `diagnostics_timeout` sets the stale threshold in seconds, with a default of 2.0.
/// `velocity_frame_id` names the ENU velocity frame, with a default of `gnss_enu`.
class GnssFixNode : public rclcpp::Node
{
public:
  /// @brief Declare parameters, create publishers, and start the serial reader thread.
  GnssFixNode()
  : Node("gnss_fix"),
    stop_event_(::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK), "Create serial shutdown event"),
    diagnostics_(this)
  {
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    port_ = declare_parameter<std::string>("port", default_port, read_only);
    baud_ = declare_parameter<std::int64_t>("baud", 115200, read_only);
    frame_id_ = declare_parameter<std::string>("frame_id", "gps_link", read_only);
    velocity_frame_id_ = declare_parameter<std::string>(
      "velocity_frame_id", "gnss_enu", read_only);
    configure_ubx_usb_ = declare_parameter<bool>("configure_ubx_usb", true, read_only);
    read_only.description =
      "Disable receiver UART1 NMEA output in RAM when configuring UBX over USB";
    disable_uart1_nmea_ = declare_parameter<bool>("disable_uart1_nmea", false, read_only);
    read_only.description = "Report data as stale after this many seconds";
    diagnostics_timeout_ = declare_parameter<double>("diagnostics_timeout", 2.0, read_only);
    if (!std::isfinite(diagnostics_timeout_) || diagnostics_timeout_ <= 0.0) {
      throw std::invalid_argument("diagnostics_timeout must be finite and positive");
    }

    gnss_ = create_publisher<NavSatFix>("gnss", 10);
    fixed_ = create_publisher<NavSatFix>("gnss/fix", 10);
    clas_ = create_publisher<NavSatFix>("gnss/clas", 10);
    best_ = create_publisher<NavSatFix>("gnss/best", 10);
    velocity_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("gnss/velocity", 10);
    time_reference_ = create_publisher<sensor_msgs::msg::TimeReference>("gnss/time_reference", 10);
    diagnostics_.setHardwareID(port_);
    diagnostics_.add(std::string(get_fully_qualified_name()) + "/receiver", this,
      &GnssFixNode::diagnose);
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
        const bool requested_ubx = configure_ubx_usb_ && configure_usb(serial.get());
        set_connection(true);
        RCLCPP_INFO(get_logger(), "Reading GNSS from %s", port_.c_str());
        read_serial(serial.get(), requested_ubx);
        return;
      } catch (const std::exception & error) {
        if (!rclcpp::ok(context)) {
          return;
        }
        set_connection(false, error.what());
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000, "Cannot read %s: %s", port_.c_str(), error.what());
      }

      pollfd stop{stop_event_.get(), POLLIN, 0};
      if (wait_for_events(&stop, 1, 1000) != 0) {
        return;
      }
    }
  }

  bool configure_usb(int fd)
  {
    if (!write_configuration(fd, usb_navigation_configuration(disable_uart1_nmea_))) {
      RCLCPP_WARN(get_logger(), "Could not request UBX navigation messages on %s", port_.c_str());
      return false;
    }
    // Firmware that does not know an optional message will reject only that write.
    if (!write_configuration(fd, usb_covariance_configuration())) {
      RCLCPP_WARN(get_logger(), "Could not request UBX-NAV-COV on %s", port_.c_str());
    }
    if (!write_configuration(fd, usb_correction_configuration())) {
      RCLCPP_WARN(get_logger(), "Could not request UBX-RXM-COR on %s", port_.c_str());
    }
    return true;
  }

  /// @brief Publish position and available metadata using the position's local receipt stamp.
  void publish(RoutedPosition & result)
  {
    auto & message = result.position.message;
    message.header.frame_id = frame_id_;
    if (!result.position.rtk_fixed) {
      gnss_->publish(message);
    } else if (result.clas_used) {
      clas_->publish(message);
    } else {
      fixed_->publish(message);
    }
    const bool valid_position = message.status.status >= NavSatStatus::STATUS_FIX;
    if (valid_position) {
      best_->publish(message);
    }
    if (result.metadata.velocity_enu) {
      geometry_msgs::msg::Vector3Stamped velocity;
      velocity.header.stamp = message.header.stamp;
      velocity.header.frame_id = velocity_frame_id_;
      velocity.vector.x = (*result.metadata.velocity_enu)[0];
      velocity.vector.y = (*result.metadata.velocity_enu)[1];
      velocity.vector.z = (*result.metadata.velocity_enu)[2];
      velocity_->publish(velocity);
    }
    if (result.metadata.utc_ns) {
      sensor_msgs::msg::TimeReference reference;
      reference.header.stamp = message.header.stamp;
      reference.time_ref = rclcpp::Time(*result.metadata.utc_ns, RCL_SYSTEM_TIME);
      reference.source = "u-blox NAV-PVT UTC";
      time_reference_->publish(reference);
    }

    const auto arrival = SteadyClock::now();
    const std::lock_guard<std::mutex> lock(receiver_mutex_);
    receiver_.last_position = arrival;
    receiver_.position_stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
    ++receiver_.position_count;
    receiver_.fix_mode = fix_mode(result);
    receiver_.valid_position = valid_position;
    receiver_.matching_nav_sig = result.matching_nav_sig;
    receiver_.clas_used = result.clas_used;
  }

  void set_connection(bool connected, std::string error = {})
  {
    const std::lock_guard<std::mutex> lock(receiver_mutex_);
    auto count = receiver_.position_count;
    receiver_ = ReceiverStatus{};
    receiver_.position_count = count;
    receiver_.connected = connected;
    receiver_.error = std::move(error);
  }

  /// @brief Publish connection health, position output rate, and available correction evidence.
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    ReceiverStatus snapshot;
    {
      const std::lock_guard<std::mutex> lock(receiver_mutex_);
      snapshot = receiver_;
    }
    const auto sample_time = SteadyClock::now();
    const double elapsed = age_seconds(sample_time, rate_sample_time_);
    const double rate = elapsed > 0.0 ?
      (snapshot.position_count - last_position_count_) / elapsed : 0.0;
    last_position_count_ = snapshot.position_count;
    rate_sample_time_ = sample_time;

    const double input_age = age_seconds(sample_time, snapshot.last_input);
    const double position_age = age_seconds(sample_time, snapshot.last_position);
    const double sig_age = age_seconds(sample_time, snapshot.last_nav_sig);
    const bool fresh_sig = sig_age >= 0.0 && sig_age <= diagnostics_timeout_;
    status.add("connected", snapshot.connected);
    status.add("serial_age_s", input_age);
    status.add("position_age_s", position_age);
    status.add("position_stamp_ros_ns", position_age >= 0.0 ?
      std::to_string(snapshot.position_stamp_ns) : "unavailable");
    status.add("position_rate_hz", snapshot.connected ? rate : 0.0);
    status.add("fix_mode", snapshot.fix_mode);
    status.add("nav_sig_age_s", sig_age);
    status.add("nav_sig_recent", fresh_sig);
    status.add("matching_nav_sig", snapshot.matching_nav_sig);
    status.add("clas_used", snapshot.clas_used);
    status.add("serial_error", snapshot.error);
    const auto & correction = snapshot.correction_input;
    const double correction_age = correction ? age_seconds(sample_time, correction->received) : -1.0;
    status.add("correction_input_age_s", correction_age);
    status.add("correction_input_recent",
      correction_age >= 0.0 && correction_age <= diagnostics_timeout_);
    status.add("correction_input_stamp_ros_ns", correction ?
      std::to_string(correction->stamp_ros_ns) : "unavailable");
    status.add("correction_input_protocol", correction ?
      correction_protocol(correction->input.protocol) : "unavailable");
    status.add("correction_input_usage", correction ?
      correction_usage(correction->input.use_status) : "unavailable");
    status.add("correction_input_error_status", correction ?
      std::to_string(correction->input.error_status) : "unavailable");

    if (!snapshot.connected) {
      if (snapshot.error.empty()) {
        status.summary(DiagnosticStatus::WARN, "Waiting for serial connection");
      } else {
        status.summary(DiagnosticStatus::ERROR, snapshot.error);
      }
    } else if (input_age < 0.0 || input_age > diagnostics_timeout_) {
      status.summary(DiagnosticStatus::STALE, "No recent serial data");
    } else if (position_age < 0.0 || position_age > diagnostics_timeout_) {
      status.summary(DiagnosticStatus::STALE, "No recent GNSS position message");
    } else if (!snapshot.valid_position) {
      status.summary(DiagnosticStatus::WARN, "Receiver has no position fix");
    } else if (configure_ubx_usb_ && (!fresh_sig || !snapshot.matching_nav_sig)) {
      status.summary(DiagnosticStatus::WARN, "Position received without matching NAV-SIG");
    } else {
      status.summary(DiagnosticStatus::OK, "GNSS position stream active");
    }
  }

  /// @brief Decode and publish positions until shutdown or a serial error.
  /// @details Waits for serial input or a shutdown event and uses a timed wait only
  /// while a GGA fallback is pending.
  void read_serial(int fd, bool requested_ubx)
  {
    pollfd events[] = {{stop_event_.get(), POLLIN, 0}, {fd, POLLIN, 0}};
    std::array<uint8_t, 4096> data;
    NavigationStream stream(requested_ubx, get_clock());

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
      const auto input_time = SteadyClock::now();
      for (ssize_t i = 0; i < count; ++i) {
        if (auto position = stream.push(data[i])) {
          publish(*position);
        }
      }
      const std::lock_guard<std::mutex> lock(receiver_mutex_);
      receiver_.last_input = input_time;
      receiver_.last_nav_sig = stream.last_nav_sig();
      receiver_.correction_input = stream.correction_input();
    }
  }

  FileDescriptor stop_event_;
  std::string port_;
  std::int64_t baud_;
  std::string frame_id_;
  std::string velocity_frame_id_;
  bool configure_ubx_usb_;
  bool disable_uart1_nmea_;
  double diagnostics_timeout_;
  rclcpp::Publisher<NavSatFix>::SharedPtr gnss_;
  rclcpp::Publisher<NavSatFix>::SharedPtr fixed_;
  rclcpp::Publisher<NavSatFix>::SharedPtr clas_;
  rclcpp::Publisher<NavSatFix>::SharedPtr best_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr time_reference_;
  std::mutex receiver_mutex_;
  ReceiverStatus receiver_;
  SteadyClock::time_point rate_sample_time_ = SteadyClock::now();
  uint64_t last_position_count_ = 0;
  diagnostic_updater::Updater diagnostics_;
  std::thread reader_;
};

}  // namespace gnss_fix

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gnss_fix::GnssFixNode>());
  rclcpp::shutdown();
}
