#include "ubx.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <limits>
#include <utility>

namespace gnss_fix
{
namespace
{

using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;

constexpr uint8_t sync_first = 0xb5;
constexpr uint8_t sync_second = 0x62;
constexpr std::size_t header_size = 6;
constexpr std::size_t checksum_size = 2;

std::array<uint8_t, checksum_size> checksum(const uint8_t * begin, const uint8_t * end)
{
  uint8_t a = 0;
  uint8_t b = 0;
  for (auto it = begin; it != end; ++it) {
    a += *it;
    b += a;
  }
  return {a, b};
}

uint32_t read_u32(std::string_view bytes, std::size_t offset)
{
  uint32_t value = 0;
  for (unsigned int i = 0; i < 4; ++i) {
    value |= static_cast<uint32_t>(static_cast<uint8_t>(bytes[offset + i])) << (i * 8);
  }
  return value;
}

int64_t read_i32(std::string_view bytes, std::size_t offset)
{
  const auto value = read_u32(bytes, offset);
  return (value & 0x80000000U) == 0 ? value : static_cast<int64_t>(value) - 0x100000000LL;
}

double read_float32(std::string_view bytes, std::size_t offset)
{
  static_assert(sizeof(float) == sizeof(uint32_t) && std::numeric_limits<float>::is_iec559);
  const auto bits = read_u32(bytes, offset);
  float result;
  std::memcpy(&result, &bits, sizeof(result));
  return result;
}

std::optional<int64_t> parse_utc(std::string_view payload)
{
  constexpr uint8_t valid_and_resolved = 0x07;
  if ((static_cast<uint8_t>(payload[11]) & valid_and_resolved) != valid_and_resolved) {
    return std::nullopt;
  }

  const auto year = static_cast<uint8_t>(payload[4]) |
    (static_cast<unsigned int>(static_cast<uint8_t>(payload[5])) << 8);
  const auto month = static_cast<uint8_t>(payload[6]);
  const auto day = static_cast<uint8_t>(payload[7]);
  const auto hour = static_cast<uint8_t>(payload[8]);
  const auto minute = static_cast<uint8_t>(payload[9]);
  const auto second = static_cast<uint8_t>(payload[10]);
  const auto nanoseconds = read_i32(payload, 16);
  constexpr int64_t nanoseconds_per_second = 1000000000;
  // A ROS Time value cannot uniquely represent a leap second.
  if (year < 1980 || year > 2038 || month < 1 || month > 12 || day < 1 || day > 31 ||
    hour > 23 || minute > 59 || second > 59 ||
    nanoseconds < -nanoseconds_per_second || nanoseconds > nanoseconds_per_second)
  {
    return std::nullopt;
  }

  std::tm calendar{};
  calendar.tm_year = static_cast<int>(year) - 1900;
  calendar.tm_mon = month - 1;
  calendar.tm_mday = day;
  calendar.tm_hour = hour;
  calendar.tm_min = minute;
  calendar.tm_sec = second;
  const auto unix_seconds = ::timegm(&calendar);
  // timegm normalizes impossible dates. Publish only an actual receiver date.
  if (unix_seconds < 0 || calendar.tm_mday != day || calendar.tm_mon != month - 1 ||
    calendar.tm_year != static_cast<int>(year) - 1900)
  {
    return std::nullopt;
  }

  // The signed fractional second may move the result into the adjacent civil second.
  const auto utc_ns = static_cast<int64_t>(unix_seconds) * nanoseconds_per_second + nanoseconds;
  if (utc_ns / nanoseconds_per_second > std::numeric_limits<int32_t>::max()) {
    return std::nullopt;
  }
  return utc_ns;
}

uint16_t constellation(uint8_t gnss_id)
{
  switch (gnss_id) {
    case 0:
      return NavSatStatus::SERVICE_GPS;
    case 2:
      return NavSatStatus::SERVICE_GALILEO;
    case 3:
      return NavSatStatus::SERVICE_COMPASS;
    case 6:
      return NavSatStatus::SERVICE_GLONASS;
    default:
      return 0;
  }
}

}  // namespace

UbxStream::Result UbxStream::push(uint8_t byte)
{
  if (size_ == 1 && byte != sync_second) {
    size_ = 0;
  }
  if (size_ == 0 && byte != sync_first) {
    return Result::other;
  }

  bytes_[size_++] = byte;
  if (size_ == header_size) {
    length_ = header_size + bytes_[4] + (static_cast<std::size_t>(bytes_[5]) << 8) +
      checksum_size;
    if (length_ > bytes_.size()) {
      size_ = 0;
      return Result::consumed;
    }
  }
  if (size_ < header_size || size_ != length_) {
    return Result::consumed;
  }

  size_ = 0;
  const auto end = bytes_.data() + length_ - checksum_size;
  const auto expected = checksum(bytes_.data() + 2, end);
  return end[0] == expected[0] && end[1] == expected[1] ?
         Result::complete : Result::consumed;
}

UbxMessage UbxStream::message() const
{
  return {
    bytes_[2], bytes_[3],
    {reinterpret_cast<const char *>(bytes_.data() + header_size),
      length_ - header_size - checksum_size}
  };
}

std::optional<NavigationPosition> parse_pvt(std::string_view payload)
{
  if (payload.size() != 92) {
    return std::nullopt;
  }

  NavigationPosition navigation;
  navigation.tow = read_u32(payload, 0);
  navigation.metadata.utc_ns = parse_utc(payload);
  auto & message = navigation.position.message;
  message.status.status = NavSatStatus::STATUS_NO_FIX;
  message.latitude = message.longitude = message.altitude =
    std::numeric_limits<double>::quiet_NaN();
  message.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;

  const auto type = static_cast<uint8_t>(payload[20]);
  const auto flags = static_cast<uint8_t>(payload[21]);
  const auto flags3 = static_cast<uint8_t>(payload[78]);
  if (type < 2 || type > 4 || (flags & 1U) == 0 || (flags3 & 1U) != 0) {
    return navigation;
  }

  const double longitude = read_i32(payload, 24) * 1e-7;
  const double latitude = read_i32(payload, 28) * 1e-7;
  if (latitude < -90.0 || latitude > 90.0 || longitude < -180.0 || longitude > 180.0) {
    return std::nullopt;
  }

  const auto carrier_solution = flags >> 6;
  navigation.position.rtk_fixed = carrier_solution == 2;
  message.status.status = (carrier_solution == 1 || carrier_solution == 2) ?
    NavSatStatus::STATUS_GBAS_FIX : NavSatStatus::STATUS_FIX;
  message.longitude = longitude;
  message.latitude = latitude;
  if (type != 2) {
    message.altitude = read_i32(payload, 32) * 1e-3;
    navigation.metadata.velocity_enu = std::array<double, 3>{
      read_i32(payload, 52) * 1e-3,
      read_i32(payload, 48) * 1e-3,
      -read_i32(payload, 56) * 1e-3,
    };

    const double horizontal_accuracy = read_u32(payload, 40) * 1e-3;
    const double vertical_accuracy = read_u32(payload, 44) * 1e-3;
    if (horizontal_accuracy > 0.0 && vertical_accuracy > 0.0) {
      message.position_covariance[0] = horizontal_accuracy * horizontal_accuracy;
      message.position_covariance[4] = message.position_covariance[0];
      message.position_covariance[8] = vertical_accuracy * vertical_accuracy;
      message.position_covariance_type = NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    }
  }
  return navigation;
}

std::optional<NavigationSignals> parse_signals(std::string_view payload)
{
  constexpr std::size_t prefix_size = 8;
  constexpr std::size_t record_size = 16;
  if (payload.size() < prefix_size || payload[4] != 0 ||
    payload.size() != prefix_size + static_cast<uint8_t>(payload[5]) * record_size)
  {
    return std::nullopt;
  }

  NavigationSignals result{read_u32(payload, 0)};
  constexpr uint8_t clas_source = 8;
  constexpr uint8_t pseudorange_used = 1U << 3;
  constexpr uint8_t carrier_used = 1U << 4;
  constexpr uint8_t pseudorange_correction_used = 1U << 6;
  constexpr uint8_t carrier_correction_used = 1U << 7;
  for (std::size_t offset = prefix_size; offset < payload.size(); offset += record_size) {
    const auto correction_source = static_cast<uint8_t>(payload[offset + 8]);
    const auto flags = static_cast<uint8_t>(payload[offset + 10]);
    if ((flags & (pseudorange_used | carrier_used)) != 0) {
      result.service |= constellation(static_cast<uint8_t>(payload[offset]));
    }
    const auto corrected = [&](uint8_t used, uint8_t correction) {
        return (flags & (used | correction)) == (used | correction);
      };
    result.clas_used |= correction_source == clas_source &&
      (corrected(pseudorange_used, pseudorange_correction_used) ||
      corrected(carrier_used, carrier_correction_used));
  }
  return result;
}

std::optional<NavigationCovariance> parse_covariance(std::string_view payload)
{
  if (payload.size() != 64 || payload[4] != 0 || payload[5] != 1) {
    return std::nullopt;
  }

  const double nn = read_float32(payload, 16);
  const double ne = read_float32(payload, 20);
  const double nd = read_float32(payload, 24);
  const double ee = read_float32(payload, 28);
  const double ed = read_float32(payload, 32);
  const double dd = read_float32(payload, 36);
  const std::array<double, 9> enu = {ee, ne, -ed, ne, nn, -nd, -ed, -nd, dd};
  if (ee <= 0.0 || nn <= 0.0 || dd <= 0.0 ||
    !std::all_of(enu.begin(), enu.end(), [](double value) {return std::isfinite(value);}))
  {
    return std::nullopt;
  }
  return NavigationCovariance{read_u32(payload, 0), enu};
}

std::optional<CorrectionInput> parse_correction_input(std::string_view payload)
{
  if (payload.size() != 12 || payload[0] != 1) {
    return std::nullopt;
  }
  const auto flags = read_u32(payload, 4);
  return CorrectionInput{
    static_cast<uint8_t>(flags & 0x1fU),
    static_cast<uint8_t>((flags >> 5) & 0x03U),
    static_cast<uint8_t>((flags >> 7) & 0x03U),
  };
}

std::optional<uint32_t> parse_end_of_epoch(std::string_view payload)
{
  if (payload.size() != 4) {
    return std::nullopt;
  }
  return read_u32(payload, 0);
}

namespace
{

using ConfigItem = std::pair<uint32_t, uint8_t>;

std::vector<uint8_t> ram_configuration(const std::vector<ConfigItem> & items)
{
  // UBX-CFG-VALSET with the RAM layer selected. All requested values are one byte.
  std::vector<uint8_t> packet = {sync_first, sync_second, 0x06, 0x8a, 0, 0, 0, 1, 0, 0};
  packet.reserve(header_size + 4 + 5 * items.size() + checksum_size);
  for (const auto & [key, value] : items) {
    for (unsigned int shift = 0; shift < 32; shift += 8) {
      packet.push_back(static_cast<uint8_t>(key >> shift));
    }
    packet.push_back(value);
  }
  packet[4] = static_cast<uint8_t>(packet.size() - header_size);
  const auto sum = checksum(packet.data() + 2, packet.data() + packet.size());
  packet.insert(packet.end(), sum.begin(), sum.end());
  return packet;
}

}  // namespace

std::vector<uint8_t> usb_navigation_configuration(bool disable_uart1_nmea)
{
  std::vector<ConfigItem> items = {
    {0x10780001U, 1},  // CFG-USBOUTPROT-UBX
    {0x20910009U, 1},  // CFG-MSGOUT-UBX_NAV_PVT_USB
    {0x20910348U, 1},  // CFG-MSGOUT-UBX_NAV_SIG_USB
    {0x20910162U, 1},  // CFG-MSGOUT-UBX_NAV_EOE_USB
  };
  if (disable_uart1_nmea) {
    // The receiver shares transmit buffers across ports. An overloaded UART1 can block USB.
    items.emplace_back(0x10740002U, 0);  // CFG-UART1OUTPROT-NMEA
  }
  return ram_configuration(items);
}

std::vector<uint8_t> usb_covariance_configuration()
{
  return ram_configuration({{0x20910086U, 1}});  // CFG-MSGOUT-UBX_NAV_COV_USB
}

std::vector<uint8_t> usb_correction_configuration()
{
  return ram_configuration({{0x209106b9U, 1}});  // CFG-MSGOUT-UBX_RXM_COR_USB
}

}  // namespace gnss_fix
