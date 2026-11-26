#include "ubx.hpp"

#include <cstdint>
#include <limits>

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

std::optional<uint32_t> parse_end_of_epoch(std::string_view payload)
{
  if (payload.size() != 4) {
    return std::nullopt;
  }
  return read_u32(payload, 0);
}

std::vector<uint8_t> usb_navigation_configuration(bool disable_uart1_nmea)
{
  constexpr std::array<uint32_t, 4> keys = {
    0x10780001U,  // CFG-USBOUTPROT-UBX
    0x20910009U,  // CFG-MSGOUT-UBX_NAV_PVT_USB
    0x20910348U,  // CFG-MSGOUT-UBX_NAV_SIG_USB
    0x20910162U,  // CFG-MSGOUT-UBX_NAV_EOE_USB
  };
  // UBX-CFG-VALSET, RAM layer only. Enable each message every navigation epoch.
  std::vector<uint8_t> packet = {sync_first, sync_second, 0x06, 0x8a, 0, 0, 0, 1, 0, 0};
  packet.reserve(header_size + 4 + 5 * (keys.size() + 1) + checksum_size);
  const auto append_item = [&packet](uint32_t key, uint8_t value) {
      for (unsigned int shift = 0; shift < 32; shift += 8) {
        packet.push_back(static_cast<uint8_t>(key >> shift));
      }
      packet.push_back(value);
    };
  for (const auto key : keys) {
    append_item(key, 1);
  }
  if (disable_uart1_nmea) {
    // The receiver shares transmit buffers across ports. An overloaded UART1 can block USB.
    append_item(0x10740002U, 0);  // CFG-UART1OUTPROT-NMEA
  }
  packet[4] = static_cast<uint8_t>(packet.size() - header_size);
  const auto sum = checksum(packet.data() + 2, packet.data() + packet.size());
  packet.insert(packet.end(), sum.begin(), sum.end());
  return packet;
}

}  // namespace gnss_fix
