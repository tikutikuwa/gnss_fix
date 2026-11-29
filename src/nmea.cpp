#include "nmea.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>

namespace gnss_fix
{
namespace
{

using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;

constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
constexpr double gga_error_scale_m = 5.0;
constexpr double gga_min_horizontal_stddev_m = 1.0;
constexpr double gga_vertical_stddev_ratio = 2.0;

template<typename T>
bool parse_number(std::string_view field, T & value)
{
  if (!field.empty() && field.front() == '+') {
    field.remove_prefix(1);
  }
  if (field.empty()) {
    return false;
  }
  const auto end = field.data() + field.size();
  const auto result = std::from_chars(field.data(), end, value);
  return result.ec == std::errc{} && result.ptr == end;
}

bool valid_checksum(std::string_view sentence, std::size_t separator)
{
  if (sentence[separator] != '*') {
    return false;
  }

  unsigned int expected = 0;
  const auto end = sentence.data() + sentence.size();
  const auto result = std::from_chars(sentence.data() + separator + 1, end, expected, 16);
  if (result.ec != std::errc{} || result.ptr != end) {
    return false;
  }

  unsigned int checksum = 0;
  for (const unsigned char byte : sentence.substr(1, separator - 1)) {
    if (byte < ' ' || byte > '~') {
      return false;
    }
    checksum ^= byte;
  }
  return checksum == expected;
}

std::optional<double> coordinate(
  std::string_view value, std::string_view hemisphere, std::size_t degree_digits,
  char positive, char negative, double limit)
{
  if (value.size() < degree_digits + 2 || hemisphere.size() != 1 ||
    (hemisphere.front() != positive && hemisphere.front() != negative))
  {
    return std::nullopt;
  }

  int degrees = 0;
  double minutes = 0.0;
  if (!parse_number(value.substr(0, degree_digits), degrees) ||
    !parse_number(value.substr(degree_digits), minutes) ||
    degrees < 0 || !(minutes >= 0.0 && minutes < 60.0))
  {
    return std::nullopt;
  }

  const double angle = degrees + minutes / 60.0;
  if (angle > limit) {
    return std::nullopt;
  }
  return hemisphere.front() == negative ? -angle : angle;
}

int8_t fix_status(int quality)
{
  switch (quality) {
    case 1:
    case 2:  // GGA quality 2 does not distinguish SBAS from other differential fixes.
      return NavSatStatus::STATUS_FIX;
    case 4:
    case 5:
      return NavSatStatus::STATUS_GBAS_FIX;
    default:
      return NavSatStatus::STATUS_NO_FIX;
  }
}

uint16_t service(std::string_view talker)
{
  if (talker == "GP") {
    return NavSatStatus::SERVICE_GPS;
  }
  if (talker == "GL") {
    return NavSatStatus::SERVICE_GLONASS;
  }
  if (talker == "GA") {
    return NavSatStatus::SERVICE_GALILEO;
  }
  if (talker == "GB" || talker == "BD") {
    return NavSatStatus::SERVICE_COMPASS;
  }
  return 0;
}

}  // namespace

std::optional<Position> parse_gga(std::string_view sentence)
{
  while (!sentence.empty() && sentence.back() == '\r') {
    sentence.remove_suffix(1);
  }
  if (sentence.size() < 10 || sentence.front() != '$' || sentence.substr(3, 4) != "GGA," ||
    sentence[1] < 'A' || sentence[1] > 'Z' || sentence[2] < 'A' || sentence[2] > 'Z')
  {
    return std::nullopt;
  }

  const auto checksum_separator = sentence.size() - 3;
  if (!valid_checksum(sentence, checksum_separator)) {
    return std::nullopt;
  }

  std::array<std::string_view, 13> fields;
  auto payload = sentence.substr(7, checksum_separator - 7);
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const auto comma = payload.find(',');
    fields[i] = payload.substr(0, comma);
    if (comma == std::string_view::npos) {
      if (i + 1 != fields.size()) {
        return std::nullopt;
      }
      break;
    }
    payload.remove_prefix(comma + 1);
  }

  int quality = 0;
  if (!parse_number(fields[5], quality)) {
    return std::nullopt;
  }

  Position position;
  position.rtk_fixed = quality == 4;
  auto & fix = position.message;
  fix.status.status = fix_status(quality);
  fix.status.service = service(sentence.substr(1, 2));
  fix.latitude = fix.longitude = fix.altitude = unknown;
  fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  if (fix.status.status == NavSatStatus::STATUS_NO_FIX) {
    return position;
  }

  const auto latitude = coordinate(fields[1], fields[2], 2, 'N', 'S', 90.0);
  const auto longitude = coordinate(fields[3], fields[4], 3, 'E', 'W', 180.0);
  if (!latitude || !longitude) {
    return std::nullopt;
  }
  fix.latitude = *latitude;
  fix.longitude = *longitude;

  double altitude_msl = 0.0;
  double geoid_separation = 0.0;
  if (fields[9] == "M" && fields[11] == "M" &&
    parse_number(fields[8], altitude_msl) && parse_number(fields[10], geoid_separation))
  {
    const double ellipsoid_height = altitude_msl + geoid_separation;
    if (std::isfinite(ellipsoid_height)) {
      fix.altitude = ellipsoid_height;
    }
  }

  double hdop = 0.0;
  if (parse_number(fields[7], hdop) && std::isfinite(hdop) && hdop > 0.0) {
    const double horizontal_stddev =
      std::max(gga_min_horizontal_stddev_m, hdop * gga_error_scale_m);
    const double horizontal_variance = horizontal_stddev * horizontal_stddev;
    // GGA has no VDOP. Use a larger uncertainty for the vertical axis.
    const double vertical_stddev = gga_vertical_stddev_ratio * horizontal_stddev;
    const double vertical_variance = vertical_stddev * vertical_stddev;
    if (std::isfinite(vertical_variance)) {
      fix.position_covariance[0] = horizontal_variance;
      fix.position_covariance[4] = horizontal_variance;
      fix.position_covariance[8] = vertical_variance;
      fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    }
  }
  return position;
}

}  // namespace gnss_fix
