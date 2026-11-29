#ifndef GNSS_FIX__NMEA_HPP_
#define GNSS_FIX__NMEA_HPP_

#include <optional>
#include <string_view>

#include "position.hpp"

namespace gnss_fix
{

/// @brief Decode a checksummed NMEA GGA sentence into a position and RTK state.
/// @param sentence Complete sentence from the leading dollar sign through the checksum.
/// A trailing carriage return is allowed. The line feed is omitted.
/// @return Decoded position, including a no-fix status for a valid sentence without a
/// usable fix. Returns std::nullopt for other sentence types or invalid input.
/// @details GGA quality 4 indicates RTK FIXED. Altitude is the sum of the stated
/// mean-sea-level altitude and geoid separation, in metres, when both are available.
/// Valid fixes with a positive, finite HDOP include approximated ENU covariance.
std::optional<Position> parse_gga(std::string_view sentence);

}  // namespace gnss_fix

#endif  // GNSS_FIX__NMEA_HPP_
