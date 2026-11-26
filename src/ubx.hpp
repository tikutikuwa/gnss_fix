#ifndef GNSS_FIX__UBX_HPP_
#define GNSS_FIX__UBX_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include "position.hpp"

namespace gnss_fix
{

/// @brief A decoded UBX frame header and its borrowed binary payload.
struct UbxMessage
{
  uint8_t group;
  uint8_t id;
  /// @brief Payload bytes excluding the UBX header and checksum.
  std::string_view payload;
};

/// @brief Frame and checksum UBX messages in a byte stream that may also carry NMEA.
class UbxStream
{
public:
  /// @brief Disposition of the most recent byte passed to push().
  /// @details `other` leaves the byte available to the NMEA parser. `consumed` covers
  /// partial and discarded UBX frames. `complete` indicates a checksum-valid frame.
  enum class Result {other, consumed, complete};

  /// @brief Feed one serial byte to the UBX framer.
  /// @param byte Next unsigned byte in wire order.
  /// @return Whether the byte was outside a UBX frame, consumed, or completed a frame.
  Result push(uint8_t byte);
  /// @brief View the frame just completed by push().
  /// @pre The most recent call to push() returned Result::complete.
  /// @return The decoded header and a payload view backed by this stream.
  /// @warning Use the payload before the next push() or destruction of the stream.
  UbxMessage message() const;

private:
  // NAV-SIG holds up to 255 signal records of 16 bytes each.
  std::array<uint8_t, 8 + 8 + 255 * 16> bytes_;
  std::size_t size_ = 0;
  std::size_t length_ = 0;
};

/// @brief NAV-PVT position and its GPS time of week in milliseconds.
struct NavigationPosition
{
  uint32_t tow;
  Position position;
};

/// @brief NAV-SIG correction and constellation data for one navigation epoch.
struct NavigationSignals
{
  /// @brief GPS time of week of this epoch, in milliseconds.
  uint32_t tow;
  bool clas_used = false;
  /// @brief NavSatStatus service bitmask for constellations with observations in use.
  uint16_t service = 0;
};

/// @brief Decode UBX-NAV-PVT, including the carrier-phase ambiguity state.
/// @param payload Bytes of a checksum-validated NAV-PVT payload.
/// @return Position and epoch, including a no-fix result when indicated by the receiver.
/// Returns std::nullopt for an unexpected payload size or out-of-range coordinates.
std::optional<NavigationPosition> parse_pvt(std::string_view payload);
/// @brief Decode UBX-NAV-SIG and identify observations that used CLAS corrections.
/// @param payload Bytes of a checksum-validated NAV-SIG payload.
/// @return Correction and constellation data for the epoch, or std::nullopt for an
/// unsupported payload version or inconsistent record count.
std::optional<NavigationSignals> parse_signals(std::string_view payload);
/// @brief Decode the epoch identifier from UBX-NAV-EOE.
/// @param payload Bytes of a checksum-validated NAV-EOE payload.
/// @return GPS time of week in milliseconds, or std::nullopt for an unexpected size.
std::optional<uint32_t> parse_end_of_epoch(std::string_view payload);
/// @brief Build a RAM-only UBX-CFG-VALSET frame for navigation output over USB.
/// @param disable_uart1_nmea Also disable UART1 NMEA output to free shared transmit
/// buffers on receivers with a congested UART1.
/// @return A complete wire frame that requests NAV-PVT, NAV-SIG, and NAV-EOE every epoch.
std::vector<uint8_t> usb_navigation_configuration(bool disable_uart1_nmea);

}  // namespace gnss_fix

#endif  // GNSS_FIX__UBX_HPP_
