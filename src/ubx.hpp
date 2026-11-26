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

/// @brief Timing and velocity from a single NAV-PVT solution.
struct NavigationMetadata
{
  std::optional<int64_t> utc_ns;
  std::optional<std::array<double, 3>> velocity_enu;
};

/// @brief NAV-PVT position and its GPS time of week in milliseconds.
struct NavigationPosition
{
  uint32_t tow;
  Position position;
  NavigationMetadata metadata;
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

/// @brief A valid position covariance matrix in row-major ENU order.
struct NavigationCovariance
{
  uint32_t tow;
  std::array<double, 9> position_enu;
};

/// @brief Raw receiver status for one differential correction input message.
struct CorrectionInput
{
  uint8_t protocol;
  uint8_t error_status;
  uint8_t use_status;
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
/// @brief Convert a valid UBX-NAV-COV position matrix from NED to ENU.
/// @return Covariance and epoch, or std::nullopt for an invalid matrix or payload.
std::optional<NavigationCovariance> parse_covariance(std::string_view payload);
/// @brief Decode the protocol, error, and usage fields of a UBX-RXM-COR message.
std::optional<CorrectionInput> parse_correction_input(std::string_view payload);
/// @brief Decode the epoch identifier from UBX-NAV-EOE.
/// @param payload Bytes of a checksum-validated NAV-EOE payload.
/// @return GPS time of week in milliseconds, or std::nullopt for an unexpected size.
std::optional<uint32_t> parse_end_of_epoch(std::string_view payload);
/// @brief Build a RAM-only UBX-CFG-VALSET frame for navigation output over USB.
/// @param disable_uart1_nmea Also disable UART1 NMEA output to free shared transmit
/// buffers on receivers with a congested UART1.
/// @return A complete wire frame that requests NAV-PVT, NAV-SIG, and NAV-EOE every epoch.
std::vector<uint8_t> usb_navigation_configuration(bool disable_uart1_nmea);
/// @brief Request NAV-COV over USB in a separate RAM write for firmware compatibility.
std::vector<uint8_t> usb_covariance_configuration();
/// @brief Request RXM-COR over USB in a separate RAM write for firmware compatibility.
std::vector<uint8_t> usb_correction_configuration();

}  // namespace gnss_fix

#endif  // GNSS_FIX__UBX_HPP_
