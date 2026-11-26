#ifndef GNSS_FIX__POSITION_HPP_
#define GNSS_FIX__POSITION_HPP_

#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace gnss_fix
{

/// @brief Position and RTK ambiguity state decoded from one receiver message.
struct Position
{
  /// @brief Geodetic position and fix status in ROS units.
  /// @details Missing coordinates are NaN. The node sets the header before publishing.
  sensor_msgs::msg::NavSatFix message;
  /// @brief True when the receiver reports fixed carrier-phase ambiguities.
  bool rtk_fixed = false;
};

}  // namespace gnss_fix

#endif  // GNSS_FIX__POSITION_HPP_
