// Degree and radian conversions.
#pragma once

#include <cmath>

namespace pkc {

inline double radians(double degrees) { return degrees * (M_PI / 180.0); }
inline double degrees(double radians) { return radians * (180.0 / M_PI); }

}  // namespace pkc
