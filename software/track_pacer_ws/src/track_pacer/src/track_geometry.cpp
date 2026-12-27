#include "track_pacer/track_geometry.hpp"

#include <cmath>

namespace track_pacer
{

TrackGeometry::TrackGeometry(double straight_length, double curve_radius, double lane_offset)
: straight_(straight_length),
  radius_(curve_radius + lane_offset)
{
  const double arc = kPi * radius_;  // one semicircular curve
  length_ = 2.0 * straight_ + 2.0 * arc;
  s1_ = straight_;        // end of straight 1
  s2_ = s1_ + arc;        // end of curve 1
  s3_ = s2_ + straight_;  // end of straight 2
  // s3_ + arc == length_
}

PathPoint TrackGeometry::pointAt(double s) const
{
  s = std::fmod(s, length_);
  if (s < 0.0) {
    s += length_;
  }

  PathPoint p;
  if (s < s1_) {
    // Straight 1: (-S/2, -R) heading north (+x)
    p.x = -0.5 * straight_ + s;
    p.y = -radius_;
    p.yaw = 0.0;
  } else if (s < s2_) {
    // Curve 1: centre (+S/2, 0), theta from -pi/2 to +pi/2
    const double theta = -kPi / 2.0 + (s - s1_) / radius_;
    p.x = 0.5 * straight_ + radius_ * std::cos(theta);
    p.y = radius_ * std::sin(theta);
    p.yaw = theta + kPi / 2.0;  // tangent direction (-sin, cos)
  } else if (s < s3_) {
    // Straight 2: (+S/2, +R) heading south (-x)
    const double u = s - s2_;
    p.x = 0.5 * straight_ - u;
    p.y = radius_;
    p.yaw = kPi;
  } else {
    // Curve 2: centre (-S/2, 0), theta from +pi/2 to +3pi/2
    const double theta = kPi / 2.0 + (s - s3_) / radius_;
    p.x = -0.5 * straight_ + radius_ * std::cos(theta);
    p.y = radius_ * std::sin(theta);
    p.yaw = theta + kPi / 2.0;
  }

  // Normalise yaw into (-pi, pi]
  p.yaw = std::atan2(std::sin(p.yaw), std::cos(p.yaw));
  return p;
}

}  // namespace track_pacer

