#ifndef TRACK_PACER__TRACK_GEOMETRY_HPP_
#define TRACK_PACER__TRACK_GEOMETRY_HPP_

namespace track_pacer
{

inline constexpr double kPi = 3.14159265358979323846;

/// A single point on the pacing path, expressed in the PX4 local NED frame.
/// z is handled by the node (constant flight altitude), so only 2D is kept.
struct PathPoint
{
  double x{0.0};    // north [m]
  double y{0.0};    // east  [m]
  double yaw{0.0};  // tangent heading: atan2(east, north) [rad, clockwise-positive from north]
};

/// Standard IAAF 400 m athletics oval.
///
///   length = 2 * straight + 2 * pi * radius
///   default: 2 * 84.39 m + 2 * pi * 36.80 m = 168.78 + 231.22 = 400.00 m
///
/// The arc-length parameter s runs counter-clockwise (as seen from above,
/// with north pointing up) starting at the beginning of the first straight:
///
///   segment 0: [0, S)              south straight  (-S/2, -R) -> (+S/2, -R)
///   segment 1: [S, S + pi R)       curve around (+S/2, 0), angle -pi/2 -> +pi/2
///   segment 2: [S + pi R, 2S+piR)  north straight  (+S/2, +R) -> (-S/2, +R)
///   segment 3: [.., length)        curve around (-S/2, 0), angle +pi/2 -> 3pi/2
///
class TrackGeometry
{
public:
  /// @param straight_length  length of one straightaway [m]  (IAAF: 84.39)
  /// @param curve_radius     curb-side curve radius [m]        (IAAF: 36.50)
  /// @param lane_offset      outward offset from the curb [m]  (lane 1: 0.30)
  TrackGeometry(double straight_length, double curve_radius, double lane_offset);

  double length() const {return length_;}
  double radius() const {return radius_;}
  double straightLength() const {return straight_;}

  /// Point + tangent heading at arc length s. s wraps automatically,
  /// so any value (also negative or larger than the lap) is valid.
  PathPoint pointAt(double s) const;

private:
  double straight_;   // straightaway length [m]
  double radius_;     // curve radius including lane offset [m]
  double length_;     // total lap length [m]
  double s1_, s2_, s3_;  // cumulative arc-length boundaries of the segments
};

}  // namespace track_pacer

#endif  // TRACK_PACER__TRACK_GEOMETRY_HPP_

