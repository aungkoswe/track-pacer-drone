#ifndef TRACK_PACER__PACER_NODE_HPP_
#define TRACK_PACER__PACER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "track_pacer/track_geometry.hpp"

namespace track_pacer
{

/// ROS 2 offboard controller that paces a PX4 multicopter around a standard
/// 400 m athletics oval in SITL (Gazebo), communicating over uXRCE-DDS.
///
/// Publishes OffboardControlMode + TrajectorySetpoint (position + velocity
/// feed-forward + yaw) at a fixed rate, streams setpoints before switching
/// to OFFBOARD, arms the vehicle, flies to the start corner and then paces
/// laps at a constant ground speed derived from the target lap time.
///
/// Extra telemetry for later milestones:
///   ~/progress          [0..1] fraction of the current lap
///   ~/cross_track_error current distance to the ideal path [m]
///   ~/lap_times         list of completed lap durations [s]
///   ~/land              std_srvs/Trigger - stop pacing and land
class PacerNode : public rclcpp::Node
{
public:
  explicit PacerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class State { Init, ToStart, Track, Land, Done };

  // --- MAVLink command ids (subset used in Phase 1) ---
  static constexpr uint16_t kCmdDoSetMode = 176;    // MAV_CMD_DO_SET_MODE
  static constexpr uint16_t kCmdArmDisarm = 4001;   // MAV_CMD_COMPONENT_ARM_DISARM
  static constexpr uint16_t kCmdNavLand = 21;       // MAV_CMD_NAV_LAND
  static constexpr float kArmValue = 1.0f;
  static constexpr float kDisarmValue = 0.0f;

  // --- px4_msgs numeric constants (used directly to stay decoupled) ---
  static constexpr uint8_t kArmingStateDisarmed = 1;  // VehicleStatus.arming_state
  static constexpr uint8_t kArmingStateArmed = 2;
  static constexpr uint8_t kCmdResultAccepted = 0;    // VehicleCommandAck.result

  void loadParameters();
  void recomputeDerived();

  void controlLoop();
  void requestOffboardAndArm();
  void publishOffboardControlMode();
  void publishSetpoint(
    double x, double y, double z,
    const std::array<double, 2> & vel_xy, double yaw);
  void publishVehicleCommand(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);

  void onLocalPosition(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void onVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void onCommandAck(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg);
  void onLandService(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // --- geometry / mission parameters ---
  std::unique_ptr<TrackGeometry> track_;
  double straight_{84.39};        // straightaway length [m]
  double curve_radius_{36.50};    // curb-side curve radius [m]
  double lane_offset_{0.30};      // outward offset -> lane-1 = exactly 400.00 m
  double altitude_{5.0};          // flight altitude AGL [m] (NED z = -altitude_)
  double target_lap_time_{60.0};  // seconds per 400 m lap
  double max_speed_{18.0};        // clamp for the derived cruise speed [m/s]
  double loop_rate_{50.0};        // offboard stream rate [Hz]
  double start_delay_{12.0};      // wait before requesting OFFBOARD [s]
  double fly_to_start_speed_{8.0};// unused for position-only transit (cruise limit)
  int laps_{0};                   // number of laps, 0 = pace forever
  bool clockwise_{false};         // false = counter-clockwise (standard races)

  double speed_{6.67};            // derived: lap length / target lap time [m/s]

  // --- runtime state ---
  State state_{State::Init};
  rclcpp::Time t_start_;
  rclcpp::Time last_tick_;
  rclcpp::Time last_cmd_time_;
  rclcpp::Time lap_start_;
  rclcpp::Time land_sent_at_;

  double s_{0.0};                 // arc length travelled on the current lap
  int lap_count_{0};
  std::vector<float> lap_times_;
  double cte_sum_{0.0};
  double cte_max_{0.0};
  int cte_n_{0};

  bool offboard_ack_{false};
  bool arm_ack_{false};
  bool land_sent_{false};

  px4_msgs::msg::VehicleLocalPosition local_pos_;
  bool have_local_pos_{false};
  px4_msgs::msg::VehicleStatus status_;
  bool have_status_{false};

  // --- ROS interfaces ---
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr progress_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cte_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr lap_times_pub_;

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_pos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr command_ack_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace track_pacer

#endif  // TRACK_PACER__PACER_NODE_HPP_

