/****************************************************************************
 * track_pacer pacer_node — v11 FINAL (field-hardened failsafe handling)
 * FULLY CORRECTED, drop-in replacement. Control logic (geometry, pacing,
 * 50 Hz stream, live parameters, land service) is UNCHANGED from v10.
 *
 * v11 WHAT'S NEW (2026-12-27) — fixes proven necessary by the 6-lap field
 *   flight (laps 1-6 all 59.99-60.01 s):
 *
 *   1. BATTERY FAILSAFE TRIGGER WIDENED — the ~3.6 min OFFBOARD-vs-LOITER
 *      fight is fixed. That flight proved v10's trigger was too narrow:
 *      PX4 activated its low-battery failsafe and kept rejecting OFFBOARD
 *      re-entry for minutes while failsafe_flags showed
 *      battery_warning = 0 (NONE) and battery_unhealthy = false — neither
 *      v10 log line ("simulated battery is draining", "PX4 battery failsafe
 *      active") ever printed. The actual trigger was
 *      battery_low_remaining_time (estimated remaining flight time under
 *      race-pace load). v11 now lands on ANY battery-related failsafe input:
 *        battery_warning >= LOW(1)  OR  battery_low_remaining_time  OR
 *        battery_unhealthy
 *      while in ToStart/Track. Rationale: a battery warning while pacing IS
 *      the end of the session — land gracefully with margin instead of
 *      fighting PX4's failsafe state machine (it always wins).
 *      In SITL, prevent the whole scenario up front:
 *          pxh> param set SIM_BAT_DRAIN 0 && param save
 *
 *   2. CAUSE-AGNOSTIC PERSISTENT-OUTAGE LANDING (safety net): if PX4 refuses
 *      OFFBOARD re-entry CONTINUOUSLY for failsafe_land_timeout seconds
 *      (new parameter, default 5.0 s, valid range 2..60) while in
 *      ToStart/Track, the node stops re-requesting OFFBOARD and lands.
 *      Why 5 s is safe: the same field flight measured every transient
 *      outage at 0.4-2.1 s (those are handled by the v10 freeze logic below
 *      and lap times stayed honest), so 5 s = 2.4x margin. Anything longer
 *      is a failsafe PX4 will not release (battery, RC, EKF, ...), and
 *      spamming DO_SET_MODE against it is exactly the wrong behaviour.
 *
 *   3. /pacer_node/lap_times history is capped at the LAST 100 laps so the
 *      Float32MultiArray can never grow unbounded during long sessions.
 *
 * v10 WHAT'S NEW (2026-12-27) — flight-verified, kept unchanged:
 *   1. subscribes to /fmu/out/failsafe_flags (v1.14 topic id 80, confirmed
 *      in the boot log) for battery awareness + one-shot SIM_BAT_DRAIN hint.
 *   2. HONEST LAP TIMING, NO CHASE SPRINT: the reference arc-length s and
 *      the lap timer advance ONLY while nav_state == 14 (OFFBOARD). During
 *      an outage the target point freezes and the lap timer pauses —
 *      field-verified: lap 5 took 63.05 s wall-clock = 60.01 s of pacing +
 *      3.04 s of paused outages (0.4 s + 2.1 s + sub-tick flaps), and the
 *      reported lap time was still 60.01 s. Prints "reference frozen ... lap
 *      timer paused" / "OFFBOARD recovered after X s" around every outage.
 *
 * v9 WHAT'S NEW (2026-12-27) — flight-verified, kept unchanged:
 *   1. /pacer_node/lap_times (std_msgs/Float32MultiArray): one entry per
 *      completed lap = seconds of reference (wall-clock) lap time, published
 *      on lap completion AND refreshed every 5 s (empty at startup so echo
 *      attaches immediately).
 *   2. /pacer_node/cross_track_error (std_msgs/Float32): signed error in
 *      metres vs. the reference point, 10 Hz while pacing, POSITIVE = right
 *      of the track in the direction of travel.
 *   3. /pacer_node/land (std_srvs/Trigger): graceful landing through the
 *      flight-proven doLand() path (hold + NAV_LAND retry every 5 s until
 *      disarmed). Idempotent; rejected while still on the ground in Init.
 *   4. LIVE PARAMETERS (on-set callback, apply immediately):
 *        ros2 param set /pacer_node target_lap_time 59.0   -> speed = 400/59
 *        ros2 param set /pacer_node altitude 8.0
 *        ros2 param set /pacer_node laps 3                 -> land after lap 3
 *        ros2 param set /pacer_node laps 0                 -> pace indefinitely
 *        ros2 param set /pacer_node failsafe_land_timeout 8.0   (2..60 s)
 *      Ranges: target_lap_time [22.2, 600] s (400/22.2 = 18 m/s safety
 *      clamp), altitude [1, 50] m, laps [0, 10000]. Invalid values are
 *      REJECTED with a reason; the flight continues unchanged. NOTE:
 *      ros2 param set values are NOT persisted — a node restart falls back
 *      to the launch-time values from track_params.yaml.
 *
 * v8 (2026-12-26) — THE REAL ARM FIX: PX4 v1.14 defines
 *   VEHICLE_CMD_COMPONENT_ARM_DISARM = 400 (not 4001). Command 4001 does
 *   not exist, so PX4 answered UNSUPPORTED and never armed. 400 is
 *   byte-equivalent to the pxh shell's 'commander arm'. Also adds the
 *   duplicate-publisher self-check at startup.
 *
 * Everything below v8 is flight-proven and unchanged:
 *   - canonical OFFBOARD engage order: stream setpoints from tick 0 ->
 *     request OFFBOARD (DO_SET_MODE 1,6,0) every 1 s until nav_state == 14
 *     -> only then ARM (command 400), gated on pre_flight_checks_pass
 *   - arming constants: v1.14 ARMING_STATE_STANDBY = 1, ARMED = 2
 *   - attempt 4+ escalates to force (param2 = 21196 = 'commander arm -f')
 *   - commands use internal-command semantics (from_external=false)
 *   - track oval: straights 84.39 m at y = +/- 36.80 m, R = 36.80 m
 *     (36.50 curb + 0.30 lane-1 offset), lap = 400.00 m, counter-clockwise,
 *     s = 0 at the SW corner (-42.195, -36.8)
 *   - timestamps in MICROSECONDS, position-only OFFBOARD, all unused
 *     TrajectorySetpoint fields NaN (NOT 0)
 *   - /fmu/out/vehicle_command_ack is NOT bridged on v1.14 (kept for 1.15+)
 *
 * States: Init (stream -> offboard -> arm) -> ToStart -> Track -> Land -> Done
 ****************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>

// ---- v9 ----
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <vector>

using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleStatus;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::FailsafeFlags;

namespace {

// ---- PX4 v1.14 wire values (validated against release/1.14) ----
constexpr uint8_t  kArmingStateStandby       = 1;     // vehicle_status.arming_state = DISARMED
constexpr uint8_t  kArmingStateArmed         = 2;     // vehicle_status.arming_state = ARMED
constexpr uint16_t kNavStateOffboardV14      = 14;    // vehicle_status.nav_state
constexpr uint16_t kMavCmdNavLand            = 21;    // VEHICLE_CMD_NAV_LAND
constexpr uint16_t kMavCmdDoSetMode          = 176;   // VEHICLE_CMD_DO_SET_MODE
constexpr uint16_t kMavCmdComponentArmDisarm = 400;   // VEHICLE_CMD_COMPONENT_ARM_DISARM
                                                     // (PX4 v1.14 msg/VehicleCommand.msg;
                                                     //  MAVLink MAV_CMD_COMPONENT_ARM_DISARM
                                                     //  = 400. The old value 4001 does NOT
                                                     //  exist -> PX4 "unsupported command".)
constexpr float    kArmParamArm              = 1.0f;
constexpr float    kArmParamForce            = 21196.0f; // commander arm -f magic: skip arm-time
                                                     // check re-run (Commander.cpp: param2==21196)
constexpr float    kSetModeCustomFlag        = 1.0f;  // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
constexpr float    kMainModeOffboard         = 6.0f;  // PX4_CUSTOM_MAIN_MODE_OFFBOARD

// battery_status.msg warning levels (PX4 v1.14); failsafe_flags.battery_warning
// carries the same enum. v11: ANY level >= LOW is treated as "land now" while
// pacing (see batteryFailsafeActive()).
constexpr uint8_t kBattWarnLow      = 1;   // BATTERY_WARNING_LOW
constexpr uint8_t kBattWarnCritical = 2;   // BATTERY_WARNING_CRITICAL

constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

// v11: /pacer_node/lap_times publishes at most the last 100 laps.
constexpr std::size_t kLapTimesMax = 100;

static_assert(kArmingStateStandby == 1 && kArmingStateArmed == 2,
              "PX4 v1.14: STANDBY(=disarmed)=1, ARMED=2");
static_assert(kMavCmdComponentArmDisarm == 400,
              "PX4/MAVLink: ARM_DISARM command ID is 400, not 4001");

const char *ackResultName(uint8_t r)
{
    switch (r) {
    case VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED:             return "ACCEPTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED: return "TEMPORARILY_REJECTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED:               return "DENIED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_UNSUPPORTED:          return "UNSUPPORTED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_FAILED:               return "FAILED";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS:          return "IN_PROGRESS";
    case VehicleCommandAck::VEHICLE_CMD_RESULT_CANCELLED:            return "CANCELLED";
    default:                                                         return "UNKNOWN";
    }
}

const char *cmdName(uint16_t c)
{
    switch (c) {
    case kMavCmdDoSetMode:          return "DO_SET_MODE";
    case kMavCmdComponentArmDisarm: return "ARM_DISARM";
    case kMavCmdNavLand:            return "NAV_LAND";
    default:                        return "CMD";
    }
}

// ---- Track geometry: IAAF 400 m oval, counter-clockwise ----
// Mirrors scripts/gen_track_model.py and config/track_params.yaml.
// NED frame: x = north, y = east.
//   straights (84.39 m each) at y = +/- kRadius (west/east sides),
//   spanning x in [-kStraightHalf, +kStraightHalf];
//   semicircular arcs centered (+/- kStraightHalf, 0), radius kRadius.
// Lap = 2 * (84.39 + pi * 36.80) = 400.00 m.
// s = 0 at the SW corner (-42.195, -36.8), first leg is the
// south arc, counter-clockwise (left turns, standard race direction).
constexpr float kPi           = 3.14159265f;
constexpr float kHalfPi       = kPi * 0.5f;
constexpr float kRadius       = 36.80f;                    // 36.50 curb + 0.30 lane-1 offset
constexpr float kStraightHalf = 42.195f;                   // 84.39 m straightaway / 2
constexpr float kStraightLen  = 2.0f * kStraightHalf;      // 84.39 m
constexpr float kArcLen       = kPi * kRadius;             // 115.61 m
constexpr float kLapLength    = 2.0f * (kStraightLen + kArcLen);  // 400.00 m
constexpr float kStartX       = -kStraightHalf;            // SW corner: start line
constexpr float kStartY       = -kRadius;

// v9: safety clamp on the derived pace speed — mirrors max_speed in
// config/track_params.yaml. 400 m / 22.2 s = 18.0 m/s is the fastest
// target_lap_time (22.2 s) the live-parameter callback will accept.
constexpr float kMaxSpeed = 18.0f;

// arc-length s (0 at start line) -> position + tangent yaw on the oval
void ovalPoint(float s, float &x, float &y, float &yaw)
{
    float u = std::fmod(s, kLapLength);
    if (u < 0.0f) {
        u += kLapLength;
    }

    if (u < kArcLen) {                     // south arc: SW corner -> SE corner, bulging south
        const float phi = -kHalfPi - u / kRadius;
        x = -kStraightHalf + kRadius * std::cos(phi);
        y = kRadius * std::sin(phi);
        yaw = std::atan2(-std::cos(phi), std::sin(phi));
    } else if (u < kArcLen + kStraightLen) {   // east straight, northbound
        const float d = u - kArcLen;
        x = -kStraightHalf + d;
        y = kRadius;
        yaw = 0.0f;
    } else if (u < 2.0f * kArcLen + kStraightLen) {  // north arc: NE corner -> NW corner
        const float psi = kHalfPi - (u - kArcLen - kStraightLen) / kRadius;
        x = kStraightHalf + kRadius * std::cos(psi);
        y = kRadius * std::sin(psi);
        yaw = std::atan2(-std::cos(psi), std::sin(psi));
    } else {                               // west straight, southbound (back to start line)
        const float d = u - 2.0f * kArcLen - kStraightLen;
        x = kStraightHalf - d;
        y = -kRadius;
        yaw = kPi;
    }
}

int64_t steady_ms()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace

class PacerNode : public rclcpp::Node
{
  // [Fix B] battery failsafe must persist this long (s) before the node
  // stops re-acquiring OFFBOARD and commands LAND instead
  double failsafe_land_timeout_{5.0};
public:
    PacerNode() : Node("pacer_node")
    {
        const double target_lap_time = declare_parameter<double>("target_lap_time", 60.0);
        target_laps_ = declare_parameter<int>("laps", 0);      // 0 = run indefinitely
        cruise_alt_  = declare_parameter<double>("altitude", 5.0);
        speed_ = kLapLength / target_lap_time;
        target_lap_time_ = target_lap_time;

        // v11: how long PX4 may refuse OFFBOARD re-entry (ToStart/Track)
        // before the node concludes a persistent failsafe is active and
        // lands. Measured transient outages recover in 0.4-2.1 s; the 5 s
        // default is a 2.4x margin. Runtime change: ros2 param set works.
        failsafe_land_timeout_ = declare_parameter<double>("failsafe_land_timeout", 5.0);
        failsafe_land_timeout_ =
            std::min(60.0, std::max(2.0, failsafe_land_timeout_));

        rmw_qos_profile_t prof = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(prof.history, 10), prof);

        offboard_mode_pub_ = create_publisher<OffboardControlMode>(
            "/fmu/in/offboard_control_mode", qos);
        setpoint_pub_ = create_publisher<TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", qos);
        command_pub_ = create_publisher<VehicleCommand>(
            "/fmu/in/vehicle_command", qos);

        // ---- v9: diagnostics publishers --------------------------------
        // lap_times is published (empty) right away so `ros2 topic echo
        // /pacer_node/lap_times` attaches immediately instead of reporting
        // "does not appear to be published yet".
        lap_times_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/pacer_node/lap_times", 10);
        cross_track_pub_ = create_publisher<std_msgs::msg::Float32>(
            "/pacer_node/cross_track_error", 10);
        publishLapTimes();

        // ---- v9: /pacer_node/land service ------------------------------
        // Uses the flight-proven doLand() path: hold position, send
        // NAV_LAND, retry every 5 s until PX4 reports disarmed.
        land_srv_ = create_service<std_srvs::srv::Trigger>(
            "/pacer_node/land",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                if (state_ == State::Init) {
                    response->success = false;
                    response->message = "still on the ground in Init - nothing to land";
                    return;
                }
                if (state_ == State::Land) {
                    response->success = true;
                    response->message = "already landing";
                    return;
                }
                if (state_ == State::Done) {
                    response->success = true;
                    response->message = "mission already complete (landed and disarmed)";
                    return;
                }
                state_ = State::Land;
                last_land_req_ms_ = 0;
                RCLCPP_INFO(get_logger(),
                        "LAND service called - leaving ToStart/Track, landing now");
                response->success = true;
                response->message = "landing requested";
            });

        status_sub_ = create_subscription<VehicleStatus>(
            "/fmu/out/vehicle_status", qos,
            [this](VehicleStatus::SharedPtr msg) {
                last_arming_state_ = msg->arming_state;
                last_nav_state_ = msg->nav_state;
                const bool pf_now = msg->pre_flight_checks_pass;
                if (pf_now != preflight_ok_) {
                    preflight_ok_ = pf_now;
                    RCLCPP_INFO(get_logger(), "PX4 pre-flight checks: %s",
                            pf_now ? "PASS" : "FAIL");
                }
                const bool armed_now = (msg->arming_state == kArmingStateArmed);
                if (armed_now != armed_seen_) {
                    armed_seen_ = armed_now;
                    if (armed_now) {
                        RCLCPP_INFO(get_logger(), "ARMED (confirmed via vehicle_status)");
                    } else {
                        RCLCPP_WARN(get_logger(), "DISARMED (vehicle_status)");
                    }
                }
                const bool flying_state =
                    (state_ == State::ToStart || state_ == State::Track);
                if (msg->nav_state == kNavStateOffboardV14) {
                    if (!offboard_active_) {
                        RCLCPP_INFO(get_logger(), "OFFBOARD engaged (nav_state=14)");
                    }
                    offboard_active_ = true;
                    offboard_ever_seen_ = true;
                    offboard_lost_at_ms_ = 0;          // v11: loss window closed
                } else {
                    if (offboard_active_ && flying_state) {
                        RCLCPP_WARN(get_logger(), "OFFBOARD lost (nav_state=%u)",
                                static_cast<unsigned>(msg->nav_state));
                    }
                    if (offboard_active_) {            // v11: loss window opened
                        offboard_lost_at_ms_ = steady_ms();
                    }
                    offboard_active_ = false;
                }
            });

        // NOTE (PX4 v1.14): vehicle_command_ack is NOT in v1.14's dds_topics.yaml,
        // so PX4 acks never arrive over DDS on v1.14 — do not expect these lines.
        // The subscription stays for PX4 1.15+ where the topic IS bridged.
        ack_sub_ = create_subscription<VehicleCommandAck>(
            "/fmu/out/vehicle_command_ack", qos,
            [this](VehicleCommandAck::SharedPtr msg) {
                const int64_t now = steady_ms();
                if (msg->command == last_ack_cmd_ && msg->result == last_ack_result_ &&
                    now - last_ack_ms_ < 3000) {
                    return;
                }
                last_ack_cmd_ = msg->command;
                last_ack_result_ = msg->result;
                last_ack_ms_ = now;
                if (msg->result == VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
                    RCLCPP_INFO(get_logger(), "PX4 ack: %s -> %s",
                            cmdName(static_cast<uint16_t>(msg->command)),
                            ackResultName(msg->result));
                } else {
                    RCLCPP_WARN(get_logger(),
                            "PX4 ack: %s -> %s (param2=%d)",
                            cmdName(static_cast<uint16_t>(msg->command)),
                            ackResultName(msg->result),
                            msg->result_param2);
                }
            });

        local_pos_sub_ = create_subscription<VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", qos,
            [this](VehicleLocalPosition::SharedPtr msg) {
                have_position_ = msg->xy_valid && msg->z_valid;
                cur_x_ = msg->x;
                cur_y_ = msg->y;
                cur_z_ = msg->z;
            });

        // ---- v10: failsafe flags -------------------------------------------
        // PX4 v1.14 bridges /fmu/out/failsafe_flags (topic id 80 — confirmed in
        // the boot log). Used to stop fighting a battery failsafe and to give
        // a one-shot hint when the SITL simulated battery starts draining.
        fsflags_sub_ = create_subscription<FailsafeFlags>(
            "/fmu/out/failsafe_flags", qos,
            [this](FailsafeFlags::SharedPtr msg) {
                last_fsflags_ = msg;
                if (!sim_bat_hint_logged_ && msg->battery_warning >= kBattWarnLow) {
                    sim_bat_hint_logged_ = true;
                    RCLCPP_WARN(get_logger(),
                            "simulated battery is draining (failsafe_flags."
                            "battery_warning=%u). For uninterrupted SITL pacing, "
                            "set once in the pxh> shell:  param set SIM_BAT_DRAIN 0 "
                            "&& param save",
                            static_cast<unsigned>(msg->battery_warning));
                }
            });

        // ---- v9: live parameters (on-set callback) ----------------------
        // Registered AFTER declare_parameter() above, so the launch-time
        // values from track_params.yaml land without touching this callback.
        // Runtime changes apply immediately: target_lap_time recomputes the
        // pace speed, altitude changes the commanded height, laps set a new
        // landing trigger (0 = unlimited), failsafe_land_timeout rescales the
        // persistent-outage window. Invalid values are rejected with a reason
        // and the flight continues with the previous values.
        param_cb_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> & params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                double tlt = target_lap_time_;
                double alt = cruise_alt_;
                int laps = target_laps_;
                double flt = failsafe_land_timeout_;
                bool changed = false;
                try {
                    const double min_tlt =
                        static_cast<double>(kLapLength) / kMaxSpeed;   // 22.2 s
                    for (const auto & p : params) {
                        if (p.get_name() == "target_lap_time") {
                            const double v = p.as_double();
                            if (v < min_tlt || v > 600.0) {
                                result.successful = false;
                                result.reason = "target_lap_time must be 22.2..600 s "
                                                "(pace speed is capped at the "
                                                "18 m/s safety clamp)";
                            } else {
                                tlt = v;
                                changed = true;
                            }
                        } else if (p.get_name() == "altitude") {
                            const double v = p.as_double();
                            if (v < 1.0 || v > 50.0) {
                                result.successful = false;
                                result.reason = "altitude must be 1..50 m";
                            } else {
                                alt = v;
                                changed = true;
                            }
                        } else if (p.get_name() == "laps") {
                            const int v = p.as_int();
                            if (v < 0 || v > 10000) {
                                result.successful = false;
                                result.reason = "laps must be 0..10000 (0 = unlimited)";
                            } else {
                                laps = v;
                                changed = true;
                            }
                        } else if (p.get_name() == "failsafe_land_timeout") {
                            const double v = p.as_double();
                            if (v < 2.0 || v > 60.0) {
                                result.successful = false;
                                result.reason = "failsafe_land_timeout must be 2..60 s";
                            } else {
                                flt = v;
                                changed = true;
                            }
                        }
                        // NOTE: names that are not declared (straight_length,
                        // clockwise, ...) never reach this callback — rclcpp
                        // rejects undeclared parameters before it is invoked.
                    }
                } catch (const std::exception &) {
                    // e.g. `ros2 param set /pacer_node altitude high` — wrong type
                    result.successful = false;
                    result.reason = "wrong value type for parameter";
                }
                if (result.successful && changed) {
                    target_lap_time_ = tlt;
                    cruise_alt_ = alt;
                    target_laps_ = laps;
                    failsafe_land_timeout_ = flt;
                    speed_ = static_cast<double>(kLapLength) / target_lap_time_;
                    RCLCPP_INFO(get_logger(),
                            "param update: target_lap_time=%.1f s -> pace %.2f m/s | "
                            "altitude %.1f m | laps %d%s | land timeout %.1f s",
                            target_lap_time_, speed_, cruise_alt_, target_laps_,
                            (target_laps_ > 0) ? " (land when reached)" : " (0 = unlimited)",
                            failsafe_land_timeout_);
                }
                return result;
            });

        // ---- duplicate-publisher self-check ------------------------------------
        // A leftover pacer_node from a previous run competes for OFFBOARD and
        // sends its own commands. Count publishers on the three /fmu/in topics:
        // exactly ONE (this node) is expected on each.
        const int n_cmd = static_cast<int>(count_publishers("/fmu/in/vehicle_command"));
        const int n_obm = static_cast<int>(count_publishers("/fmu/in/offboard_control_mode"));
        const int n_sp  = static_cast<int>(count_publishers("/fmu/in/trajectory_setpoint"));
        RCLCPP_INFO(get_logger(),
                "publishers on /fmu/in: vehicle_command=%d offboard_control_mode=%d "
                "trajectory_setpoint=%d (expect 1 / 1 / 1 - just this node)",
                n_cmd, n_obm, n_sp);
        if (n_cmd > 1 || n_obm > 1 || n_sp > 1) {
            RCLCPP_WARN(get_logger(),
                    "ANOTHER node/process is still publishing to PX4 (leftover "
                    "pacer_node?). Kill it before continuing:\n"
                    "  pkill -f pacer_node      # repeat until it prints nothing\n"
                    "  ros2 node list           # must show exactly ONE /pacer_node\n"
                    "then relaunch this node.");
        }

        RCLCPP_INFO(get_logger(),
                "track_pacer ready: lap %.2f m | target lap %.2f s (%.2f m/s) | "
                "counter-clockwise | altitude %.1f m | laps %d",
                static_cast<double>(kLapLength), target_lap_time_, speed_,
                cruise_alt_, target_laps_);
        // ---- v9: advertise the new interfaces in the log ----------------
        RCLCPP_INFO(get_logger(),
                "v11 interfaces: ros2 topic echo /pacer_node/lap_times | "
                "ros2 topic echo /pacer_node/cross_track_error | "
                "ros2 service call /pacer_node/land std_srvs/srv/Trigger | "
                "ros2 param set /pacer_node target_lap_time 59.0 (etc.)");

        timer_ = create_wall_timer(std::chrono::milliseconds(20),
                       std::bind(&PacerNode::loop, this));
    }

private:
    enum class State { Init, ToStart, Track, Land, Done };

    uint64_t now_us()
    {
        return static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000LL);
    }

    // ---- v9: publish the lap-times array (also refreshed every 5 s) ----
    // v11: capped at the last kLapTimesMax (100) entries.
    void publishLapTimes()
    {
        std_msgs::msg::Float32MultiArray m;
        m.data = lap_times_;
        lap_times_pub_->publish(m);
    }

    // ---- canonical position-only offboard, all unused fields NaN ----
    void publishOffboard(float x, float y, float z, float yaw)
    {
        OffboardControlMode mode{};
        mode.timestamp = now_us();
        mode.position = true;          // position control ONLY
        mode.velocity = false;
        mode.acceleration = false;
        mode.attitude = false;
        mode.body_rate = false;
        mode.actuator = false;
        offboard_mode_pub_->publish(mode);

        TrajectorySetpoint sp{};
        sp.timestamp = now_us();
        sp.position = {x, y, z};
        sp.velocity = {kNaNf, kNaNf, kNaNf};          // NaN, NOT 0
        sp.acceleration = {kNaNf, kNaNf, kNaNf};
        sp.jerk = {kNaNf, kNaNf, kNaNf};
        sp.yawspeed = kNaNf;
        sp.yaw = yaw;
        setpoint_pub_->publish(sp);
    }

    void sendArmCommand(bool arm, bool force = false)
    {
        VehicleCommand c{};
        c.timestamp = now_us();
        c.command = kMavCmdComponentArmDisarm;       // 400 — the ONLY valid ARM id
        c.param1 = arm ? kArmParamArm : 0.0f;        // 1 = ARM, 0 = DISARM
        c.param2 = force ? kArmParamForce : 0.0f;    // 21196 = 'commander arm -f'
        c.confirmation = 0;
        c.target_system = 1;
        c.target_component = 1;
        c.source_system = 1;
        c.source_component = 1;
        // INTERNAL-command semantics (from_external=false): byte-equivalent to the
        // pxh shell's 'commander arm' / 'commander arm -f'. In PX4 v1.14
        // Commander.cpp the ARM handling is:
        //   arm(reason, cmd.from_external || !forced)
        // so an internal command runs the check pipeline only when not forced,
        // and a forced internal command skips the arm-time re-run entirely.
        c.from_external = false;
        command_pub_->publish(c);
    }

    void sendSetModeOffboard()
    {
        VehicleCommand c{};
        c.timestamp = now_us();
        c.command = kMavCmdDoSetMode;                // 176
        c.param1 = kSetModeCustomFlag;               // base_mode: custom-mode flag
        c.param2 = kMainModeOffboard;                // main_mode: OFFBOARD = 6
        c.param3 = 0.0f;
        c.confirmation = 0;
        c.target_system = 1;
        c.target_component = 1;
        c.source_system = 1;
        c.source_component = 1;
        c.from_external = false;      // same semantics as pxh 'commander mode offboard'
        command_pub_->publish(c);
    }

    void sendLandCommand()
    {
        VehicleCommand c{};
        c.timestamp = now_us();
        c.command = kMavCmdNavLand;                  // 21
        c.confirmation = 0;
        c.target_system = 1;
        c.target_component = 1;
        c.source_system = 1;
        c.source_component = 1;
        c.from_external = false;      // same semantics as pxh 'commander land'
        command_pub_->publish(c);
    }

    void ensureOffboard()
    {
        if (last_nav_state_ == kNavStateOffboardV14) {
            return;
        }
        if (steady_ms() - last_mode_req_ms_ >= 1000) {
            last_mode_req_ms_ = steady_ms();
            RCLCPP_WARN(get_logger(), "nav_state=%u - re-requesting OFFBOARD mode",
                    static_cast<unsigned>(last_nav_state_));
            sendSetModeOffboard();
        }
    }

    void printPreflightHint()
    {
        if (steady_ms() - last_pf_hint_ms_ < 10000) {
            return;
        }
        last_pf_hint_ms_ = steady_ms();
        RCLCPP_WARN(get_logger(),
                "pre-flight checks FAIL - PX4 will reject ARM (negative tone). "
                "Fix in the pxh> shell:  param set COM_RCL_EXCEPT 16   "
                "# bit4=Offboard (v1.14 reference; 6=alt+pos also works here)   |   "
                "param set SIM_BAT_DRAIN 0   # stop the simulated battery drain   |   "
                "param save");
    }

    void tryArm()
    {
        if (!preflight_ok_) {
            printPreflightHint();
            return;
        }
        if (steady_ms() - last_arm_req_ms_ >= 2500) {
            last_arm_req_ms_ = steady_ms();
            ++arm_attempts_;
            // Attempts 1-3: normal internal arm (= 'commander arm', command 400).
            // Attempt 4+: force variant (= 'commander arm -f', param2=21196):
            // skips ONLY the arm-time re-run of the check pipeline; the 10 Hz
            // periodic checks still passed, otherwise we would not be here.
            const bool force = (arm_attempts_ >= 4);
            RCLCPP_INFO(get_logger(),
                    "OFFBOARD confirmed - requesting ARM ... (arming_state=%u, attempt %d%s)",
                    static_cast<unsigned>(last_arming_state_), arm_attempts_,
                    force ? ", force" : "");
            sendArmCommand(true, force);
            if (arm_attempts_ == 4) {
                RCLCPP_WARN(get_logger(),
                        "Still not armed after 3 tries with the CORRECT command id (400). "
                        "Watch the PX4 (pxh) console - it prints the exact reason for every "
                        "denied arm ('Arming denied: ...', 'Preflight Fail: ...'). Also check:\n"
                        " 1) ros2 node list  -> exactly ONE /pacer_node (pkill -f pacer_node otherwise)\n"
                        " 2) pxh> commander check   /   commander arm");
            }
        }
    }

    // ---- v10/v11 failsafe helpers ------------------------------------------

    // v11: ANY battery-related failsafe input ends the session with a landing.
    // Field evidence (6-lap 60 s flight): PX4 raised its low-battery failsafe
    // and kept yanking the vehicle out of OFFBOARD into LOITER for ~3.6 min
    // while battery_warning was still 0 (NONE) and battery_unhealthy false —
    // neither v10 log line ever printed. The actual trigger was
    // battery_low_remaining_time (estimated remaining flight time under
    // race-pace load). v10 only reacted at CRITICAL, so it never fired.
    // v11 treats LOW, battery_low_remaining_time and unhealthy alike: land
    // NOW, never re-engage OFFBOARD against PX4's failsafe state machine.
    bool batteryFailsafeActive() const
    {
        if (!last_fsflags_) {
            return false;
        }
        return last_fsflags_->battery_warning >= kBattWarnLow ||
               last_fsflags_->battery_low_remaining_time ||
               last_fsflags_->battery_unhealthy;
    }

    void warnBatteryFailsafe()
    {
        if (steady_ms() - last_batt_warn_ms_ < 5000) {
            return;
        }
        last_batt_warn_ms_ = steady_ms();
        RCLCPP_WARN(get_logger(),
                "PX4 battery failsafe active (warning=%u, low_time=%s, unhealthy=%s) "
                "- landing instead of re-engaging OFFBOARD. SITL note: prevent the "
                "simulated drain with pxh> param set SIM_BAT_DRAIN 0 && param save",
                last_fsflags_ ? static_cast<unsigned>(last_fsflags_->battery_warning)
                              : 0u,
                (last_fsflags_ && last_fsflags_->battery_low_remaining_time)
                    ? "true" : "false",
                (last_fsflags_ && last_fsflags_->battery_unhealthy)
                    ? "true" : "false");
    }

    // v11: cause-agnostic safety net. True when PX4 has continuously refused
    // OFFBOARD re-entry for failsafe_land_timeout seconds while flying.
    // Transient outages (measured 0.4-2.1 s in the field) recover well inside
    // the window; anything longer is a persistent failsafe PX4 will not
    // release (battery, RC loss, EKF, ...) — land instead of fighting it.
    bool persistentOffboardLoss() const
    {
        return offboard_lost_at_ms_ != 0 &&
               (steady_ms() - offboard_lost_at_ms_) >=
                   static_cast<int64_t>(failsafe_land_timeout_ * 1000.0);
    }

    void warnPersistentOutage()
    {
        if (steady_ms() - last_pers_warn_ms_ < 5000) {
            return;
        }
        last_pers_warn_ms_ = steady_ms();
        RCLCPP_WARN(get_logger(),
                "OFFBOARD re-entry refused for %.1f s (nav_state=%u) - persistent "
                "failsafe we cannot clear; landing instead of fighting PX4",
                static_cast<double>(steady_ms() - offboard_lost_at_ms_) / 1000.0,
                static_cast<unsigned>(last_nav_state_));
    }

    void landFromPersistentOutage()
    {
        warnPersistentOutage();
        char reason[96];
        snprintf(reason, sizeof(reason),
                 "OFFBOARD unavailable for %.1f s (persistent failsafe)",
                 static_cast<double>(steady_ms() - offboard_lost_at_ms_) / 1000.0);
        enterLand(reason);
    }

    void enterLand(const char *reason)
    {
        if (state_ == State::Land || state_ == State::Done) {
            return;
        }
        state_ = State::Land;
        last_land_req_ms_ = 0;
        RCLCPP_WARN(get_logger(), "%s - leaving ToStart/Track, landing now", reason);
    }

    void doInit()
    {
        if (!have_position_) {
            if (!waiting_pos_logged_ ||
                steady_ms() - last_pos_wait_ms_ >= 5000) {
                waiting_pos_logged_ = true;
                last_pos_wait_ms_ = steady_ms();
                RCLCPP_INFO(get_logger(),
                        "waiting for /fmu/out/vehicle_local_position (xy_valid+z_valid) ...");
            }
            return;
        }

        // 1) capture a hold point once and stream setpoints from tick 0
        if (!hold_captured_) {
            hold_x_ = cur_x_;
            hold_y_ = cur_y_;
            hold_z_ = cur_z_;
            hold_captured_ = true;
            first_stream_ms_ = steady_ms();
            RCLCPP_INFO(get_logger(),
                    "holding at (%.2f, %.2f, %.2f) - streaming OFFBOARD setpoints",
                    static_cast<double>(hold_x_),
                    static_cast<double>(hold_y_),
                    static_cast<double>(hold_z_));
        }
        publishOffboard(hold_x_, hold_y_, hold_z_, kNaNf);
        const bool streaming_long_enough =
            steady_ms() - first_stream_ms_ >= 1000;   // >= 1 s of setpoint history

        // 2) request OFFBOARD (disarmed switch is allowed once setpoints stream)
        if (!offboard_active_ && streaming_long_enough &&
            steady_ms() - last_mode_req_ms_ >= 1000) {
            last_mode_req_ms_ = steady_ms();
            if (!mode_req_logged_) {
                mode_req_logged_ = true;
                RCLCPP_INFO(get_logger(), "requesting OFFBOARD mode (DO_SET_MODE 1/6) ...");
            }
            sendSetModeOffboard();
        }

        // watchdog: setpoints stream but OFFBOARD never engages
        if (!offboard_ever_seen_ && !stream_warned_ &&
            steady_ms() - first_stream_ms_ >= 30000) {
            stream_warned_ = true;
            RCLCPP_WARN(get_logger(),
                    "OFFBOARD did not engage after 30 s of streaming. Checklist:\n"
                    " 1) is the agent running?  MicroXRCEAgent udp4 -p 8888\n"
                    " 2) ros2 topic hz /fmu/in/trajectory_setpoint   (expect ~50 Hz)\n"
                    " 3) pxh> uxrce_dds_client status\n"
                    " 4) pxh> param set COM_RCL_EXCEPT 16 && param save");
        }

        // 3) only AFTER offboard is confirmed: arm (gated on pre-flight checks)
        if (offboard_active_) {
            tryArm();
        }

        if (offboard_active_ && last_arming_state_ == kArmingStateArmed &&
            !offboard_conf_logged_) {
            offboard_conf_logged_ = true;
            RCLCPP_INFO(get_logger(),
                    "offboard engaged and armed - flying to the track start corner");
            state_ = State::ToStart;
        }
    }

    void doToStart()
    {
        // v11: battery failsafe -> land NOW, do not fight it by re-requesting
        // OFFBOARD (PX4 keeps pulling the vehicle back into the failsafe state).
        if (batteryFailsafeActive()) {
            warnBatteryFailsafe();
            enterLand("PX4 battery failsafe");
            return;
        }

        // v11: persistent OFFBOARD rejection (any cause) -> land.
        if (persistentOffboardLoss()) {
            landFromPersistentOutage();
            return;
        }

        if (last_arming_state_ != kArmingStateArmed) {
            tryArm();
            ensureOffboard();
            publishOffboard(kStartX, kStartY, static_cast<float>(-cruise_alt_), kPi);
            return;
        }
        ensureOffboard();
        const float tx = kStartX;                        // start line (SW corner)
        const float ty = kStartY;
        const float tz = static_cast<float>(-cruise_alt_);
        float yaw = std::atan2(ty - cur_y_, tx - cur_x_);
        if (!std::isfinite(yaw)) {
            yaw = kPi;
        }
        publishOffboard(tx, ty, tz, yaw);

        if (std::hypot(cur_x_ - tx, cur_y_ - ty) < 1.0f &&
            std::fabs(cur_z_ - tz) < 0.6f) {
            state_ = State::Track;
            s_ = 0.0f;
            lap_start_ms_ = steady_ms();     // v9: lap timer starts AT the line
            outage_start_ms_ = 0;            // v10: fresh outage bookkeeping
            outage_logged_ = false;
            lap_paused_total_ms_ = 0;
            RCLCPP_INFO(get_logger(), "reached start line - pacing %.2f m/s along the oval",
                    speed_);
        }
    }

    void doTrack(double dt)
    {
        // v11: battery failsafe -> land NOW. Re-requesting OFFBOARD against an
        // active battery failsafe just makes PX4 yank the vehicle back into
        // the failsafe state (the ~3.6 min OFFBOARD-lost fight seen in the
        // field). A battery warning while pacing IS the end of the session.
        if (batteryFailsafeActive()) {
            warnBatteryFailsafe();
            enterLand("PX4 battery failsafe");
            return;
        }

        // v11: persistent OFFBOARD rejection (any cause) -> land.
        if (persistentOffboardLoss()) {
            landFromPersistentOutage();
            return;
        }

        ensureOffboard();

        if (last_arming_state_ != kArmingStateArmed) {
            tryArm();
            // keep streaming the (frozen) path point so PX4 can re-enter OFFBOARD
            float x = 0.0f, y = 0.0f, yaw = 0.0f;
            ovalPoint(s_, x, y, yaw);
            publishOffboard(x, y, static_cast<float>(-cruise_alt_), yaw);
            return;
        }

        // v10: advance the reference ONLY while PX4 is really in OFFBOARD.
        // During an OFFBOARD outage (failsafe loiter, mode switch, ...) the
        // target point freezes so the drone never has to sprint after a target
        // that ran ahead, and the lap timer pauses so lap times stay honest.
        if (!offboard_active_) {
            if (outage_start_ms_ == 0) {
                outage_start_ms_ = steady_ms();
                outage_logged_ = false;
            }
            if (!outage_logged_ && steady_ms() - outage_start_ms_ >= 300) {
                outage_logged_ = true;
                RCLCPP_WARN(get_logger(),
                        "OFFBOARD lost mid-lap - reference frozen at s=%.1f m, "
                        "lap timer paused",
                        static_cast<double>(s_));
            }
            float x = 0.0f, y = 0.0f, yaw = 0.0f;
            ovalPoint(s_, x, y, yaw);
            publishOffboard(x, y, static_cast<float>(-cruise_alt_), yaw);
            return;
        }

        // v10: OFFBOARD is back - account for the outage in the lap clock
        if (outage_start_ms_ != 0) {
            const int64_t gap = steady_ms() - outage_start_ms_;
            outage_start_ms_ = 0;
            lap_paused_total_ms_ += gap;
            if (outage_logged_) {
                RCLCPP_WARN(get_logger(),
                        "OFFBOARD recovered after %.1f s - pacing resumed "
                        "(lap timer was paused during the outage)",
                        static_cast<double>(gap) / 1000.0);
            }
        }

        s_ += static_cast<float>(speed_ * dt);

        const int laps = static_cast<int>(std::floor(s_ / kLapLength));
        if (laps > laps_done_) {
            laps_done_ = laps;
            // v9/v10: reference lap duration, excluding OFFBOARD outage time
            const float lap_s = static_cast<float>(
                                    steady_ms() - lap_start_ms_ -
                                    lap_paused_total_ms_) / 1000.0f;
            lap_times_.push_back(lap_s);
            // v11: keep the published history bounded (last 100 laps)
            if (lap_times_.size() > kLapTimesMax) {
                lap_times_.erase(
                    lap_times_.begin(),
                    lap_times_.end() - static_cast<std::ptrdiff_t>(kLapTimesMax));
            }
            lap_start_ms_ = steady_ms();
            lap_paused_total_ms_ = 0;
            RCLCPP_INFO(get_logger(),
                    "lap %d complete (%.2f s) - published on /pacer_node/lap_times",
                    laps_done_, lap_s);
            publishLapTimes();
        }

        if (target_laps_ > 0 && laps_done_ >= target_laps_) {
            state_ = State::Land;
            last_land_req_ms_ = 0;
            RCLCPP_INFO(get_logger(), "target laps reached - landing");
            return;
        }

        float x = 0.0f, y = 0.0f, yaw = 0.0f;
        ovalPoint(s_, x, y, yaw);
        publishOffboard(x, y, static_cast<float>(-cruise_alt_), yaw);

        // ---- v9: signed cross-track error, 10 Hz, positive = right of track ----
        // Right-normal of the tangent (cos yaw, sin yaw) in NED is (-sin yaw,
        // cos yaw); e = (pos - ref) . right_normal.
        if (steady_ms() - last_xte_pub_ms_ >= 100) {
            last_xte_pub_ms_ = steady_ms();
            const float ex = cur_x_ - x;
            const float ey = cur_y_ - y;
            std_msgs::msg::Float32 m;
            m.data = ey * std::cos(yaw) - ex * std::sin(yaw);
            cross_track_pub_->publish(m);
        }
    }

    void doLand()
    {
        publishOffboard(cur_x_, cur_y_, cur_z_, kNaNf);  // hold while PX4 lands

        if (last_arming_state_ != kArmingStateArmed) {
            state_ = State::Done;
            return;
        }
        if (steady_ms() - last_land_req_ms_ >= 5000) {
            last_land_req_ms_ = steady_ms();
            RCLCPP_INFO(get_logger(), "sending LAND command (retry every 5 s until disarmed)");
            sendLandCommand();
        }
    }

    void doDone()
    {
        if (!done_logged_) {
            done_logged_ = true;
            RCLCPP_INFO(get_logger(), "mission complete: %d lap(s) flown - landed and disarmed, node idle",
                    laps_done_);
        }
    }

    void loop()
    {
        const int64_t now = steady_ms();
        double dt = 0.02;
        if (last_loop_ms_ > 0) {
            dt = std::min(static_cast<double>(now - last_loop_ms_) / 1000.0, 0.1);
        }
        last_loop_ms_ = now;

        // ---- v9: keep /pacer_node/lap_times alive with a 5 s refresh ----
        if (steady_ms() - last_diag_pub_ms_ >= 5000) {
            last_diag_pub_ms_ = steady_ms();
            publishLapTimes();
        }

        switch (state_) {
        case State::Init:    doInit();    break;
        case State::ToStart: doToStart(); break;
        case State::Track:   doTrack(dt); break;
        case State::Land:    doLand();    break;
        case State::Done:    doDone();    break;
        }
    }

    // state
    State state_{State::Init};
    float s_{0.0f};
    int laps_done_{0};
    int target_laps_{0};
    double target_lap_time_{60.0};
    double cruise_alt_{5.0};
    double speed_{6.67};

    // latest vehicle data
    bool have_position_{false};
    bool preflight_ok_{false};
    uint8_t last_arming_state_{0};
    uint8_t last_nav_state_{0};
    float cur_x_{0.0f}, cur_y_{0.0f}, cur_z_{0.0f};

    // bookkeeping
    bool armed_seen_{false};
    bool hold_captured_{false};
    bool mode_req_logged_{false};
    bool offboard_active_{false};
    bool offboard_ever_seen_{false};
    bool offboard_conf_logged_{false};
    bool stream_warned_{false};
    bool waiting_pos_logged_{false};
    bool done_logged_{false};
    float hold_x_{0.0f}, hold_y_{0.0f}, hold_z_{0.0f};
    int64_t first_stream_ms_{0};
    int arm_attempts_{0};
    int64_t last_loop_ms_{0};
    int64_t last_arm_req_ms_{-2500};       // try ARM on the first eligible tick
    int64_t last_mode_req_ms_{0};
    int64_t last_land_req_ms_{0};
    int64_t last_pf_hint_ms_{0};
    int64_t last_pos_wait_ms_{0};
    uint16_t last_ack_cmd_{0};
    uint8_t last_ack_result_{255};
    int64_t last_ack_ms_{0};

    // ---- v10/v11: failsafe awareness + honest lap timing ----
    FailsafeFlags::SharedPtr last_fsflags_;     // latest /fmu/out/failsafe_flags
    bool sim_bat_hint_logged_{false};           // one-shot SIM_BAT_DRAIN hint
    int64_t last_batt_warn_ms_{0};              // battery-failsafe warn throttle
    int64_t last_pers_warn_ms_{0};              // persistent-outage warn throttle
    int64_t offboard_lost_at_ms_{0};            // v11: 0 = OFFBOARD currently engaged
    int64_t outage_start_ms_{0};                // 0 = OFFBOARD currently engaged (lap clock)
    bool outage_logged_{false};                 // logged the "frozen" line once
    int64_t lap_paused_total_ms_{0};            // outage time in the current lap

    // ---- v9: diagnostics + live parameters ----
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr lap_times_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cross_track_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    std::vector<float> lap_times_;         // seconds per completed lap (last 100)
    int64_t lap_start_ms_{0};              // steady-clock lap timer
    int64_t last_xte_pub_ms_{0};           // 10 Hz cross-track throttle
    int64_t last_diag_pub_ms_{0};          // 5 s lap-times refresh

    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_mode_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<VehicleCommandAck>::SharedPtr ack_sub_;
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_pos_sub_;
    rclcpp::Subscription<FailsafeFlags>::SharedPtr fsflags_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PacerNode>());
    rclcpp::shutdown();
    return 0;
}
