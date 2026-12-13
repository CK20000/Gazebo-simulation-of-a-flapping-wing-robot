// The description of an ornithopter the simulator works with: any airframe, read from an
// "airframe.json" file (format: docs/airframe_format.md).
//
//   links        the rigid bodies, a tree under the body link: name, mass properties, the joint to
//                the parent (revolute or fixed), its axis, limits, damping and an optional spring
//   surfaces     lifting surfaces carried by links: planform, section polar, passive twist, compliant
//                skin, unsteady options, role (wing, tail, fin, ...) and side
//   body         fuselage drag, side force of a flat fuselage ("keel"), optional fin plate
//   drive        the flapping mechanism: which joints it drives, the four-bar(s), motor, gearbox,
//                battery, hinge springs
//   controls     servo-driven joints (elevator, rudder, elevons, tail tilt, ailerons ...) and how
//                pitch, roll and yaw commands are mixed onto them
//   controller   height (by flapping frequency), pitch with airspeed hold, roll and yaw loops
//   aero         air density, wind, turbulence, vortex wake, simple downwash, ground effect
//   launch       start pose and launch assist
//
// The flight frame (x forward, y left, z up) is the body link frame unless "flight_frame" says
// otherwise (models whose body link has another orientation).
#pragma once

#include <string>
#include <vector>

#include "ornithopter/atmosphere.hpp"
#include "ornithopter/body_aero.hpp"
#include "ornithopter/drive.hpp"
#include "ornithopter/json.hpp"
#include "ornithopter/math.hpp"
#include "ornithopter/surface.hpp"
#include "ornithopter/wake.hpp"

namespace ornithopter {

enum class JointType { kFixed, kRevolute };

struct AirframeLink {
  std::string name;
  int parent{-1};                 ///< index into Airframe::links; -1 for the body (links[0])
  std::string joint_name;
  JointType joint_type{JointType::kFixed};
  Pose joint_pose{};              ///< link frame in the parent link frame at zero joint angle
  Vec3 axis{1.0, 0.0, 0.0};       ///< joint axis, unit, link frame
  double lower_limit{-1e9};       ///< [rad]
  double upper_limit{1e9};        ///< [rad]
  double effort_limit{1e9};       ///< [N m]
  double velocity_limit{1e9};     ///< [rad/s]
  double damping{0.0};            ///< [N m s / rad] (in Gazebo: joint <dynamics><damping>)
  double spring_stiffness{0.0};   ///< passive spring applied by the simulator [N m / rad]
  double spring_reference{0.0};   ///< joint angle at which the spring is relaxed [rad]
  RigidBodyProperties inertial{};
  int dof{-1};                    ///< index of the joint coordinate (revolute joints), set by the loader
  /// Moment of inertia of this link and everything it carries about the joint axis [kg m^2] (set by the
  /// loader).  The servo and pushrod models use it to stay stable with light surfaces.
  double axis_inertia{0.0};
};

enum class SurfaceRole { kWing, kTail, kFin, kCanard, kOther };
SurfaceRole parseSurfaceRole(const std::string& text);
std::string surfaceRoleName(SurfaceRole role);

/// Section data as written in the file: the 2-D section plus the finite-wing correction used when
/// the vortex wake is off.
struct SectionSpec {
  double lift_slope_2d{6.283185307179586};  ///< [1/rad]
  double alpha_zero_lift{0.0};
  double alpha_stall{0.2443};
  double stall_blend{0.0698};
  double cd0{0.02};
  double profile_drag_factor{0.0};          ///< 2-D drag growth: cd = cd0 + factor cl^2
  double cn_separated{1.8};
  double suction_efficiency{1.0};
  double oswald_efficiency{0.8};            ///< for the induced drag without the wake
  double lift_slope_3d{0.0};                ///< > 0: replaces the Helmbold slope without the wake
  double induced_drag_factor_3d{-1.0};      ///< >= 0: replaces profile + 1/(pi e AR) without the wake
  double cp_attached{0.25};
  double cp_separated{0.5};
};

/// Polar actually used: 2-D with the wake model, finite-wing corrected without it.
AirfoilParams sectionPolar(const SectionSpec& section, double aspect_ratio, bool wake_model);

struct AirframeSurface {
  std::string name;
  std::string link_name;
  int link{-1};
  SurfaceRole role{SurfaceRole::kWing};
  int side{0};                    ///< +1 left, -1 right, 0 on the plane of symmetry
  std::string partner_name;       ///< mirror partner (left/right), shares a root vortex in the wake
  int partner{-1};
  std::vector<PlanformStation> stations;
  PlanformLayout layout{};
  Vec3 chord_axis{1.0, 0.0, 0.0};
  Vec3 normal_axis{0.0, 1.0, 0.0};
  int strip_count{8};
  SectionSpec section{};
  double aspect_ratio{0.0};       ///< of the lifting system it belongs to (finite-wing correction); 0 = computed
  std::string twist_joint;        ///< joint whose rate drives the passive twist ("" = none)
  int twist_joint_link{-1};       ///< child link of that joint
  double twist_up_sign{1.0};      ///< +1: a positive rate of that joint raises the tip
  bool legacy_downwash{false};    ///< without the wake: sees the simple wing downwash (tails)
  bool sheds_wake{true};           ///< resolved by the lifting line (default: aspect ratio >= aero.wake.min_aspect_ratio)
  bool sheds_wake_given{false};    ///< "sheds_wake" was set in the file
  SurfaceModel model{};           ///< built: strips, polar in use, twist, skin, unsteady options
};

struct BodyAeroSpec {
  BodyDragModel drag{};
  KeelModel keel{};
  FinModel fin{};
  double head_roll_mix{1.0};
};

struct DrivenJointSpec {
  std::string joint;
  int link{-1};                   ///< child link of the joint
  int side{0};                    ///< 0 left four-bar, 1 right
  double gain{1.0};               ///< wing angle = gain * mechanism angle
  double up_sign{1.0};            ///< +1: a positive joint angle raises the tip
};

struct DriveSpec {
  bool present{false};
  FlapDriveParams params{};
  std::vector<DrivenJointSpec> joints;
  std::string geometry_source;    ///< how the four-bar was given: "explicit", "symmetric_design", "target_design"
};

struct ServoParams {
  double stiffness{4.0};          ///< position-servo stiffness at the hinge [N m / rad]
  double damping{0.03};           ///< [N m s / rad]
  double slew_rate{6.0};          ///< [rad/s]
  double torque_limit{0.8};       ///< [N m]
};

/// A servo-driven joint and how the three attitude commands are mixed onto it:
///   deflection = trim + pitch_gain * elevator + roll_gain * roll + yaw_gain * rudder
/// in "trailing edge up" (horizontal surfaces) or "trailing edge left" (vertical surfaces) terms.
struct ControlSurfaceSpec {
  std::string name;
  std::string joint;
  int link{-1};
  double up_sign{1.0};            ///< +1: a positive joint angle is a positive deflection
  double pitch_gain{0.0};
  double roll_gain{0.0};
  double yaw_gain{0.0};
  double trim{0.0};               ///< [rad]
  double limit{0.5};              ///< largest deflection either way [rad]
  ServoParams servo{};
};

/// Height by flapping frequency (v2's FlappingLogic controller).
struct HeightControlParams {
  double kp{1.5};
  double ki{0.15};
  double kd{2.0};
  double correction_min{-5.0};
  double correction_max{3.0};
  double integral_limit{3.0};
  double trim_frequency{7.8};
  double rate_filter_time{0.15};
  double climb_rate_up{0.8};
  double climb_rate_down{0.8};
  double climb_feedforward{2.5};
  double climb_slew{1.5};
  double capture_lead_time{0.5};
  double descent_floor{1.0};
};

/// One attitude loop (v2's TailAxisConfig without the servo, which belongs to each control joint).
struct AxisControlConfig {
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double max_deflection{0.3};
  double integral_limit{0.2};
  double trim_setpoint{0.0};
  double trim_deflection{0.0};
  double stick_range{0.3};
  double stick_sign{1.0};
  double filter_time{0.08};
  double speed_reference{0.0};    ///< pitch only: airspeed hold
  double speed_gain{0.0};
  double speed_range{0.12};
  double speed_filter_time{0.4};
};

/// Yaw: a yaw damper plus the stick; turn coordination adds rudder with the roll command.
struct YawControlConfig {
  double damper_gain{0.0};        ///< rudder per unit yaw rate [rad per rad/s]
  double stick_range{0.3};        ///< rudder at full yaw stick [rad]
  double roll_coordination{0.0};  ///< rudder per unit roll command [rad/rad]
  double max_deflection{0.3};
  double filter_time{0.08};
};

struct ControllerSpec {
  HeightControlParams height{};
  AxisControlConfig pitch{};
  AxisControlConfig roll{};
  YawControlConfig yaw{};
  bool hold_height_after_start{true};
  bool ground_cutoff{true};
  double ground_cutoff_height{0.1};
};

struct LaunchSpec {
  Vec3 start_position{0.0, 0.0, 2.0};
  double start_pitch_up{0.1};
  double start_heading{0.0};
  double launch_speed{8.0};
  double launch_duration{1.0};
  double launch_gain{15.0};
  double launch_max_acceleration{40.0};
};

struct AeroSettings {
  double air_density{1.225};
  Vec3 wind{};
  double acceleration_filter_time{0.004};
  WakeParams wake{};
  DownwashModel downwash{};
  TurbulenceParams turbulence{};
  GustParams gust{};
  bool dynamic_stall{false};      ///< default for surfaces that do not say
  bool pitch_rate_effects{false}; ///< default for surfaces that do not say
  double flap_zero_hysteresis{0.02};
  double idle_cycle_time{1.0};
};

struct LogSettings {
  std::string wingbeat_csv;
  std::string torque_trace_csv;
  int torque_trace_decimation{5};
  std::string drive_wingbeat_csv;
};

struct Airframe {
  std::string name;
  std::string description;
  std::vector<AirframeLink> links;    ///< links[0] is the body; parents come before children
  Quat flight_frame{};                ///< flight frame (x fwd, y left, z up) in the body link frame
  std::vector<AirframeSurface> surfaces;
  BodyAeroSpec body{};
  DriveSpec drive{};
  std::vector<ControlSurfaceSpec> controls;
  ControllerSpec controller{};
  LaunchSpec launch{};
  AeroSettings aero{};
  LogSettings logs{};
  std::string source_path;            ///< file it was read from ("" if built in code)

  std::size_t dofCount() const;
  int linkIndex(const std::string& name) const;
  /// Index of the link whose joint has this name, or -1.
  int jointLink(const std::string& joint_name) const;

  /// Link frame in the body link frame with every joint at zero.
  Pose restPose(int link) const;
  double totalMass() const;
  /// Centre of mass with every joint at zero, body link frame.
  Vec3 centreOfMass() const;
  /// Planform area of the surfaces with role wing [m^2].
  double wingArea() const;
  /// Largest distance between wing tips along the flight frame y axis, joints at zero [m].
  double wingSpan() const;
  double wingAspectRatio() const;
  /// Area-weighted mean chord of the wings [m].
  double meanWingChord() const;
};

/// Reads an airframe.  `overrides` are "path=value" settings applied to the JSON first, e.g.
/// "aero.wake.enabled=true" or "surfaces.left_wing.strips=16".  Throws on errors with a message that
/// names the offending entry.
Airframe loadAirframe(const std::string& path, const std::vector<std::string>& overrides = {});
Airframe airframeFromJson(const Json& json);

/// Problems that do not stop a simulation but probably make it wrong (one message each).
std::vector<std::string> checkAirframe(const Airframe& airframe);

/// Human-readable summary (masses, areas, surfaces, joints, drive, controls).
std::string describeAirframe(const Airframe& airframe);

}  // namespace ornithopter
