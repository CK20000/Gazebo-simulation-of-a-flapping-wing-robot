// Aerodynamics of a whole airframe, without any simulator or ROS type.
//
// The caller (the Gazebo system, or the built-in FlightSim) copies the pose and velocity of every
// link into AeroInput, calls update() and applies AeroOutput::links (one wrench per link, about the
// link origin, world axes).  Everything else is telemetry: lift, thrust, attitude, wingbeat averages.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "ornithopter/airframe.hpp"
#include "ornithopter/atmosphere.hpp"
#include "ornithopter/control.hpp"
#include "ornithopter/link_state.hpp"
#include "ornithopter/wake.hpp"
#include "ornithopter/wingbeat_log.hpp"

namespace ornithopter {

struct AeroInput {
  double time{0.0};
  double dt{0.001};
  std::vector<LinkState> links;  ///< one per airframe link, in airframe order (links[0] = body)
  bool start_requested{false};   ///< true for the one update in which the "start" command arrived
  double head_stick{0.0};        ///< -1 .. +1, +1 = head to the right (only with a steerable head)
  double roll_stick{0.0};        ///< mixed into the head command
};

struct SurfaceTelemetry {
  Vec3 force{};                  ///< world axes [N]
  double lift{0.0};              ///< component normal to the flight path in the plane of symmetry [N]
  double thrust{0.0};            ///< component along the flight path [N]
  double twist{0.0};             ///< tip twist (compliant skin) [rad]
  double camber{0.0};            ///< mean camber / chord (compliant skin)
  double separated{0.0};         ///< mean degree of separation of the strips
};

struct AeroOutput {
  std::vector<Wrench> links;                 ///< per link, force at its origin + torque about it, world axes
  bool launch_active{false};
  Vec3 launch_acceleration{};                ///< apply mass * this to every link while launch_active

  ForceSample forces{};                      ///< instantaneous lift, thrust, airspeed ...
  Vec3 total_force{};                        ///< all aerodynamic forces, world axes [N]
  Vec3 total_moment_body{};                  ///< their moment about the centre of mass, flight-frame axes [N m]
  Vec3 velocity{};                           ///< body link velocity, world axes [m/s]
  Vec3 acceleration{};                       ///< filtered body link acceleration, world axes [m/s^2]
  double height{0.0};                        ///< body link z [m]
  Attitude attitude{};                       ///< of the flight frame
  double angle_of_attack{0.0};               ///< of the flight-frame x axis to the relative wind [rad]
  double sideslip{0.0};                      ///< positive = the bird moves towards its left through the air [rad]
  double downwash_angle{0.0};                ///< simple wing downwash at the tail (wake off) [rad]
  double head_deflection{0.0};               ///< head yaw, positive = turned to the left [rad]
  Vec3 air_velocity{};                       ///< wind + turbulence + gust at the bird, world [m/s]
  std::vector<double> joint_angle;           ///< per joint coordinate, measured from the link poses [rad]
  std::vector<double> joint_rate;            ///< [rad/s]
  std::vector<SurfaceTelemetry> surfaces;    ///< per surface
  double mean_flap_angle{0.0};               ///< mean tip-up angle of the driven wings [rad]

  bool wingbeat_completed{false};            ///< a wingbeat (detected from the flap angle) ended in this update
  WingbeatRecord wingbeat{};
};

class AeroLogic {
 public:
  explicit AeroLogic(const Airframe& airframe);

  AeroOutput update(const AeroInput& input);

  /// Forgets filters, averages, the wake and the launch assist (for a world reset).
  void reset();

  /// Pose of the body link for the "start" command.
  Pose startPose() const;

  /// Joins the motor data of one wingbeat (reported by the drive) with lift and thrust averaged over
  /// exactly that wingbeat; the row goes to the CSV file when one is open.
  WingbeatRecord recordDriveWingbeat(const WingbeatDriveSummary& summary);
  bool openWingbeatCsv(const std::string& path);

  const Airframe& airframe() const { return airframe_; }
  /// Centre of mass with the joints at zero, body link frame.
  const Vec3& centreOfMassBody() const { return centre_of_mass_body_; }
  const VortexWake& wake() const { return wake_; }

 private:
  struct MotionFilter {
    bool initialised{false};
    Vec3 previous_linear{};
    Vec3 previous_angular{};
    Vec3 linear_acceleration{};
    Vec3 angular_acceleration{};
  };
  void differentiate(const LinkState& link, double dt, MotionFilter& filter) const;
  void clearMemory();
  /// Bound circulation of every strip for this step with the wake (Newton iteration); fills `induced`.
  void solveCirculation(const std::vector<SurfaceMotion>& motions, const Vec3& wind, double density,
                        std::vector<std::vector<Vec3>>& induced);

  Airframe airframe_;
  Vec3 centre_of_mass_body_{};
  std::vector<MotionFilter> link_filters_;
  std::vector<SurfaceState> surface_states_;
  VortexWake wake_;
  Atmosphere atmosphere_;
  LowPassFilter head_servo_{};
  LowPassFilter wing_lift_coefficient_{};
  LowPassFilter flap_activity_{0.5};
  double launch_time_left_{0.0};
  bool flap_armed_{false};
  long wingbeat_index_{0};
  RunningAverage cycle_average_{};
  TimeWindowAverager window_{3.0};
  double last_drive_summary_time_{-1e9};
  WingbeatCsvWriter csv_{};
  std::vector<std::vector<Vec3>> induced_;  ///< induced velocity per strip of the last solve (held in between)
  double last_solve_time_{-1e9};
  std::vector<double> jacobian_;    ///< LU factors of the circulation Jacobian
  std::vector<double> jacobian_unfactored_;  ///< debug copy (ORNITHOPTER_DEBUG_WAKE=2)
  std::vector<std::size_t> pivot_;
  std::vector<int> joint_dof_;      ///< per link: index of its joint coordinate or -1
  std::vector<int> driven_links_;   ///< links of the driven wing joints
  std::vector<double> driven_up_sign_;
};

/// Joint angle and rate of every revolute joint from the poses and velocities of the links.
void measureJoints(const Airframe& airframe, const std::vector<LinkState>& links, std::vector<double>& angle,
                   std::vector<double>& rate);

/// Torques of the passive joint springs of the airframe (links[].joint.spring_stiffness), per joint coordinate.
std::vector<double> passiveJointTorques(const Airframe& airframe, const std::vector<double>& angle);

}  // namespace ornithopter
