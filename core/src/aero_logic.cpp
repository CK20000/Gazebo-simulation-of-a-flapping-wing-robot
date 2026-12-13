#include "ornithopter/aero_logic.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace ornithopter {

void measureJoints(const Airframe& airframe, const std::vector<LinkState>& links, std::vector<double>& angle,
                   std::vector<double>& rate) {
  angle.assign(airframe.dofCount(), 0.0);
  rate.assign(airframe.dofCount(), 0.0);
  for (std::size_t k = 1; k < airframe.links.size() && k < links.size(); ++k) {
    const AirframeLink& link = airframe.links[k];
    if (link.dof < 0) {
      continue;
    }
    const LinkState& parent = links[static_cast<std::size_t>(link.parent)];
    const LinkState& child = links[k];
    const std::size_t dof = static_cast<std::size_t>(link.dof);
    angle[dof] = hingeAngle(parent.orientation, child.orientation, link.joint_pose.orientation, link.axis);
    rate[dof] = hingeRate(parent.angular_velocity, child, link.axis);
  }
}

std::vector<double> passiveJointTorques(const Airframe& airframe, const std::vector<double>& angle) {
  std::vector<double> torque(airframe.dofCount(), 0.0);
  for (const AirframeLink& link : airframe.links) {
    if (link.dof >= 0 && link.spring_stiffness > 0.0 && static_cast<std::size_t>(link.dof) < angle.size()) {
      torque[static_cast<std::size_t>(link.dof)] =
          -link.spring_stiffness * (angle[static_cast<std::size_t>(link.dof)] - link.spring_reference);
    }
  }
  return torque;
}

AeroLogic::AeroLogic(const Airframe& airframe)
    : airframe_(airframe),
      wake_(airframe.aero.wake),
      atmosphere_(airframe.aero.wind, airframe.aero.turbulence, airframe.aero.gust),
      wing_lift_coefficient_(airframe.aero.downwash.time_constant) {
  centre_of_mass_body_ = airframe_.centreOfMass();
  head_servo_.setTimeConstant(airframe_.body.keel.head_time_constant);
  link_filters_.assign(airframe_.links.size(), MotionFilter{});
  surface_states_.assign(airframe_.surfaces.size(), SurfaceState{});
  std::vector<int> partners(airframe_.surfaces.size(), -1);
  for (std::size_t s = 0; s < airframe_.surfaces.size(); ++s) {
    partners[s] = airframe_.surfaces[s].partner;
  }
  wake_.setPartners(partners);
  joint_dof_.assign(airframe_.links.size(), -1);
  for (std::size_t k = 0; k < airframe_.links.size(); ++k) {
    joint_dof_[k] = airframe_.links[k].dof;
  }
  for (const DrivenJointSpec& joint : airframe_.drive.joints) {
    driven_links_.push_back(joint.link);
    driven_up_sign_.push_back(joint.up_sign * (joint.gain >= 0.0 ? 1.0 : -1.0));
  }
  if (!airframe_.logs.wingbeat_csv.empty()) {
    csv_.open(airframe_.logs.wingbeat_csv);
  }
}

bool AeroLogic::openWingbeatCsv(const std::string& path) { return csv_.open(path); }

Pose AeroLogic::startPose() const {
  // Attitude of the flight frame: nose up is a negative rotation about +y (y points left).
  const LaunchSpec& launch = airframe_.launch;
  const Quat flight = Quat::fromRpy(0.0, -launch.start_pitch_up, launch.start_heading);
  return Pose{launch.start_position, flight * airframe_.flight_frame.conjugate()};
}

void AeroLogic::clearMemory() {
  for (MotionFilter& filter : link_filters_) {
    filter = MotionFilter{};
  }
  for (SurfaceState& state : surface_states_) {
    state.reset();
  }
  wake_.reset();
  induced_.clear();
  last_solve_time_ = -1e9;
  jacobian_.clear();
  pivot_.clear();
  wing_lift_coefficient_.reset();
  cycle_average_.reset();
  window_.clear();
  flap_armed_ = false;
}

void AeroLogic::reset() {
  clearMemory();
  head_servo_.reset();
  flap_activity_.reset();
  atmosphere_.reset();
  launch_time_left_ = 0.0;
  last_drive_summary_time_ = -1e9;
}

void AeroLogic::differentiate(const LinkState& link, double dt, MotionFilter& filter) const {
  if (!filter.initialised) {
    filter.previous_linear = link.linear_velocity;
    filter.previous_angular = link.angular_velocity;
    filter.linear_acceleration = Vec3{};
    filter.angular_acceleration = Vec3{};
    filter.initialised = true;
    return;
  }
  const double blend = dt / (std::max(airframe_.aero.acceleration_filter_time, 0.0) + dt);
  const Vec3 raw_linear = (link.linear_velocity - filter.previous_linear) / dt;
  const Vec3 raw_angular = (link.angular_velocity - filter.previous_angular) / dt;
  filter.linear_acceleration += (raw_linear - filter.linear_acceleration) * blend;
  filter.angular_acceleration += (raw_angular - filter.angular_acceleration) * blend;
  filter.previous_linear = link.linear_velocity;
  filter.previous_angular = link.angular_velocity;
}

void AeroLogic::solveCirculation(const std::vector<SurfaceMotion>& motions, const Vec3& wind, double density,
                                 std::vector<std::vector<Vec3>>& induced) {
  // Bound circulation of this step: Gamma = F(Gamma), where F evaluates every strip with the velocity
  // the wake and the attached rings induce for Gamma.  Each strip's F depends only on the induced
  // velocity at that strip, so the Jacobian is I - G A with G the gradient of a strip's circulation
  // with respect to its induced velocity and A the influence of the attached rings.  The Jacobian of
  // the first iteration is kept for the following ones (chord method); every step is backtracked
  // until it lowers the residual (near the stall a strip's circulation can grow with its own downwash).
  const std::size_t surface_count = airframe_.surfaces.size();
  const std::size_t total = wake_.stripCount();
  std::vector<double> gamma(total, 0.0);
  for (std::size_t s = 0; s < surface_count; ++s) {
    const std::vector<double>& previous = surface_states_[s].circulation;
    for (std::size_t i = 0; i < previous.size() && wake_.stripOffset(s) + i < total; ++i) {
      gamma[wake_.stripOffset(s) + i] = previous[i];
    }
  }
  // Only the surfaces resolved by the lifting line take part; the others (low aspect ratio) feel the
  // result but act on nobody, so their loads are computed afterwards with the final induced velocity.
  const auto evaluate = [&](const std::vector<std::vector<Vec3>>& velocities, std::vector<double>& result) {
    result.assign(total, 0.0);
    for (std::size_t s = 0; s < surface_count; ++s) {
      const AirframeSurface& surface = airframe_.surfaces[s];
      if (!surface.sheds_wake) {
        const std::vector<double>& held = surface_states_[s].circulation;
        for (std::size_t i = 0; i < held.size() && wake_.stripOffset(s) + i < total; ++i) {
          result[wake_.stripOffset(s) + i] = held[i];
        }
        continue;
      }
      // dt = 0: the states are read, not advanced.
      computeSurfaceLoads(surface.model, motions[s], wind, density, false, 0.0, &surface_states_[s], &velocities[s]);
      const std::vector<double>& circulation = surface_states_[s].circulation;
      for (std::size_t i = 0; i < circulation.size(); ++i) {
        result[wake_.stripOffset(s) + i] = circulation[i];
      }
    }
  };
  const auto residualNorm = [&](const std::vector<double>& point, const std::vector<double>& value) {
    double largest = 0.0;
    for (std::size_t t = 0; t < total; ++t) {
      largest = std::max(largest, std::fabs(value[t] - point[t]));
    }
    return largest;
  };

  // The first evaluation sets each strip's degree of separation for this step; the solve keeps it.
  std::vector<double> value;
  wake_.induced(gamma, induced);
  evaluate(induced, value);
  for (SurfaceState& state : surface_states_) {
    state.freeze_separation = true;
  }
  evaluate(induced, value);
  double residual = residualNorm(gamma, value);
  std::vector<double>& jacobian = jacobian_;
  std::vector<std::size_t>& pivot = pivot_;
  jacobian.clear();  // rebuilt below for the geometry of this solve
  const bool debug = std::getenv("ORNITHOPTER_DEBUG_WAKE") != nullptr;
  const int iterations = std::max(airframe_.aero.wake.newton_iterations, 1);
  for (int iteration = 0; iteration < iterations; ++iteration) {
    double scale = 1e-6;
    for (double entry : value) {
      scale = std::max(scale, std::fabs(entry));
    }
    if (debug) {
      std::size_t worst_strip = 0;
      for (std::size_t t = 0; t < total; ++t) {
        if (std::fabs(value[t] - gamma[t]) > std::fabs(value[worst_strip] - gamma[worst_strip])) {
          worst_strip = t;
        }
      }
      std::size_t worst_surface = 0;
      for (std::size_t s = 0; s < surface_count; ++s) {
        if (wake_.stripOffset(s) <= worst_strip) {
          worst_surface = s;
        }
      }
      std::fprintf(stderr, "newton %d: residual %.3e scale %.3e worst strip %zu (surface %zu strip %zu) gamma %.3e F %.3e\n",
                   iteration, residual, scale, worst_strip, worst_surface, worst_strip - wake_.stripOffset(worst_surface),
                   gamma[worst_strip], value[worst_strip]);
    }
    if (residual < 1e-6 * scale) {
      break;
    }
    if (jacobian.empty()) {
      // Gradient of each strip's circulation with respect to its induced velocity (one perturbation per axis).
      const double delta = 1e-3;  // [m/s]
      std::vector<std::array<double, 3>> gradient(total, std::array<double, 3>{0.0, 0.0, 0.0});
      for (int axis = 0; axis < 3; ++axis) {
        std::vector<std::vector<Vec3>> shifted = induced;
        for (std::vector<Vec3>& strips : shifted) {
          for (Vec3& velocity : strips) {
            (axis == 0 ? velocity.x : axis == 1 ? velocity.y : velocity.z) += delta;
          }
        }
        std::vector<double> perturbed;
        evaluate(shifted, perturbed);
        for (std::size_t t = 0; t < total; ++t) {
          gradient[t][static_cast<std::size_t>(axis)] = (perturbed[t] - value[t]) / delta;
        }
      }
      jacobian.assign(total * total, 0.0);
      for (std::size_t t = 0; t < total; ++t) {
        for (std::size_t j = 0; j < total; ++j) {
          const Vec3& a = wake_.influence(t, j);
          jacobian[t * total + j] =
              (t == j ? 1.0 : 0.0) - (gradient[t][0] * a.x + gradient[t][1] * a.y + gradient[t][2] * a.z);
        }
      }
      if (debug) {
        jacobian_unfactored_ = jacobian;
      }
      // LU decomposition with partial pivoting (whole rows swapped), kept for the following iterations.
      pivot.assign(total, 0);
      for (std::size_t column = 0; column < total; ++column) {
        std::size_t best = column;
        for (std::size_t row = column + 1; row < total; ++row) {
          if (std::fabs(jacobian[row * total + column]) > std::fabs(jacobian[best * total + column])) {
            best = row;
          }
        }
        pivot[column] = best;
        if (best != column) {
          for (std::size_t k = 0; k < total; ++k) {
            std::swap(jacobian[column * total + k], jacobian[best * total + k]);
          }
        }
        double diagonal = jacobian[column * total + column];
        if (std::fabs(diagonal) < 1e-9) {
          diagonal = jacobian[column * total + column] = diagonal < 0.0 ? -1e-9 : 1e-9;
        }
        for (std::size_t row = column + 1; row < total; ++row) {
          const double factor = jacobian[row * total + column] / diagonal;
          jacobian[row * total + column] = factor;
          if (factor == 0.0) {
            continue;
          }
          for (std::size_t k = column + 1; k < total; ++k) {
            jacobian[row * total + k] -= factor * jacobian[column * total + k];
          }
        }
      }
    }
    if (debug && iteration == 0 && std::getenv("ORNITHOPTER_DEBUG_WAKE")[0] == '2') {
      // Compare the Jacobian's columns with finite differences of F (debug only).
      double worst = 0.0;
      std::size_t worst_column = 0;
      double worst_scale = 0.0;
      for (std::size_t j = 0; j < total; j += 3) {
        std::vector<double> shifted_gamma = gamma;
        const double epsilon = 1e-4;
        shifted_gamma[j] += epsilon;
        std::vector<std::vector<Vec3>> shifted_induced;
        wake_.induced(shifted_gamma, shifted_induced);
        std::vector<double> shifted_value;
        evaluate(shifted_induced, shifted_value);
        for (std::size_t t = 0; t < total; ++t) {
          const double numeric = (shifted_value[t] - value[t]) / epsilon;
          // analytic dF_t/dGamma_j = G_t . A_tj
          const Vec3& a = wake_.influence(t, j);
          (void)a;
          const double analytic = (t == j ? 1.0 : 0.0) - jacobian_unfactored_[t * total + j];
          const double error = std::fabs(numeric - analytic);
          if (error > worst) {
            worst = error;
            worst_column = j;
            worst_scale = numeric;
          }
        }
      }
      std::fprintf(stderr, "  jacobian check: worst |dF/dG error| %.3e at column %zu (numeric %.3e)\n", worst, worst_column,
                   worst_scale);
    }
    // Newton step: J step = F(Gamma) - Gamma (permute first, then substitute).
    std::vector<double> step(total, 0.0);
    for (std::size_t t = 0; t < total; ++t) {
      step[t] = value[t] - gamma[t];
    }
    for (std::size_t column = 0; column < total; ++column) {
      std::swap(step[column], step[pivot[column]]);
    }
    for (std::size_t column = 0; column < total; ++column) {
      for (std::size_t row = column + 1; row < total; ++row) {
        step[row] -= jacobian[row * total + column] * step[column];
      }
    }
    for (std::size_t row = total; row-- > 0;) {
      double sum = step[row];
      for (std::size_t k = row + 1; k < total; ++k) {
        sum -= jacobian[row * total + k] * step[k];
      }
      step[row] = sum / jacobian[row * total + row];
    }
    // Backtracking line search on the residual.
    double factor = 1.0;
    bool improved = false;
    std::vector<double> trial(total, 0.0);
    std::vector<double> trial_value;
    std::vector<std::vector<Vec3>> trial_induced;
    for (int halving = 0; halving < 6; ++halving) {
      for (std::size_t t = 0; t < total; ++t) {
        trial[t] = gamma[t] + factor * step[t];
      }
      wake_.induced(trial, trial_induced);
      evaluate(trial_induced, trial_value);
      const double trial_residual = residualNorm(trial, trial_value);
      if (trial_residual < residual) {
        gamma = trial;
        value = trial_value;
        induced = trial_induced;
        residual = trial_residual;
        improved = true;
        break;
      }
      factor *= 0.5;
    }
    if (!improved) {
      break;  // the linearisation does not help from here: keep the best point found
    }
  }
  for (SurfaceState& state : surface_states_) {
    state.freeze_separation = false;
  }
  wake_.induced(gamma, induced);
}

AeroOutput AeroLogic::update(const AeroInput& input) {
  AeroOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;
  const double density = airframe_.aero.air_density;
  const std::size_t link_count = airframe_.links.size();
  if (input.links.size() != link_count) {
    return output;  // the caller could not read every link (yet)
  }
  output.links.assign(link_count, Wrench{});

  if (input.start_requested) {
    launch_time_left_ = airframe_.launch.launch_duration;
    clearMemory();
  }

  for (std::size_t k = 0; k < link_count; ++k) {
    differentiate(input.links[k], dt, link_filters_[k]);
  }
  measureJoints(airframe_, input.links, output.joint_angle, output.joint_rate);
  const auto joint_up_rate = [&](int link, double up_sign) {
    if (link < 0 || joint_dof_[static_cast<std::size_t>(link)] < 0) {
      return 0.0;
    }
    return up_sign * output.joint_rate[static_cast<std::size_t>(joint_dof_[static_cast<std::size_t>(link)])];
  };
  const auto joint_up_angle = [&](int link, double up_sign) {
    if (link < 0 || joint_dof_[static_cast<std::size_t>(link)] < 0) {
      return 0.0;
    }
    return up_sign * output.joint_angle[static_cast<std::size_t>(joint_dof_[static_cast<std::size_t>(link)])];
  };

  // ---- flight frame: flight direction and lift direction in the plane of symmetry -----------------------
  const LinkState& body = input.links[0];
  const Quat flight_orientation = body.orientation * airframe_.flight_frame;
  const Vec3 forward = flight_orientation.rotate(Vec3{1.0, 0.0, 0.0});
  const Vec3 left = flight_orientation.rotate(Vec3{0.0, 1.0, 0.0});
  const Vec3 up = flight_orientation.rotate(Vec3{0.0, 0.0, 1.0});
  const Vec3 wind = atmosphere_.update(input.time, dt, body.position.z, (body.linear_velocity - atmosphere_.velocity()).norm());
  output.air_velocity = wind;
  const Vec3 air_relative = body.linear_velocity - wind;  // body relative to the air
  const double airspeed = air_relative.norm();
  const Vec3 in_plane = removeSpanwiseComponent(air_relative, left);
  Vec3 flight_direction = forward;
  Vec3 lift_direction = up;
  if (in_plane.norm() > 0.2) {
    flight_direction = normalized(in_plane, forward);
    lift_direction = normalized(cross(-left, flight_direction), up);  // "right" x flight direction
  }

  // ---- lifting surfaces ---------------------------------------------------------------------------------------
  const std::size_t surface_count = airframe_.surfaces.size();
  output.surfaces.assign(surface_count, SurfaceTelemetry{});
  const bool wake_on = airframe_.aero.wake.enabled;

  std::vector<SurfaceMotion> motions(surface_count);
  for (std::size_t s = 0; s < surface_count; ++s) {
    const AirframeSurface& surface = airframe_.surfaces[s];
    const std::size_t k = static_cast<std::size_t>(surface.link);
    SurfaceMotion& motion = motions[s];
    motion.position = input.links[k].position;
    motion.orientation = input.links[k].orientation;
    motion.linear_velocity = input.links[k].linear_velocity;
    motion.angular_velocity = input.links[k].angular_velocity;
    motion.linear_acceleration = link_filters_[k].linear_acceleration;
    motion.angular_acceleration = link_filters_[k].angular_acceleration;
    motion.flap_rate = joint_up_rate(surface.twist_joint_link, surface.twist_up_sign);
  }

  std::vector<std::vector<Vec3>> induced;
  std::vector<WakeSurfaceFrame> frames;
  if (wake_on) {
    frames.resize(surface_count);
    for (std::size_t s = 0; s < surface_count; ++s) {
      const AirframeSurface& surface = airframe_.surfaces[s];
      frames[s].geometry = &surface.model.geometry;
      frames[s].link = Pose{motions[s].position, motions[s].orientation};
      frames[s].strip_twist = &surface_states_[s].strip_twist;
      frames[s].circulation = &surface_states_[s].circulation;
      frames[s].sheds = surface.sheds_wake;
    }
    // Full implicit solve every solve_interval; in between the induced velocities are held (the wake
    // evolves over chord lengths, about 13 ms for bird2, not within a millisecond).
    const bool due = input.time - last_solve_time_ >= airframe_.aero.wake.solve_interval - 1e-12 ||
                     input.time < last_solve_time_ || induced_.size() != surface_count;
    if (due) {
      wake_.prepare(frames, body.position, wind - body.linear_velocity, input.time);
      solveCirculation(motions, wind, density, induced_);
      last_solve_time_ = input.time;
    } else {
      wake_.updateNodes(frames);
    }
    induced = induced_;
  }

  Vec3 wing_force{};
  const auto compute = [&](std::size_t s, const Vec3& air) {
    const AirframeSurface& surface = airframe_.surfaces[s];
    const SurfaceLoads loads = computeSurfaceLoads(surface.model, motions[s], air, density, false, dt, &surface_states_[s],
                                                   wake_on && s < induced.size() ? &induced[s] : nullptr);
    Wrench& wrench = output.links[static_cast<std::size_t>(surface.link)];
    wrench.force += loads.force;
    wrench.torque += loads.torque_about_origin;
    SurfaceTelemetry& telemetry = output.surfaces[s];
    telemetry.force = loads.force;
    telemetry.lift = dot(loads.force, lift_direction);
    telemetry.thrust = dot(loads.force, flight_direction);
    const SurfaceState& state = surface_states_[s];
    telemetry.twist = state.twist;
    double camber_sum = 0.0;
    for (double camber : state.camber) {
      camber_sum += camber;
    }
    telemetry.camber = state.camber.empty() ? 0.0 : camber_sum / static_cast<double>(state.camber.size());
    double separated = 0.0;
    for (double attached : state.attached) {
      separated += 1.0 - attached;
    }
    telemetry.separated = state.attached.empty() ? 0.0 : separated / static_cast<double>(state.attached.size());
    if (surface.role == SurfaceRole::kWing) {
      wing_force += loads.force;
    }
  };

  // Surfaces without the simple downwash first (the wings): their lift sets the downwash.
  for (std::size_t s = 0; s < surface_count; ++s) {
    if (wake_on || !airframe_.surfaces[s].legacy_downwash) {
      compute(s, wind);
    }
  }
  const double dynamic_pressure = 0.5 * density * airspeed * airspeed;
  if (!wake_on) {
    double wing_lift_coefficient = 0.0;
    const double wing_area = airframe_.wingArea();
    if (airspeed > 1.0 && wing_area > 0.0) {
      wing_lift_coefficient =
          clampValue(dot(wing_force, lift_direction) / (dynamic_pressure * wing_area), -2.0, 2.0);
    }
    const double filtered_coefficient = wing_lift_coefficient_.update(wing_lift_coefficient, dt);
    output.downwash_angle = airframe_.aero.downwash.factor * filtered_coefficient;
    const Vec3 induced_velocity = lift_direction * (-output.downwash_angle * airspeed);
    for (std::size_t s = 0; s < surface_count; ++s) {
      if (airframe_.surfaces[s].legacy_downwash) {
        compute(s, wind + induced_velocity);
      }
    }
  }
  if (wake_on) {
    wake_.advance(input.time + dt, dt, frames, wind);
  }

  // ---- fuselage drag ---------------------------------------------------------------------------------------------
  const BodyAeroSpec& body_aero = airframe_.body;
  const Quat& flight = flight_orientation;
  Wrench& body_wrench = output.links[0];
  {
    const Vec3 drag_point = flight.rotate(body_aero.drag.reference_point);
    const Vec3 point_velocity = body.linear_velocity + cross(body.angular_velocity, drag_point) - wind;
    const Vec3 point_velocity_body = flight.inverseRotate(point_velocity);
    const double point_speed = point_velocity.norm();
    const Vec3& drag_area = body_aero.drag.drag_area;
    const Vec3 drag_body{-0.5 * density * point_speed * drag_area.x * point_velocity_body.x,
                         -0.5 * density * point_speed * drag_area.y * point_velocity_body.y,
                         -0.5 * density * point_speed * drag_area.z * point_velocity_body.z};
    const Vec3 drag_world = flight.rotate(drag_body);
    body_wrench.force += drag_world;
    body_wrench.torque += cross(drag_point, drag_world);
  }

  // ---- fuselage plate (keel) and head: side force slice by slice ----------------------------------------------
  const KeelModel& keel = body_aero.keel;
  double head_deflection = 0.0;
  if (keel.head_max_deflection != 0.0) {
    const double command = clampValue(
        normaliseStickCommand(input.head_stick) + body_aero.head_roll_mix * normaliseStickCommand(input.roll_stick),
        -1.0, 1.0);
    // Stick +1 = to the right; a head turned to the right is a negative rotation about body z.
    head_deflection = head_servo_.update(-command * std::fabs(keel.head_max_deflection), dt);
  }
  output.head_deflection = head_deflection;
  const double cos_head = std::cos(head_deflection);
  const double sin_head = std::sin(head_deflection);
  for (const KeelStation& station : keel.stations) {
    Vec3 point{station.x, keel.plane_y, station.z};
    Vec3 tangent{1.0, 0.0, 0.0};
    Vec3 normal{0.0, 1.0, 0.0};
    if (station.x > keel.head_hinge_x && head_deflection != 0.0) {
      const double ahead = station.x - keel.head_hinge_x;
      point = Vec3{keel.head_hinge_x + ahead * cos_head, keel.plane_y + ahead * sin_head, station.z};
      tangent = Vec3{cos_head, sin_head, 0.0};
      normal = Vec3{-sin_head, cos_head, 0.0};
    }
    const Vec3 arm = flight.rotate(point);
    const Vec3 normal_world = flight.rotate(normal);
    const Vec3 slice_velocity = body.linear_velocity + cross(body.angular_velocity, arm) - wind;
    const double axial = dot(slice_velocity, flight.rotate(tangent));
    const double cross_flow = dot(slice_velocity, normal_world);
    const double side = -0.5 * density * station.height * keel.slice_length *
                        (keel.potential_factor * std::fabs(axial) * cross_flow +
                         keel.vortex_factor * cross_flow * std::fabs(cross_flow));
    const Vec3 slice_force = normal_world * side;
    body_wrench.force += slice_force;
    body_wrench.torque += cross(arm, slice_force);
  }

  // ---- optional vertical fin plate --------------------------------------------------------------------------------
  const FinModel& fin = body_aero.fin;
  if (fin.area > 0.0) {
    const Vec3 arm = flight.rotate(fin.position);
    const Vec3 fin_velocity = body.linear_velocity + cross(body.angular_velocity, arm) - wind;
    const double axial = dot(fin_velocity, forward);
    const double cross_flow = dot(fin_velocity, left);
    const double side = -0.5 * density * fin.area *
                        (fin.liftSlope() * std::fabs(axial) * cross_flow +
                         fin.cross_flow_drag * cross_flow * std::fabs(cross_flow));
    const Vec3 fin_force = left * side;
    body_wrench.force += fin_force;
    body_wrench.torque += cross(arm, fin_force);
  }

  // ---- totals ------------------------------------------------------------------------------------------------------
  const Vec3 centre_of_mass = body.orientation.rotate(centre_of_mass_body_);  // from the body link origin
  Vec3 total_force{};
  Vec3 total_moment{};
  for (std::size_t k = 0; k < link_count; ++k) {
    const Vec3 origin = input.links[k].position - body.position;
    total_force += output.links[k].force;
    total_moment += output.links[k].torque + cross(origin - centre_of_mass, output.links[k].force);
  }
  output.total_force = total_force;
  output.total_moment_body = flight.inverseRotate(total_moment);
  output.velocity = body.linear_velocity;
  output.acceleration = link_filters_[0].linear_acceleration;
  output.height = body.position.z;
  output.attitude = attitudeFromOrientation(flight);
  const Vec3 air_relative_body = flight.inverseRotate(air_relative);
  output.angle_of_attack = airspeed > 0.2 ? std::atan2(-air_relative_body.z, air_relative_body.x) : 0.0;
  output.sideslip = airspeed > 0.2 ? std::atan2(air_relative_body.y, air_relative_body.x) : 0.0;

  ForceSample sample;
  sample.time = input.time + dt;
  sample.dt = dt;
  sample.lift = dot(total_force, lift_direction);
  sample.thrust = dot(total_force, flight_direction);
  sample.wing_lift = dot(wing_force, lift_direction);
  sample.wing_thrust = dot(wing_force, flight_direction);
  sample.airspeed = airspeed;
  sample.pitch_up = output.attitude.pitch_up;
  sample.height = output.height;
  output.forces = sample;

  // ---- wingbeat averages: one wingbeat = mean flap angle rising through zero ------------------------------------
  cycle_average_.add(sample);
  window_.add(sample);
  double flap = 0.0;
  double flap_rate = 0.0;
  for (std::size_t w = 0; w < driven_links_.size(); ++w) {
    flap += joint_up_angle(driven_links_[w], driven_up_sign_[w]);
    flap_rate += std::fabs(joint_up_rate(driven_links_[w], driven_up_sign_[w]));
  }
  if (!driven_links_.empty()) {
    flap /= static_cast<double>(driven_links_.size());
    flap_rate /= static_cast<double>(driven_links_.size());
  }
  output.mean_flap_angle = flap;
  const double activity = flap_activity_.update(flap_rate, dt);
  bool finished = false;
  bool flapping = false;
  if (!driven_links_.empty()) {
    if (flap < -airframe_.aero.flap_zero_hysteresis) {
      flap_armed_ = true;
    } else if (flap_armed_ && flap >= 0.0) {
      flap_armed_ = false;
      finished = true;
      flapping = true;
    }
  }
  if (!finished && activity < 0.05 && cycle_average_.duration() >= airframe_.aero.idle_cycle_time) {
    finished = true;  // wings at rest: report a plain time average
    flap_armed_ = false;
  }
  if (finished) {
    const ForceSample mean = cycle_average_.mean();
    WingbeatRecord record;
    record.index = ++wingbeat_index_;
    record.time_end = sample.time;
    record.period = cycle_average_.duration();
    record.frequency = flapping && record.period > 0.0 ? 1.0 / record.period : 0.0;
    record.lift = mean.lift;
    record.thrust = mean.thrust;
    record.wing_lift = mean.wing_lift;
    record.wing_thrust = mean.wing_thrust;
    record.airspeed = mean.airspeed;
    record.pitch_up = mean.pitch_up;
    record.height = mean.height;
    cycle_average_.reset();
    // When the flapping drive reports its wingbeats, recordDriveWingbeat() writes the rows instead.
    if (csv_.isOpen() && sample.time - last_drive_summary_time_ > 2.0) {
      csv_.write(record);
    }
    output.wingbeat_completed = true;
    output.wingbeat = record;
  }

  // ---- launch assist: a uniform acceleration field, so no link is pushed relative to another -------------------
  if (launch_time_left_ > 0.0) {
    const LaunchSpec& launch = airframe_.launch;
    const Vec3 target{launch.launch_speed * std::cos(launch.start_heading),
                      launch.launch_speed * std::sin(launch.start_heading), 0.0};
    Vec3 acceleration = (target - body.linear_velocity) * launch.launch_gain;
    const double magnitude = acceleration.norm();
    if (magnitude > launch.launch_max_acceleration && magnitude > 0.0) {
      acceleration *= launch.launch_max_acceleration / magnitude;
    }
    acceleration.z += kGravity;  // the launcher carries the weight
    output.launch_active = true;
    output.launch_acceleration = acceleration;
    launch_time_left_ -= dt;
  }
  return output;
}

WingbeatRecord AeroLogic::recordDriveWingbeat(const WingbeatDriveSummary& summary) {
  WingbeatRecord record;
  record.index = summary.index;
  record.time_end = summary.time_end;
  record.period = summary.period;
  record.frequency = summary.frequency;
  ForceSample mean;
  if (window_.average(summary.time_end - summary.period, summary.time_end, mean)) {
    record.lift = mean.lift;
    record.thrust = mean.thrust;
    record.wing_lift = mean.wing_lift;
    record.wing_thrust = mean.wing_thrust;
    record.airspeed = mean.airspeed;
    record.pitch_up = mean.pitch_up;
    record.height = mean.height;
  }
  applyDriveSummary(summary, record);
  last_drive_summary_time_ = summary.time_end;
  if (csv_.isOpen()) {
    csv_.write(record);
  }
  return record;
}

}  // namespace ornithopter
