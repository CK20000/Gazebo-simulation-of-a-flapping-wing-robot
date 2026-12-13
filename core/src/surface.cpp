#include "ornithopter/surface.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ornithopter {

double SurfaceGeometry::area() const {
  double total = 0.0;
  for (const StripGeometry& strip : strips) {
    total += strip.chord * strip.width;
  }
  return total;
}

double SurfaceGeometry::span() const {
  double total = 0.0;
  for (const StripGeometry& strip : strips) {
    total += strip.width;
  }
  return total;
}

double SurfaceGeometry::meanAerodynamicChord() const {
  double numerator = 0.0;
  double denominator = 0.0;
  for (const StripGeometry& strip : strips) {
    numerator += strip.chord * strip.chord * strip.width;
    denominator += strip.chord * strip.width;
  }
  return denominator > 0.0 ? numerator / denominator : 0.0;
}

Vec3 SurfaceGeometry::areaCentroidQuarterChord() const {
  Vec3 weighted{};
  double total = 0.0;
  for (const StripGeometry& strip : strips) {
    const double strip_area = strip.chord * strip.width;
    weighted += (strip.leading_edge - chord_axis * (0.25 * strip.chord)) * strip_area;
    total += strip_area;
  }
  return total > 0.0 ? weighted / total : Vec3{};
}

double membraneCamber(double pressure, double free_length, double stiffness, double pretension, double slack) {
  const double load = std::fabs(pressure) * free_length;  // [N/m]
  if (!(load > 0.0)) {
    return 0.0;
  }
  const double tension = std::max(pretension, 0.0);
  const double elastic = std::max(stiffness, 0.0);
  const double slack_ratio = std::max(slack, 0.0);
  // Circular-arc skin of camber e: strain (8/3) e^2 - slack, curvature 8 e / length.
  const double taut_camber = std::sqrt(3.0 * slack_ratio / 8.0);  // where the slack is used up
  if (tension > 0.0 && load <= 8.0 * tension * taut_camber) {
    return load / (8.0 * tension);  // the pretension alone carries the load
  }
  if (!(elastic > 0.0)) {
    return tension > 0.0 ? load / (8.0 * tension) : 0.5;  // nothing stiffens the skin
  }
  const auto residual = [&](double camber) {
    const double strain = (8.0 / 3.0) * camber * camber - slack_ratio;
    return 8.0 * camber * (tension + elastic * std::max(strain, 0.0)) - load;
  };
  double low = taut_camber;  // residual <= 0 here
  double high = std::max(2.0 * taut_camber, 1e-3);
  while (residual(high) < 0.0 && high < 10.0) {
    high *= 2.0;
  }
  for (int iteration = 0; iteration < 50; ++iteration) {
    const double middle = 0.5 * (low + high);
    if (residual(middle) < 0.0) {
      low = middle;
    } else {
      high = middle;
    }
  }
  return 0.5 * (low + high);
}

SurfaceLoads computeSurfaceLoads(const SurfaceModel& model, const SurfaceMotion& motion, const Vec3& air_velocity,
                                 double air_density, bool keep_strip_detail) {
  return computeSurfaceLoads(model, motion, air_velocity, air_density, keep_strip_detail, 0.0, nullptr, nullptr);
}

namespace {

/// Resizes a per-strip vector of the state when the strip count changed; returns true when it did.
bool ensureSize(std::vector<double>& values, std::size_t count, double fill = 0.0) {
  if (values.size() == count) {
    return false;
  }
  values.assign(count, fill);
  return true;
}

}  // namespace

SurfaceLoads computeSurfaceLoads(const SurfaceModel& model, const SurfaceMotion& motion, const Vec3& air_velocity,
                                 double air_density, bool keep_strip_detail, double dt, SurfaceState* state,
                                 const std::vector<Vec3>* induced) {
  SurfaceLoads loads;
  const std::size_t strip_count = model.geometry.strips.size();
  if (keep_strip_detail) {
    loads.strips.reserve(strip_count);
  }
  const bool use_induced = induced != nullptr && induced->size() == strip_count;

  const Vec3& chord_axis = model.geometry.chord_axis;
  const Vec3& normal_axis = model.geometry.normal_axis;
  const TwistModel& twist = model.twist;
  const MembraneParams& membrane = model.membrane;

  // A compliant skin needs its memory; without it the surface is rigid.
  const bool compliant = membrane.enabled && state != nullptr;
  if (compliant) {
    ensureSize(state->camber, strip_count);
  }
  const bool elastic_twist = compliant && membrane.twist_compliance > 0.0;
  // Unsteady lift needs memory too.
  const UnsteadyParams& unsteady = model.unsteady;
  const bool lagging = unsteady.enabled && state != nullptr;
  if (lagging && state->lag_1.size() != strip_count) {
    state->lag_1.assign(strip_count, 0.0);
    state->lag_2.assign(strip_count, 0.0);
    state->previous_alpha.assign(strip_count, 0.0);
    state->alpha_known = false;
  }
  // Dynamic stall: the attached fraction of every strip is a state.
  const DynamicStallParams& stall = model.dynamic_stall;
  const bool dynamic_stall = stall.enabled && state != nullptr;
  if (dynamic_stall && state->attached.size() != strip_count) {
    state->attached.assign(strip_count, 1.0);
    state->previous_magnitude.assign(strip_count, 0.0);
    state->magnitude_rate.assign(strip_count, 0.0);
    state->magnitude_known = false;
  }
  // Pitch rate of the strips (rate of the passive twist).
  const bool pitch_rate = model.pitch_rate_effects && state != nullptr;
  if (pitch_rate && state->previous_strip_twist.size() != strip_count) {
    state->previous_strip_twist.assign(strip_count, 0.0);
    state->strip_twist_rate.assign(strip_count, 0.0);
    state->strip_twist_acceleration.assign(strip_count, 0.0);
    state->twist_known = false;
  }
  if (state != nullptr) {
    ensureSize(state->strip_twist, strip_count);
    ensureSize(state->circulation, strip_count);
    ensureSize(state->lift_coefficient, strip_count);
  }
  const bool frozen_separation =
      state != nullptr && state->freeze_separation && state->separation.size() == strip_count;
  if (state != nullptr && !frozen_separation) {
    ensureSize(state->separation, strip_count);
  }
  // Nose-up rotations are about chord x normal (the same for every strip, twisted or not).
  const Vec3 pitch_axis_world = motion.orientation.rotate(cross(chord_axis, normal_axis));
  double twist_moment = 0.0;  // nose-up moment about the spar, weighted with the twist shape [N m]

  for (std::size_t index = 0; index < strip_count; ++index) {
    const StripGeometry& strip = model.geometry.strips[index];
    // --- strip attitude: built-in incidence + washout + passive twist ---------------------------------
    // Passive twist is either the aeroelastic state of a compliant wing, or the kinematic law
    // "proportional to the flap rate" of the rigid-plate model.
    const double span_weight = std::pow(std::max(strip.span_fraction, 0.0), twist.span_exponent);
    const double passive_twist = elastic_twist ? state->twist * span_weight
                                               : twist.rate_gain * span_weight * motion.flap_rate;
    const double dynamic_twist = clampValue(passive_twist, -twist.max_dynamic_twist, twist.max_dynamic_twist);
    const double strip_twist = twist.incidence + twist.washout * strip.span_fraction + dynamic_twist;
    const double cos_twist = std::cos(strip_twist);
    const double sin_twist = std::sin(strip_twist);
    const Vec3 chord_local = chord_axis * cos_twist + normal_axis * sin_twist;
    const Vec3 normal_local = normal_axis * cos_twist - chord_axis * sin_twist;
    const Vec3 chord_world = motion.orientation.rotate(chord_local);
    const Vec3 normal_world = motion.orientation.rotate(normal_local);

    // --- pitching of the strip about its leading edge ------------------------------------------------------
    double twist_rate = 0.0;
    double twist_acceleration = 0.0;
    if (pitch_rate) {
      if (dt > 0.0) {
        if (state->twist_known) {
          const double raw_rate = (strip_twist - state->previous_strip_twist[index]) / dt;
          // Light filtering: the twist law follows the flap rate, whose derivative is noisy.
          const double blend = dt / (0.002 + dt);
          const double previous_rate = state->strip_twist_rate[index];
          state->strip_twist_rate[index] += blend * (raw_rate - previous_rate);
          const double raw_acceleration = (state->strip_twist_rate[index] - previous_rate) / dt;
          state->strip_twist_acceleration[index] += dt / (0.004 + dt) *
                                                    (raw_acceleration - state->strip_twist_acceleration[index]);
        }
        state->previous_strip_twist[index] = strip_twist;
      }
      twist_rate = state->strip_twist_rate[index];
      twist_acceleration = state->strip_twist_acceleration[index];
    }
    if (state != nullptr) {
      state->strip_twist[index] = strip_twist;
    }

    // --- section: the camber of the skin shifts the zero-lift angle and delays the stall --------------
    const double camber = compliant ? state->camber[index] : 0.0;
    AirfoilParams section = model.airfoil;
    if (compliant) {
      section.alpha_zero_lift -= 2.0 * camber;  // thin-aerofoil theory, parabolic camber line
      section.alpha_stall += membrane.stall_gain * std::fabs(camber);
    }

    StripLoad detail;
    detail.twist = strip_twist;
    detail.camber = camber;

    // --- circulatory part: velocity of the 3/4-chord point relative to the air ---------------------------
    const Vec3 control_point = motion.orientation.rotate(strip.leading_edge - chord_local * (0.75 * strip.chord));
    Vec3 strip_velocity = motion.linear_velocity + cross(motion.angular_velocity, control_point);
    if (pitch_rate) {
      // Nose-up pitching about the leading edge moves the 3/4-chord point towards the lower side.
      strip_velocity -= normal_world * (0.75 * strip.chord * twist_rate);
    }
    Vec3 local_air = air_velocity;
    if (use_induced) {
      local_air += (*induced)[index];
    }
    const Vec3 relative_velocity = strip_velocity - local_air;  // strip relative to the air
    const double along_chord = dot(relative_velocity, chord_world);
    const double along_normal = dot(relative_velocity, normal_world);
    const double speed_squared = along_chord * along_chord + along_normal * along_normal;
    double normal_force = 0.0;  // circulatory force towards the upper side [N]
    double circulation = 0.0;
    double lift_coefficient = 0.0;

    if (speed_squared > 1e-12) {
      const double speed = std::sqrt(speed_squared);
      // The air meets the lower side when the strip moves towards its lower side (along_normal < 0).
      const double alpha = std::atan2(-along_normal, along_chord);
      double effective_alpha = alpha;
      if (lagging) {
        // Each change of the angle of attack leaves a deficiency that decays with the distance
        // travelled (in semi-chords): the circulation catches up with the new angle only gradually.
        double& lag_1 = state->lag_1[index];
        double& lag_2 = state->lag_2[index];
        if (dt > 0.0) {
          const double travelled = 2.0 * speed * dt / std::max(strip.chord, 1e-9);
          const double change = state->alpha_known ? wrapPi(alpha - state->previous_alpha[index]) : 0.0;
          lag_1 = lag_1 * std::exp(-unsteady.rate_1 * travelled) +
                  unsteady.amplitude_1 * change * std::exp(-0.5 * unsteady.rate_1 * travelled);
          lag_2 = lag_2 * std::exp(-unsteady.rate_2 * travelled) +
                  unsteady.amplitude_2 * change * std::exp(-0.5 * unsteady.rate_2 * travelled);
          state->previous_alpha[index] = alpha;
        }
        effective_alpha = alpha - lag_1 - lag_2;
      }
      double separation = staticSeparation(section, effective_alpha);
      if (dynamic_stall) {
        // Goman-Khrabrov: the attached fraction lags behind its static value, which is read at an
        // angle shifted against the rate of |alpha|.
        const double magnitude = std::fabs(wrapPi(effective_alpha - section.alpha_zero_lift));
        double& attached = state->attached[index];
        if (dt > 0.0) {
          const double convective = std::max(strip.chord, 1e-6) / std::max(speed, 0.5);  // [s] per chord travelled
          const double tau_1 = clampValue(stall.separation_delay * convective, dt, 1.0);
          const double tau_2 = clampValue(stall.rate_delay * convective, 0.0, 1.0);
          const double raw_rate = state->magnitude_known ? (magnitude - state->previous_magnitude[index]) / dt : 0.0;
          double& magnitude_rate = state->magnitude_rate[index];
          magnitude_rate += dt / (std::max(stall.rate_filter_time, 0.0) + dt) * (clampValue(raw_rate, -50.0, 50.0) - magnitude_rate);
          const double shifted = std::max(magnitude - tau_2 * magnitude_rate, 0.0);
          const double target = 1.0 - staticSeparation(section, section.alpha_zero_lift + shifted);
          attached += dt / tau_1 * (target - attached);
          attached = clampValue(attached, 0.0, 1.0);
          state->previous_magnitude[index] = magnitude;
        }
        separation = 1.0 - attached;
      }
      if (frozen_separation) {
        separation = state->separation[index];
      } else if (state != nullptr) {
        state->separation[index] = separation;
      }
      const AirfoilCoefficients coefficients = evaluateAirfoil(section, effective_alpha, separation);
      const double dynamic_pressure_area = 0.5 * air_density * speed_squared * strip.chord * strip.width;

      // Drag opposes the motion through the air; lift is that direction turned 90 deg towards the upper side.
      const Vec3 lift_direction = (chord_world * (-along_normal) + normal_world * along_chord) / speed;
      const Vec3 drag_direction = (chord_world * (-along_chord) + normal_world * (-along_normal)) / speed;
      const Vec3 lift = lift_direction * (dynamic_pressure_area * coefficients.cl);
      const Vec3 drag = drag_direction * (dynamic_pressure_area * coefficients.cd);

      const Vec3 pressure_point =
          motion.orientation.rotate(strip.leading_edge - chord_local * (coefficients.cp * strip.chord));
      loads.circulatory_force += lift + drag;
      loads.torque_about_origin += cross(pressure_point, lift + drag);
      normal_force = dot(lift + drag, normal_world);
      twist_moment += span_weight * (-normal_force * coefficients.cp * strip.chord);

      // Bound circulation (Kutta-Joukowski, L' = rho V Gamma), signed along the strip from its root-side
      // boundary to its tip-side boundary (the direction of the bound vortex segment of the wake).
      Vec3 span_world = normalized(cross(normal_world, chord_world), Vec3{});
      if (model.geometry.boundary_leading_edge.size() == strip_count + 1) {
        span_world = normalized(motion.orientation.rotate(model.geometry.boundary_leading_edge[index + 1] -
                                                          model.geometry.boundary_leading_edge[index]),
                                span_world);
      }
      const Vec3 air_relative = -relative_velocity;  // air relative to the strip
      const Vec3 kj = cross(air_relative, span_world);
      const double kj_squared = kj.squaredNorm();
      if (kj_squared > 1e-9 && strip.width > 0.0) {
        circulation = dot(lift, kj) / (air_density * strip.width * kj_squared);
        const double bound = 1.5 * speed * strip.chord;  // |Gamma| <= 0.5 V c * CL with CL = 3
        circulation = clampValue(circulation, -bound, bound);
      }
      lift_coefficient = coefficients.cl;

      if (compliant) {
        // A cambered section carries a nose-down couple, -pi * camber * q c^2 per unit span (attached flow).
        const double camber_couple =
            -kPi * camber * (1.0 - coefficients.separation) * dynamic_pressure_area * strip.chord;
        loads.torque_about_origin += pitch_axis_world * camber_couple;
        twist_moment += span_weight * camber_couple;
      }

      detail.alpha = alpha;
      detail.effective_alpha = effective_alpha;
      detail.speed = speed;
      detail.separation = coefficients.separation;
      detail.lift = lift;
      detail.drag = drag;
      detail.application_point = pressure_point;
    }
    if (state != nullptr) {
      state->circulation[index] = circulation;
      state->lift_coefficient[index] = lift_coefficient;
    }

    // --- added mass: reaction to the acceleration of the mid-chord point normal to the chord ------------
    if (model.added_mass_factor > 0.0 || elastic_twist) {
      const Vec3 mid_chord = motion.orientation.rotate(strip.leading_edge - chord_local * (0.5 * strip.chord));
      Vec3 acceleration = motion.linear_acceleration + cross(motion.angular_acceleration, mid_chord) +
                          cross(motion.angular_velocity, cross(motion.angular_velocity, mid_chord));
      if (pitch_rate) {
        acceleration -= normal_world * (0.5 * strip.chord * twist_acceleration);
      }
      const double normal_acceleration = dot(acceleration, normal_world);
      double lagging_mass = 0.0;  // what hangs behind the spar and resists the acceleration [kg]
      if (model.added_mass_factor > 0.0) {
        const double added_mass =
            model.added_mass_factor * 0.25 * kPi * air_density * strip.chord * strip.chord * strip.width;
        const Vec3 reaction = normal_world * (-added_mass * normal_acceleration);
        loads.added_mass_force += reaction;
        loads.torque_about_origin += cross(mid_chord, reaction);
        detail.added_mass = reaction;
        lagging_mass += added_mass;
      }
      if (elastic_twist) {
        // The skin itself lags behind the accelerating spar (its weight is part of the link already,
        // so this only twists the wing, it adds no force).
        lagging_mass += membrane.areal_mass * strip.chord * strip.width;
        twist_moment += span_weight * lagging_mass * normal_acceleration * 0.5 * strip.chord;
      }
    }

    // --- the skin takes the shape that balances the load of this step ------------------------------------
    if (compliant && dt > 0.0) {
      const double pressure = normal_force / std::max(strip.chord * strip.width, 1e-12);
      const double free_length = membrane.free_chord_fraction * strip.chord;
      const double magnitude =
          membraneCamber(pressure, free_length, membrane.stiffness, membrane.pretension, membrane.slack) *
          membrane.free_chord_fraction;  // camber as a fraction of the whole chord
      const double target = (pressure >= 0.0 ? 1.0 : -1.0) * std::min(magnitude, std::fabs(membrane.max_camber));
      state->camber[index] += dt / (std::max(membrane.camber_time_constant, 0.0) + dt) * (target - camber);
    }

    if (keep_strip_detail) {
      loads.strips.push_back(detail);
    }
  }

  if (lagging && dt > 0.0) {
    state->alpha_known = true;
  }
  if (dynamic_stall && dt > 0.0) {
    state->magnitude_known = true;
  }
  if (pitch_rate && dt > 0.0) {
    state->twist_known = true;
  }
  if (elastic_twist && dt > 0.0) {
    const double limit = twist.max_dynamic_twist;
    const double target = clampValue(membrane.twist_compliance * twist_moment, -limit, limit);
    state->twist += dt / (std::max(membrane.twist_time_constant, 0.0) + dt) * (target - state->twist);
  }

  loads.force = loads.circulatory_force + loads.added_mass_force;
  return loads;
}

namespace {

double interpolate(const std::vector<PlanformStation>& stations, double span_fraction, bool want_chord) {
  const auto value_of = [want_chord](const PlanformStation& station) {
    return want_chord ? station.chord : station.leading_edge_chordwise;
  };
  if (span_fraction <= stations.front().span_fraction) {
    return value_of(stations.front());
  }
  if (span_fraction >= stations.back().span_fraction) {
    return value_of(stations.back());
  }
  for (std::size_t index = 1; index < stations.size(); ++index) {
    if (span_fraction <= stations[index].span_fraction) {
      const PlanformStation& low = stations[index - 1];
      const PlanformStation& high = stations[index];
      const double interval = high.span_fraction - low.span_fraction;
      const double weight = interval > 0.0 ? (span_fraction - low.span_fraction) / interval : 0.0;
      return value_of(low) + weight * (value_of(high) - value_of(low));
    }
  }
  return value_of(stations.back());
}

}  // namespace

SurfaceGeometry buildSurfaceGeometry(const std::string& name, const std::vector<PlanformStation>& stations,
                                     const PlanformLayout& layout, const Vec3& chord_axis, const Vec3& normal_axis,
                                     int strip_count) {
  if (stations.size() < 2) {
    throw std::invalid_argument("buildSurfaceGeometry: at least two planform stations are required");
  }
  if (strip_count < 1) {
    throw std::invalid_argument("buildSurfaceGeometry: strip_count must be positive");
  }
  for (std::size_t index = 1; index < stations.size(); ++index) {
    if (stations[index].span_fraction < stations[index - 1].span_fraction) {
      throw std::invalid_argument("buildSurfaceGeometry: stations must be ordered by span fraction");
    }
  }

  SurfaceGeometry geometry;
  geometry.name = name;
  geometry.chord_axis = normalized(chord_axis, Vec3{1.0, 0.0, 0.0});
  geometry.normal_axis = normalized(normal_axis, Vec3{0.0, 1.0, 0.0});
  const Vec3 span_axis = normalized(layout.span_axis, Vec3{0.0, 0.0, 1.0});

  const int samples = 8;  // sub-samples per strip, so strip areas follow the planform table closely
  geometry.strips.reserve(static_cast<std::size_t>(strip_count));
  std::vector<double> edge_offsets;
  edge_offsets.reserve(static_cast<std::size_t>(strip_count));
  for (int k = 0; k < strip_count; ++k) {
    const double low = static_cast<double>(k) / strip_count;
    const double high = static_cast<double>(k + 1) / strip_count;
    double chord_sum = 0.0;
    double edge_weighted = 0.0;
    for (int s = 0; s < samples; ++s) {
      const double fraction = low + (high - low) * (s + 0.5) / samples;
      const double chord = interpolate(stations, fraction, true);
      chord_sum += chord;
      edge_weighted += chord * interpolate(stations, fraction, false);
    }
    StripGeometry strip;
    strip.span_fraction = 0.5 * (low + high);
    strip.chord = chord_sum / samples;
    strip.width = (high - low) * layout.span_length;
    const double leading_edge_offset =
        chord_sum > 0.0 ? edge_weighted / chord_sum : interpolate(stations, strip.span_fraction, false);
    strip.leading_edge =
        layout.root + span_axis * (strip.span_fraction * layout.span_length) + geometry.chord_axis * leading_edge_offset;
    geometry.strips.push_back(strip);
    edge_offsets.push_back(leading_edge_offset);
  }
  // Strip boundaries for the vortex lattice: the mean of the two neighbouring strips (the end strips at
  // the ends), so that the lattice follows the strips even where the planform table has a step.
  geometry.boundary_leading_edge.reserve(static_cast<std::size_t>(strip_count) + 1);
  geometry.boundary_chord.reserve(static_cast<std::size_t>(strip_count) + 1);
  for (int k = 0; k <= strip_count; ++k) {
    const std::size_t low = static_cast<std::size_t>(k == 0 ? 0 : k - 1);
    const std::size_t high = static_cast<std::size_t>(k == strip_count ? strip_count - 1 : k);
    const double fraction = static_cast<double>(k) / strip_count;
    const double chord = 0.5 * (geometry.strips[low].chord + geometry.strips[high].chord);
    const double offset = 0.5 * (edge_offsets[low] + edge_offsets[high]);
    geometry.boundary_chord.push_back(chord);
    geometry.boundary_leading_edge.push_back(layout.root + span_axis * (fraction * layout.span_length) +
                                             geometry.chord_axis * offset);
  }
  return geometry;
}

}  // namespace ornithopter
