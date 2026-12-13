#include "ornithopter/wake.hpp"

#include <algorithm>
#include <cmath>

namespace ornithopter {

Vec3 VortexWake::segmentVelocity(const Vec3& a, const Vec3& b, double gamma, const Vec3& point, double core) {
  const Vec3 r0 = b - a;
  const Vec3 r1 = point - a;
  const Vec3 r2 = point - b;
  const double n1 = r1.norm();
  const double n2 = r2.norm();
  const double length_squared = r0.squaredNorm();
  if (n1 < 1e-12 || n2 < 1e-12 || length_squared < 1e-18) {
    return Vec3{};
  }
  const Vec3 c = cross(r1, r2);
  // |r1 x r2|^2 = h^2 |r0|^2 with h the distance from the line; the core replaces h^2 by h^2 + core^2.
  const double denominator = c.squaredNorm() + core * core * length_squared;
  if (denominator < 1e-30) {
    return Vec3{};
  }
  const double projection = dot(r0, r1 / n1 - r2 / n2);
  return c * (gamma / (4.0 * kPi) * projection / denominator);
}

void VortexWake::reset() {
  wakes_.clear();
  nodes_.clear();
  offsets_.clear();
  strip_total_ = 0;
  fixed_.clear();
  far_cache_.clear();
  influence_.clear();
  far_valid_ = false;
  sheddings_since_far_ = 0;
  influence_time_ = -1e9;
  influence_fresh_ = false;
  ground_active_ = false;
  last_shed_time_ = -1e9;
  started_ = false;
  last_segment_count_ = 0;
}

std::size_t VortexWake::rowCount(std::size_t surface) const {
  return surface < wakes_.size() ? wakes_[surface].rows.size() : 0;
}

int VortexWake::partnerOf(std::size_t surface) const {
  return surface < partner_.size() ? partner_[surface] : -1;
}

double VortexWake::taper(std::size_t ring) const {
  const double fraction = clampValue(params_.taper_fraction, 0.0, 1.0);
  if (fraction <= 0.0) {
    return 1.0;
  }
  const double max_rings = std::max(1.0, std::round(params_.length / std::max(params_.shed_interval, 1e-6)));
  const double start = (1.0 - fraction) * max_rings;
  const double k = static_cast<double>(ring);
  if (k <= start) {
    return 1.0;
  }
  return clampValue((max_rings - k) / (fraction * max_rings), 0.0, 1.0);
}

void VortexWake::computeNodes(const std::vector<WakeSurfaceFrame>& frames) {
  const std::size_t surface_count = frames.size();
  nodes_.resize(surface_count);
  for (std::size_t s = 0; s < surface_count; ++s) {
    Nodes& nodes = nodes_[s];
    const WakeSurfaceFrame& frame = frames[s];
    if (frame.geometry == nullptr || frame.geometry->strips.empty()) {
      nodes = Nodes{};
      continue;
    }
    const SurfaceGeometry& geometry = *frame.geometry;
    const std::size_t strip_count = geometry.strips.size();
    const bool has_boundaries = geometry.boundary_leading_edge.size() == strip_count + 1;
    const auto twist_of = [&](std::size_t strip) {
      if (frame.strip_twist == nullptr || frame.strip_twist->size() != strip_count) {
        return 0.0;
      }
      return (*frame.strip_twist)[std::min(strip, strip_count - 1)];
    };
    const auto chord_direction = [&](double twist) {
      const Vec3 local = geometry.chord_axis * std::cos(twist) + geometry.normal_axis * std::sin(twist);
      return frame.link.orientation.rotate(local);
    };
    nodes.quarter.assign(strip_count + 1, Vec3{});
    nodes.trailing.assign(strip_count + 1, Vec3{});
    for (std::size_t j = 0; j <= strip_count; ++j) {
      double twist = 0.0;
      if (j == 0) {
        twist = twist_of(0);
      } else if (j == strip_count) {
        twist = twist_of(strip_count - 1);
      } else {
        twist = 0.5 * (twist_of(j - 1) + twist_of(j));
      }
      Vec3 leading_edge{};
      double chord = 0.0;
      if (has_boundaries) {
        leading_edge = geometry.boundary_leading_edge[j];
        chord = geometry.boundary_chord[j];
      } else {
        const std::size_t low = j == 0 ? 0 : j - 1;
        const std::size_t high = std::min(j, strip_count - 1);
        leading_edge = (geometry.strips[low].leading_edge + geometry.strips[high].leading_edge) * 0.5;
        chord = 0.5 * (geometry.strips[low].chord + geometry.strips[high].chord);
      }
      const Vec3 edge_world = frame.link.transformPoint(leading_edge);
      const Vec3 chord_world = chord_direction(twist);
      nodes.quarter[j] = edge_world - chord_world * (0.25 * chord);
      nodes.trailing[j] = edge_world - chord_world * chord;
    }
    nodes.control_quarter.assign(strip_count, Vec3{});
    nodes.control_three_quarter.assign(strip_count, Vec3{});
    for (std::size_t i = 0; i < strip_count; ++i) {
      const StripGeometry& strip = geometry.strips[i];
      const Vec3 edge_world = frame.link.transformPoint(strip.leading_edge);
      const Vec3 chord_world = chord_direction(twist_of(i));
      nodes.control_quarter[i] = edge_world - chord_world * (0.25 * strip.chord);
      nodes.control_three_quarter[i] = edge_world - chord_world * (0.75 * strip.chord);
    }
  }
  // Partners whose roots (boundary 0) nearly meet share one root vortex: both put their root node at
  // the midpoint, so in symmetric flight the two root vortices cancel and the bound vortex runs on
  // across the plane of symmetry.
  for (std::size_t s = 0; s < surface_count; ++s) {
    const int p = partnerOf(s);
    if (p < 0 || static_cast<std::size_t>(p) <= s || static_cast<std::size_t>(p) >= surface_count) {
      continue;
    }
    Nodes& a = nodes_[s];
    Nodes& b = nodes_[static_cast<std::size_t>(p)];
    if (a.quarter.empty() || b.quarter.empty() || (a.quarter[0] - b.quarter[0]).norm() > params_.merge_root_distance) {
      continue;
    }
    const Vec3 quarter = (a.quarter[0] + b.quarter[0]) * 0.5;
    const Vec3 trailing = (a.trailing[0] + b.trailing[0]) * 0.5;
    a.quarter[0] = quarter;
    b.quarter[0] = quarter;
    a.trailing[0] = trailing;
    b.trailing[0] = trailing;
  }
}

void VortexWake::collectFixed(const std::vector<WakeSurfaceFrame>& frames, bool near, std::vector<Segment>& out) const {
  for (std::size_t s = 0; s < frames.size(); ++s) {
    const WakeSurfaceFrame& frame = frames[s];
    if (!frame.sheds || frame.geometry == nullptr || s >= nodes_.size() || nodes_[s].quarter.empty()) {
      continue;
    }
    const SurfaceWake& wake = wakes_[s];
    if (wake.rows.empty()) {
      continue;
    }
    const std::size_t strip_count = nodes_[s].control_quarter.size();
    const double core = wake.core;
    const int surface = static_cast<int>(s);
    const std::size_t ring_count = wake.strengths.size();
    // Mean circulation of the explicit wake: what the closure carries to infinity.
    std::vector<double> mean(strip_count, 0.0);
    // The closure stands for the wake beyond the explicit rows; while the wake is still growing (after
    // a start) its end is the real starting vortex and stays where it is.
    const std::size_t max_rows = static_cast<std::size_t>(
        std::max(2.0, std::round(params_.length / std::max(params_.shed_interval, 1e-6)) + 1.0));
    const bool closed = params_.closure && ring_count > 0 && wake.rows.size() >= max_rows;
    const double row_core = wake.row_core;
    if (closed) {
      for (const std::vector<double>& ring : wake.strengths) {
        for (std::size_t i = 0; i < strip_count; ++i) {
          mean[i] += ring[i];
        }
      }
      for (double& value : mean) {
        value /= static_cast<double>(ring_count);
      }
    }
    const auto ring_strength = [&](std::size_t ring, std::size_t strip) {
      if (ring >= ring_count) {
        return closed ? mean[strip] : 0.0;  // beyond the last ring: the closure
      }
      return wake.strengths[ring][strip] * taper(ring);
    };
    const std::size_t near_rings = static_cast<std::size_t>(std::max(params_.near_rows, 0));
    if (near) {
      // Front side of the first wake ring, on the newest row (the attached rings add their back sides).
      for (std::size_t i = 0; i < strip_count; ++i) {
        const double strength = ring_strength(0, i);
        if (ring_count > 0 && strength != 0.0) {
          out.push_back(Segment{wake.rows[0][i], wake.rows[0][i + 1], strength, core, SegmentType::kShed, surface, -1});
        }
        (void)row_core;
      }
    }
    const std::size_t begin = near ? 0 : near_rings;
    const std::size_t end = near ? std::min(near_rings, ring_count) : ring_count;
    for (std::size_t k = begin; k < end; ++k) {
      const std::vector<Vec3>& front = wake.rows[k];
      const std::vector<Vec3>& back = wake.rows[k + 1];
      for (std::size_t j = 0; j <= strip_count; ++j) {
        const double before = j > 0 ? ring_strength(k, j - 1) : 0.0;
        const double after = j < strip_count ? ring_strength(k, j) : 0.0;
        if (before != after) {
          out.push_back(Segment{front[j], back[j], before - after, row_core, SegmentType::kTrailing, surface, -1});
        }
      }
      for (std::size_t i = 0; i < strip_count; ++i) {
        const double strength = ring_strength(k + 1, i) - ring_strength(k, i);
        if (strength != 0.0) {
          out.push_back(Segment{back[i], back[i + 1], strength, row_core, SegmentType::kShed, surface, -1});
        }
      }
    }
    if (!near && closed) {
      // Semi-infinite trailing vortices behind the last row, along the relative wind.
      const std::vector<Vec3>& last = wake.rows[ring_count];
      const double length = 1000.0;
      for (std::size_t j = 0; j <= strip_count; ++j) {
        const double before = j > 0 ? mean[j - 1] : 0.0;
        const double after = j < strip_count ? mean[j] : 0.0;
        if (before != after) {
          out.push_back(Segment{last[j], last[j] + closure_direction_ * length, before - after, row_core,
                                SegmentType::kTrailing, surface, -1});
        }
      }
    }
  }
}

void VortexWake::attachedRing(std::size_t s, std::size_t i, std::vector<Segment>& out) const {
  const Nodes& nodes = nodes_[s];
  const SurfaceWake& wake = wakes_[s];
  const std::vector<Vec3>& first_row = wake.rows.empty() ? nodes.trailing : wake.rows.front();
  const double core = wake.core;
  const int surface = static_cast<int>(s);
  const int strip = static_cast<int>(i);
  out.push_back(Segment{nodes.quarter[i], nodes.quarter[i + 1], 1.0, core, SegmentType::kBound, surface, strip});
  // Legs quarter chord -> trailing edge -> newest wake row; the root-side leg runs against the ring.
  out.push_back(Segment{nodes.quarter[i], nodes.trailing[i], -1.0, core, SegmentType::kTrailing, surface, strip});
  out.push_back(Segment{nodes.trailing[i], first_row[i], -1.0, core, SegmentType::kTrailing, surface, strip});
  out.push_back(Segment{nodes.quarter[i + 1], nodes.trailing[i + 1], 1.0, core, SegmentType::kTrailing, surface, strip});
  out.push_back(Segment{nodes.trailing[i + 1], first_row[i + 1], 1.0, core, SegmentType::kTrailing, surface, strip});
  out.push_back(Segment{first_row[i], first_row[i + 1], -1.0, core, SegmentType::kShed, surface, strip});
}

Vec3 VortexWake::velocityAt(const Segment& segment, std::size_t t, std::size_t i, bool ground) const {
  if (segment.type == SegmentType::kBound && segment.surface == static_cast<int>(t) &&
      segment.strip == static_cast<int>(i)) {
    return Vec3{};  // the strip's own bound vortex: its 2-D effect is in the section polar
  }
  const Nodes& nodes = nodes_[t];
  const Vec3& point = segment.type == SegmentType::kShed ? nodes.control_three_quarter[i] : nodes.control_quarter[i];
  Vec3 velocity = segmentVelocity(segment.a, segment.b, segment.gamma, point, segment.core);
  if (ground) {
    const double floor = params_.ground_height;
    const Vec3 a{segment.a.x, segment.a.y, 2.0 * floor - segment.a.z};
    const Vec3 b{segment.b.x, segment.b.y, 2.0 * floor - segment.b.z};
    velocity += segmentVelocity(a, b, -segment.gamma, point, segment.core);
  }
  return velocity;
}

void VortexWake::prepare(const std::vector<WakeSurfaceFrame>& frames, const Vec3& body_position,
                         const Vec3& air_relative, double time) {
  const std::size_t surface_count = frames.size();
  if (wakes_.size() != surface_count) {
    wakes_.assign(surface_count, SurfaceWake{});
    far_valid_ = false;
  }
  offsets_.assign(surface_count, 0);
  strip_total_ = 0;
  for (std::size_t s = 0; s < surface_count; ++s) {
    offsets_[s] = strip_total_;
    if (frames[s].geometry != nullptr && !frames[s].geometry->strips.empty()) {
      const std::size_t strips = frames[s].geometry->strips.size();
      strip_total_ += strips;
      const SurfaceGeometry& geometry = *frames[s].geometry;
      wakes_[s].core = params_.core_fraction * geometry.span() / static_cast<double>(strips);
      const double mean_chord = geometry.span() > 0.0 ? geometry.area() / geometry.span() : 0.0;
      wakes_[s].row_core = std::max(wakes_[s].core, params_.wake_core_chord_fraction * mean_chord);
    }
  }
  computeNodes(frames);
  const bool ground = params_.ground_effect && body_position.z - params_.ground_height < params_.ground_effect_height;
  if (ground != ground_active_) {
    ground_active_ = ground;
    far_valid_ = false;
  }
  if (air_relative.norm() > 0.5) {
    closure_direction_ = normalized(air_relative, closure_direction_);
  }

  const auto evaluate = [&](const std::vector<Segment>& segments, std::vector<Vec3>& out) {
    out.assign(strip_total_, Vec3{});
    for (std::size_t t = 0; t < surface_count; ++t) {
      const std::size_t strips = nodes_[t].control_quarter.size();
      for (std::size_t i = 0; i < strips; ++i) {
        Vec3 sum{};
        for (const Segment& segment : segments) {
          sum += velocityAt(segment, t, i, ground);
        }
        out[offsets_[t] + i] = sum;
      }
    }
  };

  std::vector<Segment> near;
  collectFixed(frames, true, near);
  evaluate(near, fixed_);
  if (!far_valid_ || far_cache_.size() != strip_total_) {
    std::vector<Segment> far;
    collectFixed(frames, false, far);
    evaluate(far, far_cache_);
    far_valid_ = true;
    last_segment_count_ = near.size() + far.size();
  }
  for (std::size_t t = 0; t < strip_total_; ++t) {
    fixed_[t] += far_cache_[t];
  }
  if (params_.max_induced_speed > 0.0) {
    for (Vec3& velocity : fixed_) {
      const double speed = velocity.norm();
      if (speed > params_.max_induced_speed) {
        velocity = velocity * (params_.max_induced_speed / speed);
      }
    }
  }

  // Influence of the attached ring of every shedding strip on every strip.  It changes with the geometry
  // only (about a degree of flapping per millisecond), so it is rebuilt every influence_interval.
  influence_fresh_ = influence_.size() != strip_total_ * strip_total_ || ground != influence_ground_ ||
                     time - influence_time_ >= params_.influence_interval - 1e-12 || time < influence_time_;
  if (!influence_fresh_) {
    return;
  }
  influence_time_ = time;
  influence_ground_ = ground;
  influence_.assign(strip_total_ * strip_total_, Vec3{});
  std::vector<Segment> ring;
  for (std::size_t s = 0; s < surface_count; ++s) {
    if (!frames[s].sheds || nodes_[s].quarter.empty()) {
      continue;
    }
    const std::size_t strips = nodes_[s].control_quarter.size();
    for (std::size_t j = 0; j < strips; ++j) {
      ring.clear();
      attachedRing(s, j, ring);
      const std::size_t column = offsets_[s] + j;
      for (std::size_t t = 0; t < surface_count; ++t) {
        const std::size_t targets = nodes_[t].control_quarter.size();
        for (std::size_t i = 0; i < targets; ++i) {
          Vec3 sum{};
          for (const Segment& segment : ring) {
            sum += velocityAt(segment, t, i, ground);
          }
          influence_[(offsets_[t] + i) * strip_total_ + column] = sum;
        }
      }
    }
  }
}

void VortexWake::induced(const std::vector<double>& circulation, std::vector<std::vector<Vec3>>& out) const {
  out.resize(nodes_.size());
  for (std::size_t t = 0; t < nodes_.size(); ++t) {
    const std::size_t strips = nodes_[t].control_quarter.size();
    out[t].assign(strips, Vec3{});
    for (std::size_t i = 0; i < strips; ++i) {
      const std::size_t row = offsets_[t] + i;
      Vec3 sum = fixed_[row];
      const Vec3* influence_row = &influence_[row * strip_total_];
      for (std::size_t j = 0; j < strip_total_ && j < circulation.size(); ++j) {
        if (circulation[j] != 0.0) {
          sum += influence_row[j] * circulation[j];
        }
      }
      out[t][i] = sum;
    }
  }
}

void VortexWake::advance(double time, double dt, const std::vector<WakeSurfaceFrame>& frames, const Vec3& wind) {
  const std::size_t surface_count = frames.size();
  if (wakes_.size() != surface_count || nodes_.size() != surface_count) {
    return;  // prepare() has not run for this set of surfaces yet
  }
  // The wake is left behind in the air: it drifts with the wind.
  if (dt > 0.0 && wind.squaredNorm() > 0.0) {
    const Vec3 drift = wind * dt;
    for (SurfaceWake& wake : wakes_) {
      for (std::vector<Vec3>& row : wake.rows) {
        for (Vec3& node : row) {
          node += drift;
        }
      }
    }
  }
  if (started_ && time - last_shed_time_ < params_.shed_interval - 1e-12) {
    return;
  }
  started_ = true;
  last_shed_time_ = time;
  if (++sheddings_since_far_ >= std::max(params_.far_update_sheddings, 1)) {
    sheddings_since_far_ = 0;
    far_valid_ = false;
  }
  const std::size_t max_rows = static_cast<std::size_t>(
      std::max(2.0, std::round(params_.length / std::max(params_.shed_interval, 1e-6)) + 1.0));
  for (std::size_t s = 0; s < surface_count; ++s) {
    const WakeSurfaceFrame& frame = frames[s];
    SurfaceWake& wake = wakes_[s];
    if (!frame.sheds || nodes_[s].trailing.empty()) {
      continue;
    }
    const std::size_t strip_count = nodes_[s].control_quarter.size();
    if (!wake.rows.empty()) {
      std::vector<double> strengths(strip_count, 0.0);
      if (frame.circulation != nullptr && frame.circulation->size() == strip_count) {
        strengths = *frame.circulation;
      }
      wake.strengths.push_front(strengths);
    }
    wake.rows.push_front(nodes_[s].trailing);
    while (wake.rows.size() > max_rows) {
      wake.rows.pop_back();
    }
    while (wake.strengths.size() + 1 > wake.rows.size() && !wake.strengths.empty()) {
      wake.strengths.pop_back();
    }
  }
}

}  // namespace ornithopter
