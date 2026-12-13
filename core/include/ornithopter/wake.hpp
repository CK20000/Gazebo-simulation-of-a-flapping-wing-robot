// Vortex wake of the lifting surfaces: an unsteady lifting-line model with a shed vortex-ring wake.
//
// Every surface that sheds a wake carries a bound vortex on its quarter-chord line, one segment per
// strip, with the circulation its strip lift implies (Kutta-Joukowski).  Every `shed_interval` the
// current trailing edge is left behind in the air as a new row of nodes; the ring between two rows
// keeps the bound circulation the surface had when it was shed.  The wake therefore holds
//   * trailing vortices (spanwise change of the circulation): the 3-D induced downwash, induced
//     drag, wing-tip vortices and the wing's downwash at the tail;
//   * shed vortices (change of the circulation in time): the lift lag of an unsteady wing (Wagner,
//     Theodorsen), which therefore needs no extra model while the wake is on;
//   * the interaction of all surfaces with each other: wing on wing, wing on tail, tail on wing.
// The wake nodes stay where they were shed in the air (they drift with the wind): a prescribed,
// not a free, wake.  Beyond its last row the wake is closed by semi-infinite trailing vortices that
// carry the mean circulation of the explicit wake, so a short explicit wake still gives the steady
// downwash of an infinite one.
//
// Coupling to the strip model (surface.cpp).  The section polar of a strip already contains the
// 2-D effect of its own bound vortex, so a strip's own bound segment is left out.  Where the
// induced velocity is evaluated follows the two limits the model has to meet:
//   * bound and trailing segments at the quarter-chord point of the strip (Prandtl's lifting line,
//     Phillips' nonlinear form for curved lines): the steady 3-D result;
//   * shed (spanwise wake) segments at the 3/4-chord point: with a 2-D polar of slope 2 pi this is
//     exactly the lumped-vortex model, which reproduces Wagner's indicial lift.
// The current bound circulation enters through the "attached rings" (bound segment, the two legs
// to the newest wake row and the segment along it).  Their effect is linear in the circulation, so
// the wake returns it as an influence matrix and the caller solves for the circulation in the same
// step (AeroLogic, Newton iteration).  An explicit one-step lag would be unstable: a strip narrower
// than its chord feels its own horseshoe with a loop gain of about chord / width.
//
// With the wake on, the section polars must be 2-D (lift slope about 2 pi, no induced-drag term):
// the airframe loader takes care of that.  Ground effect: mirror images of every vortex below the
// ground plane.
#pragma once

#include <deque>
#include <vector>

#include "ornithopter/math.hpp"
#include "ornithopter/surface.hpp"

namespace ornithopter {

struct WakeParams {
  bool enabled{false};
  double shed_interval{0.005};    ///< [s] between two rows of wake rings
  double length{0.12};            ///< [s] age of the oldest explicit row; beyond it the mean wake is closed to infinity
  double taper_fraction{0.0};     ///< optional fading of the oldest rows (0 = none; the closure replaces it)
  double core_fraction{0.1};      ///< core radius of the bound and attached vortices / mean strip width
  double wake_core_chord_fraction{0.15};  ///< core radius of the shed wake / mean chord (rolled-up, diffused vortices)
  int near_rows{2};               ///< wake rings recomputed every step; older rings and the closure at every shedding
  bool closure{true};             ///< semi-infinite trailing vortices behind the last row
  int newton_iterations{3};       ///< for the bound circulation in each step
  double min_aspect_ratio{3.0};   ///< surfaces below this aspect ratio keep their finite-wing polar and shed no wake
  double solve_interval{0.002};   ///< [s] full implicit solve this often; the induced velocities are held in between
  double influence_interval{0.0}; ///< [s] reuse of the influence matrix between solves (0 = rebuild at every solve)
  int far_update_sheddings{2};    ///< the far wake is re-evaluated every n-th shedding
  bool ground_effect{false};      ///< mirror images below the ground plane
  double ground_height{0.0};      ///< z of the ground plane, world [m]
  double ground_effect_height{3.0};  ///< images only while the body is lower than this above the ground [m]
  double merge_root_distance{0.06};  ///< [m] partner surfaces whose roots are closer share one root vortex
  /// [m/s] cap on the velocity the shed wake (all rows and the closure) induces at a strip; 0 = no cap.  A wing
  /// that flaps fast at low speed passes through its own newest wake rows, where the regularised cores still give
  /// unphysical velocity spikes; the cap removes them without touching normal flight (induced velocities of a
  /// few tenths of a m/s).
  double max_induced_speed{0.0};
};

/// Where a surface is now: what the wake needs from the strip model.
struct WakeSurfaceFrame {
  const SurfaceGeometry* geometry{nullptr};
  Pose link{};                                 ///< link frame in the world
  const std::vector<double>* strip_twist{nullptr};   ///< per strip [rad] (nullptr: untwisted)
  const std::vector<double>* circulation{nullptr};   ///< per strip [m^2/s], root -> tip (used when shedding)
  bool sheds{true};                            ///< false: the surface feels the wake but has none
};

class VortexWake {
 public:
  explicit VortexWake(const WakeParams& params = WakeParams()) : params_(params) {}

  /// Pairs of surfaces whose roots meet at the plane of symmetry (left and right wing, tail halves).
  void setPartners(const std::vector<int>& partner) { partner_ = partner; }
  void reset();

  /// Geometry of this step.  `air_relative` is the velocity of the air relative to the body (world);
  /// the closure trails along it.  Computes the fixed part of the induced velocities and the influence
  /// of the attached rings.
  void prepare(const std::vector<WakeSurfaceFrame>& frames, const Vec3& body_position, const Vec3& air_relative,
               double time = 0.0);

  /// Total number of strips (all surfaces), and where each surface starts in that numbering.
  std::size_t stripCount() const { return strip_total_; }
  std::size_t stripOffset(std::size_t surface) const { return offsets_[surface]; }

  /// Induced velocity at every strip from everything that does not depend on the circulation of this
  /// step (wake rings, closure, their images), world axes, indexed like stripOffset() + strip.
  const std::vector<Vec3>& fixedInduced() const { return fixed_; }
  /// Induced velocity at strip t from the attached ring of strip j with unit circulation.
  const Vec3& influence(std::size_t t, std::size_t j) const { return influence_[t * strip_total_ + j]; }
  /// True when prepare() rebuilt the influence matrix in this step (the caller may then rebuild its Jacobian).
  bool influenceRebuilt() const { return influence_fresh_; }

  /// Recomputes only the node positions (cheap; for shedding in steps without a solve).
  void updateNodes(const std::vector<WakeSurfaceFrame>& frames) { computeNodes(frames); }

  /// Induced velocity at every strip for a given bound circulation (stacked like stripOffset()).
  void induced(const std::vector<double>& circulation, std::vector<std::vector<Vec3>>& out) const;

  /// After the strip loads of this step: drifts the wake with the wind and sheds a new row when due.
  void advance(double time, double dt, const std::vector<WakeSurfaceFrame>& frames, const Vec3& wind);

  const WakeParams& params() const { return params_; }
  std::size_t rowCount(std::size_t surface) const;
  /// Vortex segments evaluated for the last fixed part (near + far) - a measure of the cost.
  std::size_t segmentCount() const { return last_segment_count_; }

  /// Biot-Savart velocity of a straight vortex segment a -> b of circulation `gamma` at `point`, with a
  /// cut-off core of radius `core` (finite everywhere, exact far from the segment).
  static Vec3 segmentVelocity(const Vec3& a, const Vec3& b, double gamma, const Vec3& point, double core);

 private:
  enum class SegmentType { kBound, kTrailing, kShed };
  struct Segment {
    Vec3 a;
    Vec3 b;
    double gamma{0.0};
    double core{0.0};
    SegmentType type{SegmentType::kBound};
    int surface{-1};
    int strip{-1};
  };
  struct SurfaceWake {
    std::deque<std::vector<Vec3>> rows;           ///< rows[0] newest; nodes per row = strips + 1
    std::deque<std::vector<double>> strengths;    ///< strengths[k] = rings between rows[k] and rows[k+1]
    double core{0.0};       ///< attached rings
    double row_core{0.0};   ///< wake rows and closure
  };
  struct Nodes {
    std::vector<Vec3> quarter;   ///< quarter-chord nodes at the strip boundaries
    std::vector<Vec3> trailing;  ///< trailing-edge nodes
    std::vector<Vec3> control_quarter;   ///< per strip: quarter-chord point
    std::vector<Vec3> control_three_quarter;  ///< per strip: 3/4-chord point
  };

  void computeNodes(const std::vector<WakeSurfaceFrame>& frames);
  /// Segments that do not depend on the bound circulation of this step.
  void collectFixed(const std::vector<WakeSurfaceFrame>& frames, bool near, std::vector<Segment>& out) const;
  /// The attached ring of one strip with unit circulation.
  void attachedRing(std::size_t surface, std::size_t strip, std::vector<Segment>& out) const;
  Vec3 velocityAt(const Segment& segment, std::size_t target_surface, std::size_t target_strip, bool ground) const;
  double taper(std::size_t ring) const;
  int partnerOf(std::size_t surface) const;

  WakeParams params_;
  std::vector<int> partner_;
  std::vector<SurfaceWake> wakes_;
  std::vector<Nodes> nodes_;
  std::vector<std::size_t> offsets_;
  std::size_t strip_total_{0};
  std::vector<Vec3> fixed_;
  std::vector<Vec3> far_cache_;
  std::vector<Vec3> influence_;
  Vec3 closure_direction_{-1.0, 0.0, 0.0};
  bool far_valid_{false};
  int sheddings_since_far_{0};
  double influence_time_{-1e9};
  bool influence_fresh_{false};
  bool influence_ground_{false};
  bool ground_active_{false};
  double last_shed_time_{-1e9};
  bool started_{false};
  std::size_t last_segment_count_{0};
};

}  // namespace ornithopter
