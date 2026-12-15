// SPDX-License-Identifier: Apache-2.0
// External prescribed-motion probe for the bird3 A3 core (see NOTICE).
// Compile with the core include and src directories on the include path.
// It observes the normal dt>0 load pass and never edits any simulator file.
#include "ornithopter/flight_sim.hpp"
#include "ornithopter/aero_logic.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ornithopter {
namespace probe {
SurfaceLoads left;
SurfaceLoads uninduced;
SurfaceState freeState;
std::vector<Vec3> inducedSpeeds;
int count = 0;
}

// Use the unmodified core evaluator, requesting strip detail on the accepted
// pass only. The circulation iterations (dt=0) and the wake stay in AeroLogic.
SurfaceLoads observeLoads(const SurfaceModel& m, const SurfaceMotion& q,
                          const Vec3& wind, double rho, bool details, double dt,
                          SurfaceState* state, const std::vector<Vec3>* induced) {
    const bool record = dt > 0 && m.geometry.name == "left_wing";
    auto loads = computeSurfaceLoads(m, q, wind, rho, details || record, dt, state, induced);
    if (record) {
        if (!induced || induced->size() != m.geometry.strips.size()) {
            throw std::runtime_error("No wake supplied to the observed pass");
        }
        ++probe::count;
        probe::left = loads;
        probe::inducedSpeeds = *induced;
        // Same finite-span motion, but no induced velocity; retains 2-D polar.
        probe::uninduced = computeSurfaceLoads(m, q, wind, rho, true, dt,
                                               &probe::freeState, nullptr);
    }
    return loads;
}
} // namespace ornithopter

// Translation-unit-only observer. Include the upstream implementation once,
// without making a patched copy or changing any file in the simulator tree.
#define computeSurfaceLoads observeLoads
#include "aero_logic.cpp"
#undef computeSurfaceLoads

using namespace ornithopter;

static Vec3 net(const StripLoad& strip) {
    return strip.lift + strip.drag + strip.added_mass;
}

static void pairOfForces(const StripLoad& strip, double divisor) {
    const Vec3 value = net(strip) / divisor;
    std::cout << ',' << value.z << ',' << value.x;
}

int main(int argc, char** argv) try {
    if (argc != 3) {
        throw std::runtime_error("Usage: probe airframe.json zero_based_strip");
    }
    Airframe aircraft = loadAirframe(argv[1]);
    aircraft.logs = LogSettings{};
    const std::size_t index = std::stoul(argv[2]);
    const auto& left = aircraft.surfaces.at(0);
    const SurfaceModel& model = left.model;
    const auto& strip = model.geometry.strips.at(index);
    if (model.geometry.name != "left_wing" || !model.dynamic_stall.enabled ||
        !aircraft.aero.wake.enabled || !left.sheds_wake || !model.pitch_rate_effects ||
        model.membrane.enabled || model.unsteady.enabled) {
        throw std::runtime_error("Incompatible polar or active models");
    }
    double U, alpha, elevator;
    if (!(std::cin >> U >> alpha >> elevator)) {
        throw std::runtime_error("Expected U, incidence, elevator in SI");
    }
    const double rho = aircraft.aero.air_density;
    const double divisor = 0.5 * rho * U * U * strip.width * strip.chord;
    const Quat flight = Quat::fromRpy(0.0, -alpha, 0.0);
    const Vec3 up = flight.rotate(Vec3{0, 0, 1});
    const TreeDynamics dynamics(makeTreeModel(aircraft));
    TreeState state = dynamics.restState();
    state.linear_velocity = Vec3{U, 0, 0};
    state.orientation = flight * aircraft.flight_frame.conjugate();
    for (const auto& control : aircraft.controls) {
        const int dof = aircraft.links.at(control.link).dof;
        state.q.at(dof) = control.up_sign * clampValue(control.trim + control.pitch_gain * elevator,
                                                       -control.limit, control.limit);
    }
    AeroLogic aero(aircraft);
    SurfaceState planeMemory, staticMemory;
    SurfaceModel staticModel = model;
    staticModel.dynamic_stall.enabled = false;
    // One-at-a-time sensitivity of the isolated section, in chord transit times.
    // Each copy retains its own previous pressure and attached-fraction state.
    if (std::abs(model.dynamic_stall.separation_delay-3.0)>1e-12 ||
        std::abs(model.dynamic_stall.rate_delay-1.5)>1e-12) {
        throw std::runtime_error("Unexpected dynamic stall baseline");
    }
    const std::vector<double> scale{0.8, 0.9, 1.1, 1.2};
    std::vector<SurfaceModel> variants;
    std::vector<std::string> tags;
    for (int which: {1,2}) {
        for (double change: scale) {
            auto copy = model;
            if (which == 1) {
                copy.dynamic_stall.separation_delay *= change;
            } else {
                copy.dynamic_stall.rate_delay *= change;
            }
            tags.push_back("T" + std::to_string(which) + "_" +
                           std::to_string(static_cast<int>(std::lround(100*change))));
            variants.push_back(copy);
        }
    }
    std::vector<SurfaceState> variantMemory(variants.size());
    double t, dt, beta, rate, acceleration, dh, ddh;
    std::cout << std::setprecision(14)
              << "time_s,eta,chord_m,twist_rad,alpha_wake_rad,V_wake_mps,induced_mps,sep_wake,"
                 "sep_plane,CL_wake,CT_wake,CL_uninduced,CT_uninduced,CL_plane,CT_plane,"
                 "CL_static,CT_static,wake_solved,wake_residual,wake_scale,limited,applied_gamma_error,alpha_plane_rad";
    for (const auto& tag : tags) {
        std::cout << ",CL_" << tag << ",CT_" << tag;
    }
    std::cout << '\n';
    while (std::cin >> t >> dt >> beta >> rate >> acceleration >> dh >> ddh) {
        state.position = Vec3{U*t, 0, 10};
        for (const auto& driver : aircraft.drive.joints) {
            const auto& link = aircraft.links.at(driver.link);
            if (link.parent != 0) {
                throw std::runtime_error("Expected a body-mounted hinge");
            }
            state.q.at(link.dof) = driver.up_sign * beta;
            state.qd.at(link.dof) = driver.up_sign * rate;
        }
        AeroInput input;
        input.time = t;
        input.dt = dt;
        input.links = dynamics.linkStates(state);
        input.prescribed_linear.resize(input.links.size());
        input.prescribed_angular.resize(input.links.size());
        for (const auto& driver : aircraft.drive.joints) {
            const auto axis = input.links.at(driver.link).orientation.rotate(
                aircraft.links.at(driver.link).axis);
            input.prescribed_angular.at(driver.link) = axis * (driver.up_sign * acceleration);
        }
        probe::count = 0;
        const auto output = aero.update(input);
        Vec3 sum{};
        for (const auto& s : probe::left.strips) {
            sum += net(s);
        }
        if (probe::count != 1 || (output.surfaces.at(0).force - sum).norm() > 1e-9) {
            throw std::runtime_error("Strip sum does not match the native wing result");
        }
        // Isolate the same planar heave/twist used by the CFD; retain the
        // original dynamic-stall and pitch-rate filtering and added mass.
        SurfaceMotion plane{};
        plane.orientation = flight * Quat::fromRpy(0.5*kPi, 0.0, 0.0);
        plane.linear_velocity = state.linear_velocity + up * dh;
        plane.linear_acceleration = up * ddh;
        plane.flap_rate = rate;
        const auto flat = computeSurfaceLoads(model, plane, Vec3{}, rho, true, dt,
                                               &planeMemory, nullptr);
        const auto stat = computeSurfaceLoads(staticModel, plane, Vec3{}, rho, true, dt,
                                               &staticMemory, nullptr);
        const StripLoad& actual = probe::left.strips.at(index);
        std::cout << t << ',' << strip.span_fraction << ',' << strip.chord << ',' << actual.twist
                  << ',' << actual.alpha << ',' << actual.speed << ',' << probe::inducedSpeeds.at(index).norm()
                  << ',' << actual.separation << ',' << flat.strips.at(index).separation;
        pairOfForces(actual, divisor);
        pairOfForces(probe::uninduced.strips.at(index), divisor);
        pairOfForces(flat.strips.at(index), divisor);
        pairOfForces(stat.strips.at(index), divisor);
        std::cout << ',' << output.wake_solved << ',' << output.wake_residual << ',' << output.wake_scale
                  << ',' << output.limited_strips << ',' << output.applied_gamma_error << ',' << flat.strips.at(index).alpha;
        for (std::size_t i=0; i<variants.size(); ++i) {
            const auto sensitivity = computeSurfaceLoads(variants[i], plane, Vec3{}, rho, true,
                                                         dt, &variantMemory[i], nullptr);
            pairOfForces(sensitivity.strips.at(index), divisor);
        }
        std::cout << '\n';
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 2;
}
