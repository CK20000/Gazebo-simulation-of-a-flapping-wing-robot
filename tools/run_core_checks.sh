#!/usr/bin/env bash
# Builds the physics library (no ROS, no Gazebo), runs every unit test and the command-line
# studies, and collects the results in one folder.  For any Linux machine or cloud workspace:
#
#     bash tools/run_core_checks.sh                 # build in build-check/, results in results/check/
#     JOBS=4 bash tools/run_core_checks.sh          # parallel build (default: 1)
#     QUICK=1 bash tools/run_core_checks.sh         # tests only, no studies
#
# Copy results/check/ back (or just results/check/report.txt): it holds everything needed to
# judge the run - failed checks with their values, the studies' tables and the CSV files.
set -u

root="$(cd "$(dirname "$0")/.." && pwd)"
build="${BUILD_DIR:-$root/build-check}"
out="${OUT_DIR:-$root/results/check}"
jobs="${JOBS:-1}"
mkdir -p "$out" "$out/flight"
report="$out/report.txt"
cli="$build/core/ornithopter_cli"
tests="$build/core/ornithopter_tests"

section() { printf '\n===== %s =====\n' "$*" >> "$report"; }

{
  echo "bird2 core check   $(date '+%Y-%m-%d %H:%M:%S')"
  uname -srm
  c++ --version | head -n 1
  cmake --version | head -n 1
} > "$report" 2>&1

section "planform data from the meshes"
python3 "$root/tools/extract_planform.py" >> "$report" 2>&1 || echo "extract_planform.py FAILED" >> "$report"

section "configure"
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release -DBIRD2_ROS_VERSION=0 > "$out/configure.log" 2>&1
echo "exit code $?" >> "$report"

section "build of library, tests and command-line tool (errors and warnings; full log in build.log)"
cmake --build "$build" -j "$jobs" --target ornithopter_tests > "$out/build.log" 2>&1
build_status=$?
if [ "$build_status" -eq 0 ]; then
  cmake --build "$build" -j "$jobs" --target ornithopter_cli >> "$out/build.log" 2>&1
  build_status=$?
fi
grep -E "error|warning|undefined reference|\*\*\*" "$out/build.log" | head -n 80 >> "$report"
echo "exit code $build_status" >> "$report"
if [ "$build_status" -ne 0 ]; then
  echo "BUILD FAILED - see $out/build.log"
  cat "$report"
  exit 1
fi

section "unit tests (failures and summary; full log in tests.log)"
(cd "$build/core" && "$tests") > "$out/tests.log" 2>&1
echo "exit code $?" >> "$report"
grep -E "FAILED|\[ FAIL \]|SUMMARY" "$out/tests.log" >> "$report"

if [ "${QUICK:-0}" != "1" ]; then
  section "parameters and model"
  "$cli" params > "$out/params_dump.txt" 2>&1
  grep -E "^(total_mass|centre_of_mass|wing_area|wing_span|mean_aerodynamic_chord|tail_area|keel_)" "$out/params_dump.txt" >> "$report"

  section "stability at the cruise condition: static margin, sideslip derivatives in the glide and while flapping"
  "$cli" stability --at-trim >> "$report" 2>&1

  section "level flight over speed: attitude, frequency, elevator, power (the power curve)"
  "$cli" trim --from 9 --to 14 --step 0.5 --out "$out/level_flight_trim.csv" >> "$report" 2>&1

  section "lift table on a mount at the cruise condition"
  "$cli" table --out "$out/lift_table_fixed_speed.csv" >> "$report" 2>&1

  section "lift table at the self-propelled speed"
  "$cli" equilibrium --out "$out/lift_table_self_propelled.csv" >> "$report" 2>&1

  section "the same with the compliant membrane wing"
  "$cli" equilibrium --out "$out/lift_table_self_propelled_membrane.csv" membrane_enabled=true >> "$report" 2>&1

  section "the same with membrane wing and unsteady lift"
  "$cli" equilibrium --out "$out/lift_table_self_propelled_membrane_unsteady.csv" membrane_enabled=true \
      unsteady_lift_enabled=true >> "$report" 2>&1

  section "frequency sweep with motor and crank"
  "$cli" drive --out "$out/frequency_sweep.csv" --trace-frequency 8 --trace-out "$out/torque_trace.csv" >> "$report" 2>&1

  section "free flight, 40 s: height hold, then a roll command"
  "$cli" fly --duration 40 --out-dir "$out/flight" --roll-stick 1 --roll-from 25 --roll-to 33 >> "$report" 2>&1

  section "free flight with the membrane wing, 30 s"
  mkdir -p "$out/flight_membrane"
  "$cli" fly --duration 30 --out-dir "$out/flight_membrane" membrane_enabled=true >> "$report" 2>&1

  section "glide: motor off after 15 s, as built and with a 60 cm^2 fin"
  mkdir -p "$out/glide_as_built" "$out/glide_fin"
  "$cli" fly --duration 35 --out-dir "$out/glide_as_built" --motor-off-time 15 "start_position=0 0 60" >> "$report" 2>&1
  "$cli" fly --duration 35 --out-dir "$out/glide_fin" --motor-off-time 15 "start_position=0 0 60" fin_area=0.006 >> "$report" 2>&1

  section "turns: tail, steerable head, both"
  "$cli" maneuver --out "$out/maneuver.csv" >> "$report" 2>&1
fi

section "control panel on the built-in simulator (needs Qt 5 and QCustomPlot; full log in panel_build.log)"
if grep -q "bird2_panel_standalone" "$build/Makefile" 2>/dev/null; then
  cmake --build "$build" -j "$jobs" --target bird2_panel_standalone > "$out/panel_build.log" 2>&1
  echo "exit code $?" >> "$report"
  grep -E "error|undefined reference|\*\*\*" "$out/panel_build.log" | head -n 60 >> "$report"
else
  echo "not configured: Qt 5 (Widgets, PrintSupport) or QCustomPlot was not found" >> "$report"
fi

cat "$report"
echo
echo "results in: $out"
