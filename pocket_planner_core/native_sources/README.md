# Pocket planner native core

This C++17 library provides BRS and pure hybrid A* search (HA*) for a small Ackermann vehicle. It has no MATLAB, ROS, Windows API, solver, or runtime dependency. The JSON header is bundled.

## Build and run

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPOCKET_PLANNER_BUILD_TESTS=ON
    cmake --build build --parallel
    ctest --test-dir build --output-on-failure
    build/pocket_planner_cli --method BRS --input query.json --output path.json
    build/pocket_planner_cli --method HA --input query.json --output path.json

CMake 3.16 and a C++17 compiler (including GCC 9.4) are required. The executable suffix is platform dependent. Without --input the CLI reads JSON from standard input. Without --output it writes JSON to standard output. Exit codes are 0 for success, 2 for a planning failure, and 1 for CLI/input-file errors. POCKET_DEFAULT_METHOD can set a binary's default method at build time.

The library target is pocket_planner_core; its build-tree and installed CMake alias is pocket_planner::core. The installed package is found with find_package(pocket_planner CONFIG REQUIRED). Public headers are pocket_planner/planner.hpp and nlohmann/json.hpp.

    auto response = pocket_planner::plan(request, "BRS");

## Planning behavior

BRS retains the original three construction branches and recursive prefix continuation. Branch I tests direct continuous-curvature reverse connections, then uses reverse-only continuous-curvature search. The heading classes assign this search 0.25 s for at most 45 degrees, 0.10 s for 45–135 degrees, and no search for larger angles; direct connections are checked in every class. Branch II constructs the goal-side maneuver family and Branch III the start-side family. They are tried in that order at each sampling level. Complete feasible candidates within a family are compared within a candidate-count and elapsed-time allowance. If these constructions fail, bounded zero-curvature-interface prefixes create new start states and invoke the same local scheduler.

HA* retains the formal shared front end: forward/reverse constant-curvature expansion, grid and Reeds–Shepp distance heuristics, discretized duplicate detection, and periodic analytic Reeds–Shepp connection. It returns the first fully validated complete path. There is no smoothing or optimization.

All successful paths finish with a straight reverse segment of at least terminal_reverse_distance. This interface is for geometric path execution: it performs no speed or time parameterization. Its bounded BRS candidate selection uses weighted geometric length, gear-change penalty, and steering-change penalty. This hardware interface does not use or alter the paper's predicted execution-time scoring or its archived results.

## Geometry and units

All public lengths are metres, angles radians, and curvature inverse metres. The pose reference is the rear-axle center. Heading is the vehicle body direction, including in reverse. The internal minimum turning radius is normalized to 15 by scale = 15 / (wheelbase / tan(max_steering_angle)); every body dimension, coordinate, safety margin and distance parameter is scaled together. Returned coordinates, lengths and curvature are converted back to physical units.

Workspace is a simple convex polygon. Obstacles are simple polygons, may be concave, and have no holes. Both CW and CCW winding are accepted and normalized internally; an optional closing repeated vertex is removed. Self-intersections, zero-length edges, invalid poses, and nonfinite numbers are rejected.

Collision checks use the entire rectangular vehicle enlarged on all four sides by safety_margin. Polygon containment and edge intersections are checked. The path is sampled at no more than collision_step along each geometric piece. At these checks a further conservative displacement bound h (1 + rho K) / 2 covers the swept body between adjacent samples, where rho bounds body-point distance from the rear axle, K bounds curvature, and h is the actual check spacing. This numerical coverage allowance is separate from the requested geometric safety margin. Convex workspace containment and continuous occupied obstacle polygons are checked directly.

## Output and events

The response echoes environment.workspace, obstacles, start, goal and the resolved vehicle. The success flag, status and planning_time are always present; planning_time is a numeric wall-clock duration for the API query. Parsing the JSON text outside this API, file writing and ROS publishing are excluded. Geometry validation, map construction, search and output construction share one deadline.

samples uses exactly N = ceil(length / sample_spacing) intervals, with s_i = i * length / N. Both endpoints are included; sample_spacing_actual is length / N. Arc length s increases in either gear. Curvature is tan(steering_angle) / wheelbase, so d(yaw)/ds = direction * kappa.

events retains every gear change and curvature jump at its exact path distance and pose. Events do not alter the uniform sample grid. At an interior junction a coincident sample uses the following piece's direction/curvature; the final sample uses the preceding piece. A controller must process events explicitly rather than infer them from adjacent uniform samples.

Event types are gear_change, curvature_jump, gear_and_curvature_jump, initial_steering and terminal_steering. The combined event represents one stop with both actions. initial_steering and terminal_steering describe steering adjustment from/to zero while stationary; the prescribed terminal reverse straight makes the latter absent in normal output. Gear fields for endpoint steering events use the adjacent travel gear. No velocity, dwell time or acceleration command is supplied.

pieces gives exact linear-curvature primitives as length, kappa_start, kappa_end and direction. Position and heading closure are validated before the exact requested endpoint is emitted. Maximum sample count and grid size are bounded.

Failures have empty samples/events/pieces and zero length/sample_spacing_actual. A malformed request may fail before its environment is available to echo. Status is success, no_path, timeout, invalid_start, invalid_goal, invalid_request or error. The caller must not execute a response with success=false.

## Parameters and provenance

See docs/parameters.json for physical defaults and configurable fields. Source provenance records the source files used to extract the algorithms; original source repositories and archived experiments were not modified.

The project author's original planner code is supplied for the requested collaboration; this package grants no new license to that code. Third-party terms are retained in licenses/: the nlohmann JSON header is MIT, and the Reeds–Shepp implementation adapted from OMPL carries the Rice BSD notice. Preserve these files when redistributing source or compiled material.
