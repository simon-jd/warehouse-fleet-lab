# Planning the same 50-robot task streams faster

The comparison runs the full C++ discrete simulator. On every timed arm, 30 runs used 88,132 planner invocations and completed the same 6,425 tasks across 9,000 ticks. The rate in ticks/s measures simulator work per real second. It does not measure physical robot speed.

## Evidence and design

The paired harness at `1ec86aa69d3126f5610f85d238b1984f8c700867` uses the simulator from `223e9a1a53950739b90d9d8f85a812c5fa5e71eb`. User-mode cycle samples on seed 1 placed 43.9–45.6% directly in `plan` and 18.2–22.9% in `neighbors`. On the cross map, planning, neighbor construction, distance checks, reservation steps, malloc and free together accounted for 85.2% of sampled cycles. The static map was being examined and copied at every expanded state.

1. **Static edges.** Revision `1dff7c65f9e0316671e1a8a4d1b8f5e2bc9411af` builds ordered move lists once and shares them between BFS, routing and time-expanded search. Wait remains last. Reservations and temporary closures are checked on every attempted move. The added map storage is 24 bytes per cell on this build. In the [first comparison](docs/evidence/planning/adjacency.json), the median paired wall-time reduction was 35.23% with 23 wins in 30. Per-call P95 rose from 962 to 980 µs in that run.
2. **A* ordering.** After move lookup became cheaper, `plan` accounted for 66–71% of cycles. Instruction samples clustered in the heap's tuple comparisons and moves. Revision `087292f9600da4f2ec994099399e075984873268` uses three rotating priority buckets. On this undirected grid each unit step changes distance by at most one, so successor scores range from the current score through current + 2. A bitmap finds the smallest time then cell inside each score. It preserves the heap's tie order. A weighted graph would require revisiting this bound. The [second comparison](docs/evidence/planning/frontier.json) measured a further 50.13% median reduction against the static-edge version, with 28 wins in 30.
3. **Reservation ownership.** The next profile showed reservation rebuilds and path position lookups consuming 26.94% of cycles on the open map. Revision `61b2ce8898763a886ddac689b8ff51ea03216243` checks the sole possible reverse-edge owner and validates a new path before replacing only that robot's time slots. Building ownership now takes O(robots × horizon), with O(horizon) per accepted replacement. Rejected updates leave all reservations intact.

## Final paired run

The [final run records](docs/evidence/planning/owners.json) cover 30 matched triples. Order reversed on even seeds. Columns use nearest ranks. The command sample contains 30 observations per arm, so P99 and P99.9 both select the maximum. Planning percentiles pool all 88,132 calls per arm.

| Revision | CLI P50 / P95 / P99 / P99.9 (ms) | Planner P50 / P95 / P99 / P99.9 (µs) | CPU s | Ticks/s |
| --- | --- | --- | ---: | ---: |
| 1ec86aa | 3,070 / 10,915 / 14,918 / 14,918 | 873 / 4,456 / 4,763 / 5,118 | 111.88 | 80.38 |
| 087292f | 971 / 2,610 / 3,704 / 3,704 | 219 / 1,104 / 1,246 / 1,369 | 34.21 | 262.57 |
| 61b2ce8 | 544 / 2,366 / 3,592 / 3,592 | 217 / 1,063 / 1,215 / 1,334 | 26.88 | 333.49 |

The final implementation reduced planner P99 by 74.5% and total CPU time by 76.0%. Simulator throughput rose 4.15×. It won 30/30 matched command comparisons against the reference (median reduction 75.47%, sample SD 11.96 percentage points). Against the bucketed search alone, it won 24/30 (median reduction 16.92%, SD 58.22 points, two-sided exact sign p = 0.00143). The last change primarily improved work outside search. The [final cycle samples](docs/evidence/planning/cycles.json) still place 56.6–67.6% of cycles in the planner itself.

Thermal throttling was reported on this shared machine. One-minute host load ranged from 33.72 to 44.09. Wall-time medians in the first and second halves were 3,095 and 3,070 ms for the reference and 551 and 544 ms for the final arm. All slow runs remain in the records. The sign tests describe matched inputs and do not establish a hardware-independent speedup.

## Equivalence and stress

Every arm used the open, narrow and cross maps, seeds 1–10, 50 robots, congestion-aware assignment, 300 ticks, a 64-step horizon, 5,000 expansions per search and one arrival per tick. The checked-in protocol has no wall-clock cutoff. Its horizon and expansion budget are unchanged. A separate deadline test remains enabled. Each binary warmed with an open-map run and cooled down with a cross-map run. Both were excluded. Timing spans process startup, map setup, planning, scheduling and trace output. The independent Python oracle runs outside that interval.

The full matrix covers 360 cases per revision across 10, 30 and 50 agents and four policies. All four revisions matched the same [360 trace and event SHA-256 pairs](docs/evidence/planning/matrix-digests.json). The first three matrices ran on Ubuntu. A thermal warning interrupted the last untimed Ubuntu matrix after 117 output directories had completion markers. The entire last matrix ran separately on macOS 27.0.1, arm64, Apple Clang 21.0.0, Release, one worker. All 360 oracle checks passed and all 720 decompressed files matched the Ubuntu reference. The timing tables exclusively use the earlier complete Ubuntu runs. The runner now records architecture and omits unavailable RAM measurements on systems without procfs. A separate pause and closure replay applied both faults, recovered in 10 and 2 simulated ticks, and produced zero conflicts. Both Release and ASan/UBSan builds passed all four CTest targets. Regression tests compare static edges with the original construction, priority ordering with an ordered set, and 2,000 mixed valid and rejected path replacements with a pairwise oracle.

## Reproduce

Use a full clone, Linux, CMake, GCC with C++20, Python 3 and Linux perf. The recorded machine was an Intel Core i9-13900K, Ubuntu 26.04.1, kernel 7.0.0-48-generic, glibc 2.43, GCC 15.2.0, Release `-O3 -DNDEBUG -std=c++20 -Wall -Wextra -Wpedantic -Werror`. All simulations ran on logical CPU 26, an efficiency core. Use fresh output directories.

```bash
taskset -c 26 python3 benchmarks/paired.py ../comparison 1ec86aa 087292f 61b2ce8 --matrix
python3 benchmarks/summarize_pairs.py ../comparison
taskset -c 26 python3 benchmarks/paired.py ../profiles 1ec86aa 1dff7c6 087292f 61b2ce8 --profile
cmake -S . -B build-check -DCMAKE_BUILD_TYPE=Debug -DFLEET_SANITIZE=ON
cmake --build build-check -j2
ctest --test-dir build-check --output-on-failure
```

For the cross-platform verification, build the `61b2ce8` simulator in Release mode. From a current checkout run `python3 benchmarks/run.py --config configs/experience-bank.json --out replay --binary build/fleet --workers 1 --timeout 180`. Compare each run ID’s trace and event hashes with the digest file linked above.

The early paired runs use `1ec86aa 1dff7c6` and `1ec86aa 1dff7c6 087292f` respectively. The profiler runs separately at 999 Hz with user-space cycles and self-sample reports. The matrix command also runs fault comparisons.

## ROS adapter validation

[GitHub Actions run 50544561579](https://github.com/simon-jd/warehouse-fleet-lab/actions/runs/50544561579) passed both C++ jobs. The ROS image build received HTTP 403 for the pinned Jazzy snapshot’s `dists/noble/InRelease` during APT update, before compiling the adapter. Rebuilding the image from that endpoint remains unverified. The repository, versions, signing key and workflow are unchanged.

An offline check used a clean archive of `305a972ea1e1d1d44722ac826a0ed2dca9cee70c` with a cached local image. Before building, `dpkg-query` confirmed exact equality with all five ROS versions pinned in the Dockerfile. The [verification record](docs/evidence/planning/ros-check.json) lists the expected and installed versions, local image ID, compiler, package builds and four passing DDS tests. Both `nav2_lifecycle_manager` and `warehouse_fleet_ros` built with GCC 13.3.0 in Release mode. Service, lifecycle recovery, lifecycle baseline and readiness tests all passed.

To repeat with that cached image on the recorded host, start in the repository root.

```bash
set -e
work=$(mktemp -d)
git archive 305a972 | tar -xC "$work"
docker run --rm --network none --ulimit core=0 --cpuset-cpus=26 \
  --user "$(id -u):$(id -g)" --mount "type=bind,source=$work,target=/work" \
  -e HOME=/tmp/test-home -e CMAKE_BUILD_PARALLEL_LEVEL=1 \
  sha256:3d4723f64874639d70bd7a4b05d6777344311c142ce3222e211a1f6292594790 bash -lc '
    set -e
    mkdir -p "$HOME"
    source /opt/ros/jazzy/setup.bash
    cd /work/ros2_ws
    for package in $(grep -oE "ros-jazzy-[A-Za-z0-9-]+=[.a-zA-Z0-9-]+" /work/ros2/Dockerfile); do
      actual=$(dpkg-query -W -f "\${Version}" "${package%=*}")
      echo "${package%=*} $actual"
      test "$actual" = "${package#*=}"
    done
    colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    mkdir -p /work/runs
    python3 /work/tests/sil/test_ros_service.py
    python3 /work/tests/sil/test_lifecycle_recovery.py --out /work/runs/ci-lifecycle-tests
    python3 /work/tests/sil/test_lifecycle_baseline.py --out /work/runs/ci-lifecycle-baseline
    python3 /work/tests/sil/test_readiness.py --out /work/runs/ci-readiness-tests
  '
```
