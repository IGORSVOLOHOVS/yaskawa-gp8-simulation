# Software Requirements Specification: Yaskawa GP8 Kinematics & Simulation Engine (`waam-manipulator`)

Reverse-engineered on 2026-11-18 from commit `4961b01`. Every requirement below describes behaviour present in the code at that commit, and each one names its source. Behaviour that is claimed in docs or comments but has no implementation is listed apart, in section 3.10. Gaps the code does not answer are in section 9.

<!-- jira-sync:start -->
Jira: KAN-119

## Tasks

This list is one ticket in Jira project KAN, [KAN-119](https://igorsvolohovs.atlassian.net/browse/KAN-119). Each line is a checkbox there: tick it in Jira and the sync ticks it here; add a checkbox there and it is appended here. Done items are the features described in section 3; open items are what the project declares but the code does not do yet.

- [x] Kinematics (`cpp_solver/include/yaskawa_kinematics.hpp`, `cpp_solver/src/yaskawa_kinematics.cpp`) (section 3.1) <!-- spec-kinematics-cppsolver-include-yaskawakinematics-hpp -->
- [x] Trajectories (`yaskawa_trajectory.*`, `coroutine_generator.hpp`) (section 3.2) <!-- spec-trajectories-yaskawatrajectory-coroutinegenerator- -->
- [x] Concurrency utilities (header-only) (section 3.3) <!-- spec-concurrency-utilities-header-only -->
- [x] Logging and compile-time metadata (section 3.4) <!-- spec-logging-and-compile-time-metadata -->
- [x] Benchmark executable (`benchmark_cpp`) (section 3.5) <!-- spec-benchmark-executable-benchmarkcpp -->
- [x] Web dashboard (`cpp_solver/web/`) (section 3.6) <!-- spec-web-dashboard-cppsolver-web -->
- [x] Manual test harness (`tests/manual/`) (section 3.7) <!-- spec-manual-test-harness-tests-manual -->
- [x] ROS 2 description and MoveIt configuration (`src/`) (section 3.8) <!-- spec-ros-2-description-and-moveit-configuration-src -->
- [x] Command line and repository standard (section 3.9) <!-- spec-command-line-and-repository-standard -->
- [ ] C++26 solver (declared, not implemented) <!-- spec-c-26-solver -->
- [ ] "C++26 Compile-Time Static Reflection" (declared, not implemented) <!-- spec-c-26-compile-time-static-reflection -->
- [ ] NVIDIA stdexec senders/receivers (declared, not implemented) <!-- spec-nvidia-stdexec-senders-receivers -->
- [ ] 1000 Hz control loop with a 60 Hz reader (declared, not implemented) <!-- spec-1000-hz-control-loop-with-a-60-hz-reader -->
- [ ] MotoROS2 communication (declared, not implemented) <!-- spec-motoros2-communication -->
- [ ] End-effector targets and real-time trajectory visualisation in the dashboard (declared, not implemented) <!-- spec-end-effector-targets-and-real-time-trajectory-visu -->
- [ ] `publish`: "Prepare release assets" / "Publish current release version" (declared, not implemented) <!-- spec-publish-prepare-release-assets-publish-current-rel -->
- [ ] `debug`: "AddressSanitizer/GDB" (declared, not implemented) <!-- spec-debug-addresssanitizer-gdb -->
- [ ] `.dae` meshes and end-effector tools (declared, not implemented) <!-- spec-dae-meshes-and-end-effector-tools -->
- [ ] "Unit tests, lint, format" CI step; "commit what the formatter leaves behind" (declared, not implemented) <!-- spec-unit-tests-lint-format-ci-step-commit-what-the-for -->
- [ ] Throughput figures (620.3M ops/s, 55.6M ops/s); "microsecond-level" kinematics (declared, not implemented) <!-- spec-throughput-figures-620-3m-ops-s-55-6m-ops-s-micros -->
- [ ] "Zero-allocation LM IK solver" (declared, not implemented) <!-- spec-zero-allocation-lm-ik-solver -->

<!-- jira-sync:end -->

## 1. Purpose and scope

**Purpose.** The project provides software models of the six-axis Yaskawa Motoman GP8 arm:
- a C++ kinematics and trajectory library with a benchmark and a test executable;
- a browser view of the arm's meshes;
- a ROS 2 / MoveIt 2 description that runs in a container against simulated (mock) hardware.

**In scope:**
- the C++ library `yaskawa_kinematics` and the header-only utilities in `cpp_solver/include/`;
- the executables `benchmark_cpp` and `test_cpp`;
- the dashboard server `cpp_solver/web/server.py` and its page `static/index.html`;
- the ROS 2 packages `yaskawa_workcell_description` and `yaskawa_moveit_config`;
- the container scripts and the `./robot` CLI;
- the manual test harness in `tests/manual/`.

**Out of scope, as evidenced by the code:**
- communication with a real robot controller (only `mock_components/GenericSystem` is configured, `src/yaskawa_workcell_description/urdf/gp8_macro.xacro:181`);
- dynamics and collision checking in the C++ library;
- tool or TCP definitions;
- a closed-loop control loop;
- persistence of manual test results.

## 2. Context

| Actor / system | Role | Evidence |
| --- | --- | --- |
| Developer at a Linux shell | Runs `./robot` verbs | `robot:1-160`, `docs/install.md:4` |
| Browser user | Moves joint sliders, starts the benchmark | `cpp_solver/web/static/index.html:229-295` |
| RViz / MoveIt user | Plans motions in the MoveIt panel | `start_yaskawa_scene.sh:54`, `src/yaskawa_moveit_config/rviz/moveit.rviz` |
| GitHub Actions | Builds, tests and benchmarks; creates release `v1.0.0` | `.github/workflows/*.yaml` |
| cdnjs / jsdelivr | Serve Three.js r128, OrbitControls, STLLoader | `index.html:90-92` |
| Podman + X11 + `/dev/dri` | Run the ROS 2 Humble container with a GUI | `start_yaskawa_scene.sh:21-54`, `run_container.sh:20-33` |

**Runtime environment.**
- C++ executables: Linux with CMake ≥ 3.14, a C++23 compiler, Eigen3 ≥ 3.3 and pthreads (`cpp_solver/CMakeLists.txt:1-14`).
- Dashboard server: Python 3, standard library only (`server.py:1-6`).
- ROS part: image `docker.io/osrf/ros:humble-ros-base` with MoveIt, ros2_control and RViz (`Containerfile:1-22`).

## 3. Functional requirements

### 3.1 Kinematics (`cpp_solver/include/yaskawa_kinematics.hpp`, `cpp_solver/src/yaskawa_kinematics.cpp`)

- **FR-1.** The system shall compute the flange pose from six joint angles as the product of these steps: translation (0, 0, 0.33) m, Rz(q1); (0.04, 0, 0), Ry(q2); (0, 0, 0.345), Ry(q3); (0.34, 0, 0.04), Rx(q4); (0, 0, 0), Ry(q5); Rx(q6).
  Source: `yaskawa_kinematics.cpp:18-72`. Verification: `test_forward_kinematics`, which expects the home pose (0.38, 0, 0.715) m within 1e-3 (`test_kinematics.cpp:20-31`).
- **FR-2.** The system shall offer the same forward kinematics from precomputed sine and cosine arrays (`forwardKinematicsCached`); `forwardKinematics` computes these arrays and delegates to it.
  Source: `yaskawa_kinematics.cpp:8-16`. Verification: `test_forward_kinematics` (indirect).
- **FR-3.** The system shall compute a 6×6 Jacobian by forward differences with step 1e-6 rad. The linear rows come from the position difference. The angular rows come from the skew-symmetric part of dR·R0ᵀ.
  Source: `yaskawa_kinematics.cpp:74-99`. Verification: no test (exercised only inside IK).
- **FR-4.** The system shall solve inverse kinematics by damped least squares:
  - it starts from the seed clamped to the joint limits;
  - the step is dq = Jᵀ(JJᵀ + λ²I)⁻¹e with constant λ = 1e-3, and q is clamped after every step;
  - it returns `true` as soon as the position error is below `pos_tol` (default 1e-4 m) and the rotation error is below `rot_tol` (default 1e-3 rad);
  - after `max_iters` iterations (default 100) it returns `true` only if both errors are below twice their tolerances.

  Source: `yaskawa_kinematics.cpp:101-143`, `yaskawa_kinematics.hpp:87-94`. Verification: `test_inverse_kinematics`, an FK→IK round trip from q = (0.2, −0.3, 0.4, −0.1, 0.2, −0.5) with position error < 1e-3 m (`test_kinematics.cpp:33-50`).
- **FR-5.** The system shall hold the GP8 joint limits (minimum, maximum, maximum velocity) as a compile-time table of six 64-byte entries, and shall clamp each joint to [min, max] in `clampJoints`.
  Source: `yaskawa_kinematics.hpp:17-41`, `:96-102`. Verification: `test_cpp26_reflection` reads the table; there is no clamp test.
- **FR-6.** The system shall keep the IK and Jacobian scratch matrices in a `thread_local` workspace, one per thread.
  Source: `yaskawa_kinematics.cpp:6`, `yaskawa_kinematics.hpp:44-54`. Verification: no test.

### 3.2 Trajectories (`yaskawa_trajectory.*`, `coroutine_generator.hpp`)

- **FR-7.** The system shall generate a joint trajectory of `num_samples` points (default 100), spaced evenly over [0, duration]. Position is q_start + (10s³ − 15s⁴ + 6s⁵)(q_end − q_start), with s = t/duration; velocity and acceleration are the analytic derivatives. The result is empty when duration ≤ 0 or `num_samples` < 2.
  Source: `cpp_solver/src/yaskawa_trajectory.cpp:6-40`. Verification: no test.
- **FR-8.** The system shall produce the same point sequence lazily through a coroutine `Generator<TrajectoryPoint>`, one point per `next()` call.
  Source: `yaskawa_trajectory.cpp:42-72`, `coroutine_generator.hpp:13-76`. Verification: `test_coroutine_lazy_trajectory`, which expects 50 points (`test_kinematics.cpp:52-68`).
- **FR-9.** The generator shall rethrow, from `next()`, an exception raised inside the coroutine body.
  Source: `coroutine_generator.hpp:33-35`, `:58-67`. Verification: no test.

### 3.3 Concurrency utilities (header-only)

- **FR-10.** The system shall provide a bounded single-producer/single-consumer queue. `push` returns `false` when the queue is full (usable capacity is Capacity − 1), and `pop` returns an empty `optional` when it is empty.
  Source: `atomic_structures.hpp:19-59`. Verification: `test_lock_free_atomic_structures`.
- **FR-11.** The system shall provide a triple buffer whose `write` never blocks on the reader and whose `read` returns `false` when nothing was written since the last read.
  Source: `atomic_structures.hpp:67-120`. Verification: `test_lock_free_atomic_structures` (single-threaded only). See defect D-1 in section 9.
- **FR-12.** The system shall provide a lock-free LIFO stack (Treiber), which allocates a heap node per push.
  Source: `atomic_structures.hpp:127-175`. Verification: `test_lock_free_atomic_structures`.
- **FR-13.** The system shall provide:
  - a spinlock based on `atomic_flag`;
  - an `atomic_ref` view over a plain array, which ignores out-of-range stores and returns `T{}` for out-of-range loads;
  - a sequentially-consistent emergency-stop flag with trigger, query and reset;
  - a 64-bit counter with relaxed, acq_rel and seq_cst increments.

  Source: `atomic_structures.hpp:182-284`. Verification: `test_lock_free_atomic_structures`.
- **FR-14.** The system shall provide a bounded ring-buffer channel with `produce` / `consume` under the namespace `nvidia::stdexec`, together with local `Receiver`, `OperationState`, `Sender` and `Scheduler` concepts and a scheduler whose operation calls `set_value()` on `start()`.
  Source: `nvidia_stdexec.hpp:21-116`. Verification: `test_nvidia_stdexec_channel` (the channel only).
- **FR-15.** The system shall provide a thread pool of `std::jthread` workers. The default worker count is `hardware_concurrency()`, and 4 when that is 0. `submit` returns a `std::future` and throws `std::runtime_error` once the pool is stopping.
  Source: `thread_pool.hpp:18-78`. Verification: no test (the benchmark only constructs it and prints the worker count, `benchmark_main.cpp:29-32`).
- **FR-16.** The system shall provide a mutex-guarded fixed object pool, which throws `std::runtime_error` when exhausted, and a second SPSC ring buffer with `size()`.
  Source: `memory_pool.hpp:13-52`, `producer_consumer.hpp:12-54`. Verification: no test; neither executable uses them.

### 3.4 Logging and compile-time metadata

- **FR-17.** The system shall pack each log frame into exactly 16 bytes and keep the frames in memory. Each frame holds:
  - a 24-bit microsecond delta since logger construction;
  - a 12-bit source line;
  - an 8-bit event code and 4-bit flags;
  - the six joint angles quantised over [−6.283185, 6.283185] rad into 16, 12, 12, 12, 14 and 14 bits.

  On destruction the logger shall write all frames to its binary file, and it shall write nothing if the file cannot be opened.
  Source: `compressed_logger.hpp:22-39`, `:53-93`. Verification: `test_bitfield_logger`, which expects 100 frames and 1600 bytes (`test_kinematics.cpp:151-163`).
- **FR-18.** The system shall append each telemetry record as the text line `<ns since epoch> | <key> | q=[...] | Pose_XYZ=[x, y, z]` to a log file (default `profiling/rt_telemetry.log`) and store the record in a mutex-guarded in-memory map. `getLatestEntry` shall return `"KeyNotSet"` for an unknown key.
  Source: `rt_logger.hpp:18-71`. Verification: no test; neither executable uses it.
- **FR-19.** The system shall expose the joint names `joint_1_s` … `joint_6_t` and invoke a templated callable once per joint with that joint's name and limit entry. It shall also derive a type name from `__PRETTY_FUNCTION__` on GCC and Clang, and return `"UnknownType"` on other compilers.
  Source: `reflection.hpp:19-58`. Verification: `test_cpp26_reflection`, which expects 6 calls.

### 3.5 Benchmark executable (`benchmark_cpp`)

- **FR-20.** The benchmark shall time and print the following, then print a completion banner:
  - 1,000,000 FK calls;
  - 10,000,000 relaxed atomic increments;
  - 5,000,000 SPSC push+pop pairs;
  - 5,000,000 triple-buffer write+read pairs;
  - 10,000 IK solves run with `std::execution::par_unseq`: targets are FK poses of random joints 1–3 (`mt19937`, seed 42) with joints 4–6 at zero, solved from a zero seed, reported with the success rate.

  Source: `cpp_solver/src/benchmark_main.cpp:22-151`. Verification: no test; CI runs `./robot benchmark` without checking the output (`.github/workflows/test.yaml:33-34`).

### 3.6 Web dashboard (`cpp_solver/web/`)

- **FR-21.** The server shall serve the files of `cpp_solver/web/static/` on TCP port 8080 on all interfaces, with address reuse enabled.
  Source: `server.py:8-16`, `:81-93`. Verification: no test.
- **FR-22.** For `GET` and `HEAD /meshes/<name>`, the server shall look up the base name of the path in `src/yaskawa_workcell_description/meshes/visual/` and answer with `Content-Type: model/stl`, `Access-Control-Allow-Origin: *` and `Content-Length`, or with 404 when the file is missing.
  Source: `server.py:12`, `:18-32`, `:44-56`. Verification: no test.
- **FR-23.** For `GET /api/benchmark`, the server shall run `cpp_solver/build/benchmark_cpp` with a 15 s timeout and answer HTTP 200 with JSON. The body is `{"status":"success","output":…,"error":…}`, or `{"status":"error","message":…}` when the binary is missing or the run raises.
  Source: `server.py:60-79`. Verification: no test.
- **FR-24.** The server shall add `Cache-Control: no-cache, no-store, must-revalidate`, `Pragma: no-cache` and `Expires: 0` to every response.
  Source: `server.py:34-38`. Verification: no test.
- **FR-25.** The page shall:
  - build a hierarchy of seven groups with the same joint origins and rotation axes as FR-1, rotated from Z-up to Y-up;
  - load the seven STL meshes from `/meshes/`;
  - show six sliders bounded by the joint limits with a step of 0.01 rad;
  - rotate the corresponding group on every slider input.

  Source: `index.html:143-266`. Verification: manual test #1 (`tests/manual/tests.json`).
- **FR-26.** The page shall request `/api/benchmark` on button press and show the benchmark stdout, or the error message, in the console card.
  Source: `index.html:103`, `:280-295`. Verification: no test.

### 3.7 Manual test harness (`tests/manual/`)

- **FR-27.** The harness shall serve `tests/manual/` on 127.0.0.1:8765 and return `tests.json` at `/api/tests`. The page shall list each test with a "Mark Passed" button that only shows an alert.
  Source: `tests/manual/serve.py:6-32`, `tests/manual/index.html:14-24`. Verification: no test.

### 3.8 ROS 2 description and MoveIt configuration (`src/`)

- **FR-28.** The xacro macro `motoman_gp8` shall define:
  - the links `base_link`, `link_1_s` … `link_6_t` and `flange`;
  - six revolute joints with the origins, axes, position limits and velocity limits of FR-1 and FR-5, plus efforts 100/100/100/50/50/30;
  - a fixed `joint_flange`;
  - a `ros2_control` system `mock_components/GenericSystem` with a position command interface and position and velocity state interfaces per joint.

  Source: `gp8_macro.xacro:4-228`. Verification: no test.
- **FR-29.** The workcell model shall place the arm base at z = 0.75 m on a 1.2 × 0.9 × 0.75 m worktable on a 4 × 4 × 0.02 m floor, under the root link `world`.
  Source: `workcell.urdf.xacro:7-66`. Verification: no test.
- **FR-30.** The display launch files shall start `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2` (with a `rvizconfig` argument) and static transforms. The workcell variant publishes map→world; the robot-only variant publishes map→base_link and world→base_link.
  Source: `src/yaskawa_workcell_description/launch/display.launch.py:9-52`, `display_robot_only.launch.py:9-60`. Verification: no test.
- **FR-31.** The MoveIt launch files shall start:
  - `move_group` with the URDF, the SRDF, the KDL kinematics plugin (resolution 0.005, timeout 0.05 s, 3 attempts), OMPL (default RRTConnect, with RRTstar available), joint limits and `moveit_simple_controller_manager/MoveItSimpleControllerManager`;
  - `ros2_control_node` at 100 Hz;
  - spawners for `joint_state_broadcaster` and `arm_controller` (`JointTrajectoryController`, position command, action namespace `follow_joint_trajectory`);
  - `rviz2`.

  Source: `src/yaskawa_moveit_config/launch/moveit_robot_only.launch.py:17-119`, `moveit_workcell.launch.py:17-111`, `config/kinematics.yaml:1-5`, `config/ompl_planning.yaml:1-13`, `config/ros2_controllers.yaml:1-24`, `config/moveit_controllers.yaml:1-17`. Verification: no test.
- **FR-32.** The SRDF shall define the planning group `arm` (chain `base_link`→`flange`), the named states `home` (all zero) and `ready` (0, 0.3, 0.5, 0, −0.8, 0 rad), the end effector `flange_ee`, and disabled collisions between adjacent links.
  Source: `config/yaskawa_workcell.srdf:5-41`. Verification: no test.
- **FR-33.** `start_yaskawa_scene.sh` shall:
  1. build the image `ros2-humble-yaskawa:latest` from `Containerfile` if it does not exist;
  2. run `colcon build --symlink-install` in a temporary container with `src/`, `build/` and `install/` mounted;
  3. launch `moveit_robot_only.launch.py` with X11 forwarding, host network and IPC, and `/dev/dri`.

  `run_container.sh` shall open an interactive shell in the same image with the same mounts.
  Source: `start_yaskawa_scene.sh:13-54`, `run_container.sh:20-33`. Verification: no test.

### 3.9 Command line and repository standard

- **FR-34.** `./robot` shall dispatch these verbs, and print usage and exit 1 for a missing or unknown verb:
  - `init`: print the cmake, g++ and eigen3 versions;
  - `build [release|debug|profile|pgo]`;
  - `test`: build Release if `test_cpp` is missing, set `core.hooksPath`, run `test_cpp`;
  - `benchmark`: Profile build, run in `profiling/`, gprof and callgrind exports when the tools exist;
  - `run [web|ros]`;
  - `install` / `uninstall`: copy to or remove `install/bin`;
  - `clean`;
  - `info`: metadata, exit 1 if not installed;
  - `publish`: prints a message only;
  - `debug`: Debug/ASan build, then run `test_cpp`.

  Source: `robot:12-160`. Verification: CI workflows call `init`, `build`, `test`, `benchmark`, `install`, `info` and `uninstall` (`.github/workflows/release-gate.yaml:29-45`, `test.yaml:24-34`).
- **FR-35.** The repository shall carry the repo-quality-template lab tooling (`recipe.ps1`, `.claude/hooks/git/*`, `.github/workflows/*`, `tools/wiki.py`), with the project variables set in `recipe.ps1:9-27`. The project states compliance with revision 4.0.0 of `BEST_REQUIREMENTS-v4.0.0.md`; no project file names repo-quality-template.
  Source: `README.md:5`, `CLAUDE.md:3`, `recipe.ps1:1-95`. Verification: `.github/workflows/propose.yaml:22-43` (branch-name check against `$Code`).

### 3.10 Declared but not implemented

| Claim | Where | What the code has |
| --- | --- | --- |
| C++26 solver | `README.md:3`, `CLAUDE.md` §1, `benchmark_main.cpp:24` | `CMAKE_CXX_STANDARD 23` (`cpp_solver/CMakeLists.txt:4`) |
| "C++26 Compile-Time Static Reflection" | `reflection.hpp:15` | `__PRETTY_FUNCTION__` parsing and `std::index_sequence` (`reflection.hpp:19-58`) |
| NVIDIA stdexec senders/receivers | `nvidia_stdexec.hpp:17`, `index.html:106` | Local concepts and an SPSC ring buffer; no stdexec library is linked (`CMakeLists.txt:25-31`) |
| 1000 Hz control loop with a 60 Hz reader | `atomic_structures.hpp:16`, `:64`, `:74` | No control loop exists; the only configured rate is ros2_control at 100 Hz (`ros2_controllers.yaml:3`) |
| MotoROS2 communication | `run_container.sh:19`, `workcell.urdf.xacro:68` | `mock_components/GenericSystem` only; no MotoROS2 package in `Containerfile` or `package.xml` |
| End-effector targets and real-time trajectory visualisation in the dashboard | `docs/manual.md:11` | Joint sliders and a benchmark button only (`index.html:229-295`) |
| `publish`: "Prepare release assets" / "Publish current release version" | `CLAUDE.md` §1, `robot:28` | Prints a line (`robot:145-147`, `recipe.ps1:67-70`) |
| `debug`: "AddressSanitizer/GDB" | `robot:29` | ASan build and test run; GDB is not invoked (`robot:149-155`) |
| `.dae` meshes and end-effector tools | `src/yaskawa_workcell_description/meshes/README.md:3` | Seven STL link meshes only |
| "Unit tests, lint, format" CI step; "commit what the formatter leaves behind" | `propose.yaml:45`, `CONTRIBUTING.md:6-7` | No linter or formatter is configured; the step runs `init`, `build` and `test` |
| Throughput figures (620.3M ops/s, 55.6M ops/s); "microsecond-level" kinematics | `.claude/skills/cpp-optimization/SKILL.md:16`, `:19`, `docs/manual.md:4` | No recorded benchmark output and no thresholds in the repository |
| "Zero-allocation LM IK solver" | `.github/workflows/release.yaml:37` | Damped least squares with a constant λ (FR-4); no test measures allocations |

## 4. Interfaces

### 4.1 CLI

| Command | Effect | Source |
| --- | --- | --- |
| `./robot init` | Prints `cmake --version`, `g++ --version`, `pkg-config --cflags eigen3` | `robot:42-48` |
| `./robot build [release\|debug\|profile\|pgo]` | `cmake -B cpp_solver/build -DCMAKE_BUILD_TYPE=<Release\|Debug\|Profile\|PGO_Generate>` and build | `robot:50-64` |
| `./robot test` | Release build if needed, `git config core.hooksPath .claude/hooks/git`, runs `test_cpp` | `robot:66-75` |
| `./robot benchmark` | Profile build; runs `benchmark_cpp` in `profiling/`; `gprof` → `profile_report.txt`; `valgrind --tool=callgrind` → `callgrind.out` | `robot:77-99` |
| `./robot run [web\|ros]` | `python3 cpp_solver/web/server.py`, or `start_yaskawa_scene.sh` | `robot:101-110` |
| `./robot install` / `uninstall` / `clean` | Copy to or remove `install/bin`; remove `cpp_solver/build`, `profiling`, `install/bin` | `robot:112-130` |
| `./robot info` | Name, code, version, summary, install status; exit 1 when not installed | `robot:132-143` |
| `./robot publish` | Prints "Publishing version 1.0.0 release asset..." | `robot:145-147` |
| `./robot debug` | Debug (ASan) build, runs `test_cpp` | `robot:149-155` |
| `recipe.ps1 <build\|install\|uninstall\|clean\|run\|publish\|info\|test>` | PowerShell subset of the verbs above; `run` starts the web server only | `recipe.ps1:1-95` |

### 4.2 HTTP

| Server | Method and path | Response | Source |
| --- | --- | --- | --- |
| `server.py` (`0.0.0.0:8080`) | `GET /`, other static paths | Files from `cpp_solver/web/static/` | `server.py:14-16`, `:57-58` |
| | `GET`, `HEAD /meshes/<name>` | STL bytes, `model/stl`, CORS `*`; 404 when missing | `server.py:18-32`, `:44-56` |
| | `GET /api/benchmark` | 200, JSON `{status, output, error}` or `{status, message}` | `server.py:60-79` |
| `tests/manual/serve.py` (`127.0.0.1:8765`) | `GET /api/tests` | Contents of `tests.json` | `tests/manual/serve.py:13-21` |
| | other `GET` paths | Files from `tests/manual/` | `tests/manual/serve.py:9-11` |

### 4.3 C++ API (namespace `yaskawa`)

| Symbol | Signature (abridged) | Source |
| --- | --- | --- |
| `DOF` | `constexpr size_t DOF = 6` | `yaskawa_kinematics.hpp:14` |
| `YaskawaKinematics::forwardKinematics` | `Isometry3d (const Matrix<double,6,1>& q) const noexcept` | `yaskawa_kinematics.hpp:75` |
| `YaskawaKinematics::computeJacobian` | `Matrix<double,6,6> (const Matrix<double,6,1>&) const noexcept` | `yaskawa_kinematics.hpp:84` |
| `YaskawaKinematics::inverseKinematics` | `bool (const Isometry3d& target, const q& init, q& out, double pos_tol=1e-4, double rot_tol=1e-3, int max_iters=100) const noexcept` | `yaskawa_kinematics.hpp:87-94` |
| `YaskawaKinematics::clampJoints` | `q (const q&) const noexcept` | `yaskawa_kinematics.hpp:96-102` |
| `KinematicsSolverConcept`, `JointVectorConcept` | C++20 concepts | `yaskawa_kinematics.hpp:57-68` |
| `QuinticTrajectoryPlanner::planJointTrajectory` | `vector<TrajectoryPoint> (q_start, q_end, double duration, int num_samples=100) const` | `yaskawa_trajectory.hpp:22-27` |
| `QuinticTrajectoryPlanner::generateLazyJointTrajectory` | `Generator<TrajectoryPoint> (q_start, q_end, duration, num_samples=100) const` | `yaskawa_trajectory.hpp:31-36` |
| `TrajectoryPoint` | `{double time; q position, velocity, acceleration;}` | `yaskawa_trajectory.hpp:10-15` |
| `atomic::*` | `LockFreeSPSCQueue<T,N>`, `LockFreeTripleBuffer<T>`, `LockFreeStack<T>`, `LockFreeSpinlock`, `AtomicRefArray<T,N>`, `AtomicEmergencyStop`, `AtomicMetricsCounter` | `atomic_structures.hpp:19-284` |
| `BitFieldLogger`, `RealTimeLogger`, `ThreadPoolScheduler`, `FixedMemoryPool<T,N>`, `LockFreeRingBuffer<T,N>`, `meta::*`, `nvidia::stdexec::*` | see FR-14 to FR-19 | `cpp_solver/include/*.hpp` |

### 4.4 ROS 2

| Launch file | Nodes | Model | Source |
| --- | --- | --- | --- |
| `yaskawa_workcell_description/display.launch.py` | static TF map→world, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2` | `workcell.urdf.xacro` | `display.launch.py:9-52` |
| `yaskawa_workcell_description/display_robot_only.launch.py` | static TF map→base_link and world→base_link, same three nodes | `robot_only.urdf.xacro` | `display_robot_only.launch.py:9-60` |
| `yaskawa_moveit_config/moveit_robot_only.launch.py` | two static TFs, `robot_state_publisher`, `ros2_control_node`, spawners, `move_group`, `rviz2` | `robot_only.urdf.xacro` + SRDF | `moveit_robot_only.launch.py:17-119` |
| `yaskawa_moveit_config/moveit_workcell.launch.py` | static TF map→world and the same nodes | `workcell.urdf.xacro` + SRDF | `moveit_workcell.launch.py:17-111` |

Controller interface: `arm_controller`, a `FollowJointTrajectory` action at `follow_joint_trajectory` over joints `joint_1_s` … `joint_6_t` (`moveit_controllers.yaml:7-17`, `ros2_controllers.yaml:8-24`).

### 4.5 File formats

| File | Format | Source |
| --- | --- | --- |
| `profiling/*.bin` (`ultra_compact_trace.bin`, `test_bit_field.bin`) | Concatenated 16-byte packed `UltraCompactBitFrame` records: `timestamp_delta_us:24, line_id:12, event_code:8, flags:4, q0:16, q1:12, q2:12, q3:12, q4:14, q5:14`. Bit order within a word is compiler-defined. No reader exists in the repository | `compressed_logger.hpp:21-39` |
| `profiling/rt_telemetry.log` | Text, one record per line, see FR-18 | `rt_logger.hpp:42-49` |
| `profiling/profile_report.txt`, `profiling/callgrind.out`, `profiling/gmon.out` | gprof report, callgrind trace, gprof raw data | `robot:86-96` |
| `tests/manual/tests.json` | JSON array of `{id, title, description}` | `tests/manual/tests.json:1-7` |
| `meshes/visual/*.stl`, `meshes/collision/*.stl` | Binary STL, seven links each (on disk, e.g. `gp8_link_6_t.stl` starts with a `COLOR=` header) | `src/yaskawa_workcell_description/meshes/` |

## 5. Data

**Joint data.** One table appears in four places: `yaskawa_kinematics.hpp:34-41`, `gp8_macro.xacro:47-167`, `index.html:230-233` and `joint_limits.yaml:1-31`.

| Joint | Axis | Origin from parent (m) | Min (rad) | Max (rad) | Max vel. (rad/s) | Max acc. (rad/s²) | Effort |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `joint_1_s` | Z | (0, 0, 0.33) | −2.967 | 2.967 | 7.85 | 10.0 | 100 |
| `joint_2_l` | Y | (0.04, 0, 0) | −1.134 | 2.530 | 6.70 | 10.0 | 100 |
| `joint_3_u` | Y | (0, 0, 0.345) | −1.221 | 3.316 | 9.07 | 12.0 | 100 |
| `joint_4_r` | X | (0.34, 0, 0.04) | −3.316 | 3.316 | 9.60 | 15.0 | 50 |
| `joint_5_b` | Y | (0, 0, 0) | −2.356 | 2.356 | 9.60 | 15.0 | 50 |
| `joint_6_t` | X | (0, 0, 0) | −6.283 | 6.283 | 17.45 | 20.0 | 30 |

**Storage.** There is no database. In-memory buffers are the `BitFieldLogger` frame vector (100,000 frames reserved, `compressed_logger.hpp:45`) and the `RealTimeLogger` map. Output files go to `profiling/` (git-ignored, `.gitignore:7`) and binaries to `cpp_solver/build/` and `install/bin/`. The mesh assets total 14 STL files.

## 6. Non-functional requirements

- **NFR-1.** Release builds shall use `-O3 -march=native -ffast-math`. *Inference:* `-march=native` ties the binaries to the CPU family of the build host. Source: `cpp_solver/CMakeLists.txt:34-37`.
- **NFR-2.** Debug builds shall use `-O0 -g -fsanitize=address` for the library and both executables. Source: `CMakeLists.txt:38-43`.
- **NFR-3.** Profile builds shall add `-pg` for gprof. PGO_Generate and PGO_Use builds shall add `-fprofile-generate` and `-fprofile-use`. Source: `CMakeLists.txt:44-61`.
- **NFR-4.** Layout shall be checked at compile time: the joint-limit entry is exactly 64 bytes, a log frame is exactly 16 bytes, and `YaskawaKinematics` satisfies `KinematicsSolverConcept`. Source: `yaskawa_kinematics.hpp:32`, `:105`; `compressed_logger.hpp:39`.
- **NFR-5.** The kinematics member functions shall be `noexcept`, and the IK and Jacobian work matrices shall be fixed-size Eigen types held in a thread-local buffer. Source: `yaskawa_kinematics.hpp:44-54`, `:75-102`.
- **NFR-6.** The shared atomics of the queues, buffers and counters shall each be aligned to 64 bytes. Source: `atomic_structures.hpp:57-58`, `:119`, `:136`, `:197`, `:251`, `:283`.
- **NFR-7.** A benchmark run started over HTTP shall be stopped after 15 s. Source: `server.py:70`.
- **NFR-8.** The ros2_control update rate shall be 100 Hz, and MoveIt IK shall time out after 0.05 s with 3 attempts. Source: `ros2_controllers.yaml:3`, `kinematics.yaml:2-5`.
- **NFR-9.** Shell entry points shall be bash scripts for Linux, and the ROS scene requires Podman with X11 and `/dev/dri`. Source: `robot:1`, `start_yaskawa_scene.sh:1-54`.
- **NFR-10.** The dashboard page requires network access to cdnjs.cloudflare.com and cdn.jsdelivr.net. Source: `index.html:90-92`.

The repository states no latency, throughput or accuracy targets: the benchmark prints numbers but checks no thresholds (`benchmark_main.cpp:57-144`).

## 7. Constraints and dependencies

There are no lock files. Versions come from configuration files:

| Dependency | Version / constraint | Source |
| --- | --- | --- |
| CMake | ≥ 3.14 (solver); ≥ 3.8 (ROS packages) | `cpp_solver/CMakeLists.txt:1`, `src/*/CMakeLists.txt:1` |
| C++ standard | C++23, required | `cpp_solver/CMakeLists.txt:4-5` |
| Compiler | "GCC 15+ / Clang 18+" (stated, not enforced) | `docs/install.md:5` |
| Eigen3 | ≥ 3.3 (`Eigen3::Eigen`) | `cpp_solver/CMakeLists.txt:13` |
| Threads | `Threads::Threads` | `cpp_solver/CMakeLists.txt:14` |
| Python | 3, standard library (`http.server`, `socketserver`, `subprocess`, `json`) | `server.py:1-6` |
| Three.js | r128 (cdnjs); `three@0.128.0` OrbitControls and STLLoader (jsdelivr) | `index.html:90-92` |
| ROS 2 | Humble: `ros-humble-moveit`, `-moveit-ros-visualization`, `-ros2-control`, `-ros2-controllers`, `-joint-state-publisher-gui`, `-robot-state-publisher`, `-xacro`, `-kdl-parser`, `-urdf`, `rviz2`, `python3-colcon-common-extensions` | `Containerfile:1-22` |
| ROS package dependencies | `joint_state_publisher(_gui)`, `robot_state_publisher`, `rviz2`, `xacro`; `moveit_ros_move_group`, `moveit_ros_visualization`, `moveit_kinematics`, `moveit_planners_ompl` | `src/*/package.xml` |
| CI actions | `actions/checkout@v4`, `softprops/action-gh-release@v2`; runner `ubuntu-latest` with apt `cmake g++ libeigen3-dev python3` | `.github/workflows/*.yaml` |
| License | MIT (`LICENSE`); `Apache-2.0` in both `package.xml` | `LICENSE:1`, `src/*/package.xml:8` |

## 8. Acceptance

The system meets this specification when the following checks pass on a Linux host with the dependencies of section 7.

1. `./robot debug` builds without `NDEBUG`, so the assertions of FR-1, FR-4, FR-8, FR-10 to FR-14, FR-17 and FR-19 are active, and the run ends with `ALL UNIT TESTS PASSED SUCCESSFULLY` (`test_kinematics.cpp:204-206`). `./robot test` alone is not sufficient, because its Release build compiles the assertions out (see D-2).
2. `./robot benchmark` prints sections 1–3 and the completion banner (FR-20).
3. `./robot run`, then `http://localhost:8080`:
   - the seven meshes load;
   - manual test #1 passes (sliders rotate the links, FR-25);
   - the benchmark button shows the benchmark output (FR-23, FR-26);
   - `curl -I http://localhost:8080/meshes/gp8_base_link.stl` returns 200 with `model/stl`, and a missing name returns 404 (FR-22). *This check is proposed here; no project file contains it.*
4. `./robot run ros` opens RViz with the MoveIt panel. Planning group `arm` plans and executes from `home` to `ready` on the mock hardware (FR-31, FR-32).
5. The joint table of section 5 is identical in its four source files.

## 9. Open questions

**Defects found by reading the code.** None of them was run.

- **D-1.** `LockFreeTripleBuffer::read` writes the dirty index into the read slot without moving the old read index into the dirty slot (`atomic_structures.hpp:104`). A hand trace from the initial flags `0x00010200` (write=0, dirty=1, read=2) gives write=0, dirty=1, read=0 after write, read, write, so the writer then writes the buffer the reader holds. Is the buffer meant for concurrent use?
- **D-2.** The tests rely on `assert`, but CI and `./robot test` build Release, and CMake's GCC Release flags include `-DNDEBUG`. Should CI run a Debug build?
- **D-3.** `./robot benchmark` runs in `profiling/` while `benchmark_cpp` writes `profiling/ultra_compact_trace.bin` relative to it (`robot:83`, `benchmark_main.cpp:30`). Is the trace expected at `profiling/profiling/`?
- **D-4.** `workcell.urdf.xacro:69-104` declares a second `ros2_control` block over the joints that the macro already claims (`gp8_macro.xacro:179-226`). Is the workcell MoveIt launch expected to start?
- **D-5.** The robot-only launch files give `base_link` two static parents (`map` and `world`).
- **D-6.** `yaskawa_moveit_config` does not install `rviz/`, but its launch files load `rviz/moveit.rviz` from the share directory (`yaskawa_moveit_config/CMakeLists.txt:6-9`, `moveit_robot_only.launch.py:94`).
- **D-7.** The SRDF robot name is `yaskawa_workcell`, and the SRDF references the `worktable` and `floor` links; the same SRDF is used with `robot_only.urdf.xacro`, whose robot is named `yaskawa_gp8`.

**Questions the code does not answer:**

1. Who uses the project, and for which cell? The name `waam-manipulator` and "Additive Lab" (`LICENSE:3`) suggest an additive-manufacturing lab. *This is an inference, not a statement in the code.*
2. Are the link offsets and limits taken from the GP8 datasheet, and are they correct? No source is cited. Is the zero wrist-to-flange offset (FR-1) intended, and is a tool or TCP frame planned?
3. Where do the STL meshes come from, and under what license? Why do the collision meshes exist when nothing references them (`gp8_macro.xacro:27`)?
4. What latency, throughput or IK success-rate targets apply? Which machine produced the figures in `.claude/skills/cpp-optimization/SKILL.md`?
5. Is a real controller (MotoROS2) planned, and on which controller and firmware?
6. Should `std::execution::par_unseq` run in parallel? No TBB is linked, and whether libstdc++ executes the IK benchmark sequentially was not checked.
7. Which license applies: MIT (`LICENSE`) or Apache-2.0 (`package.xml`)?
8. *Answered by the file:* the non-empty `GITHUB_KEY` in the tracked `.claude/.env` is placeholder text in angle brackets with no GitHub token prefix, not a credential. Open: should the tracked file be removed, given that `.gitignore:24` and `CLAUDE.md:42` say it is ignored?
9. Is C++26 the target? CMake builds C++23. Which compiler versions are required?
10. Why do both `./robot` and `recipe.ps1` exist, with different verb sets?
11. Should the STL files move to Git LFS, as `.gitattributes:11` declares?
12. Is `/api/benchmark` meant to be reachable from other hosts? The server binds to all interfaces (`server.py:89`).
