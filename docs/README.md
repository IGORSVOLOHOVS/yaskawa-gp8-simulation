# Yaskawa GP8 Kinematics & Simulation Engine (`waam-manipulator`): documentation hub

This repository holds three loosely coupled parts for the six-axis Yaskawa Motoman GP8 arm:

1. a C++ static library `yaskawa_kinematics` (forward kinematics, finite-difference Jacobian, damped-least-squares inverse kinematics, quintic joint trajectories) plus header-only concurrency and logging utilities, built into a benchmark executable and a test executable (`cpp_solver/`);
2. a Python HTTP server and a Three.js page that draws the GP8 STL meshes and moves the joints with sliders (`cpp_solver/web/`);
3. two ROS 2 Humble packages, a URDF/xacro description and a MoveIt 2 configuration, built and launched inside a Podman container (`src/`, `Containerfile`, `start_yaskawa_scene.sh`).

The code does not say who uses it or for which cell. The project name `waam-manipulator` (`recipe.ps1:9`) and the copyright holder "Additive Lab" (`LICENSE:3`) are the only hints. See the open questions in [../SPEC.md](../SPEC.md#9-open-questions).

## Status

- **Last commits.** The C++, web and URDF code last changed in `b2b124e` on 2026-10-06 ("fix(web): position joint 5 at wrist center and fix http response order"). The last commit that touched `robot` was `c4c1125` on 2026-10-06: it changed the `info` verb. The head commit `4961b01` changed only `.github/workflows/release.yaml`. All 11 commits in the history of `release` are dated 2026-10-06. A tag `v1.0.0` exists on `4961b01` (`git tag`). `origin/test` is 22 commits ahead of `origin/release` (last commit 2026-10-10); this document does not describe those commits.
- **Tests.** One C++ test executable, `test_cpp`, with 8 test functions (`cpp_solver/src/test_kinematics.cpp:190-208`) and one manual test (`tests/manual/tests.json`). The automated tests use `assert`, and the default test path builds them with assertions compiled out (see [Known limitations](#known-limitations-and-problems)).
- **CI.** Five GitHub Actions workflows live in `.github/workflows/` (`propose`, `test`, `release-gate`, `release`, `sweep`). Whether they currently pass was not checked: no network calls were made.
- **Visibly unfinished.**
  - `publish` only prints a message (`robot:145-147`, `recipe.ps1:67-70`).
  - The web page has no end-effector targets and no trajectory view, although `docs/manual.md:11` mentions both.
  - No MotoROS2 driver is present: the ros2_control hardware is `mock_components/GenericSystem` (`gp8_macro.xacro:181`).
  - The collision meshes in `meshes/collision/` are not referenced anywhere.

## Layout

| Path | What it is |
| --- | --- |
| `robot` | Bash CLI with the verbs init, build, test, benchmark, run, install, uninstall, clean, info, publish, debug. CLAUDE.md §1 names it the primary interface (and lists all verbs except `debug`) |
| `cpp_solver/CMakeLists.txt` | Builds the static library `yaskawa_kinematics` and the executables `benchmark_cpp` and `test_cpp`; build profiles Release/Debug/Profile/PGO_Generate/PGO_Use |
| `cpp_solver/include/yaskawa_kinematics.hpp`, `src/yaskawa_kinematics.cpp` | GP8 joint limits, forward kinematics, Jacobian, inverse kinematics |
| `cpp_solver/include/yaskawa_trajectory.hpp`, `src/yaskawa_trajectory.cpp` | Quintic joint trajectory, as a vector or through a coroutine generator |
| `cpp_solver/include/coroutine_generator.hpp` | `Generator<T>` coroutine type |
| `cpp_solver/include/atomic_structures.hpp` | SPSC queue, triple buffer, Treiber stack, spinlock, `atomic_ref` array, E-stop flag, counter |
| `cpp_solver/include/compressed_logger.hpp` | 16-byte bit-field frame logger to a binary file |
| `cpp_solver/include/rt_logger.hpp` | Text telemetry logger with an in-memory map |
| `cpp_solver/include/reflection.hpp` | Joint names and compile-time iteration over joints |
| `cpp_solver/include/nvidia_stdexec.hpp` | Local sender/receiver concepts and a ring-buffer channel (no NVIDIA library is linked) |
| `cpp_solver/include/thread_pool.hpp`, `memory_pool.hpp`, `producer_consumer.hpp` | Thread pool, fixed object pool, ring buffer |
| `cpp_solver/src/benchmark_main.cpp` | Benchmark executable |
| `cpp_solver/src/test_kinematics.cpp` | Test executable |
| `cpp_solver/web/server.py` | HTTP server on port 8080: static page, STL meshes, `/api/benchmark` |
| `cpp_solver/web/static/index.html` | Three.js page with joint sliders and a benchmark button |
| `src/yaskawa_workcell_description/` | ROS 2 package: `gp8_macro.xacro`, `robot_only.urdf.xacro`, `workcell.urdf.xacro`, display launch files, RViz configs, STL meshes |
| `src/yaskawa_moveit_config/` | ROS 2 package: SRDF, KDL/OMPL/controller YAML, MoveIt launch files, RViz config |
| `Containerfile` | ROS 2 Humble image with MoveIt, ros2_control and RViz |
| `start_yaskawa_scene.sh` | Builds the image if it is missing, runs `colcon build`, launches the MoveIt scene |
| `run_container.sh` | Opens an interactive shell in the same image |
| `tests/manual/` | Manual test list and a local page that shows it (port 8765) |
| `docs/install.md`, `docs/manual.md` | Existing install guide and user manual |
| `.github/ISSUES/`, `.github/PULL_REQUESTS/` | Markdown copies of issue #1 and PR #1 (joint 5 offset) |
| `.claude/skills/cpp-optimization/SKILL.md` | Project-specific C++ coding guidelines for the AI assistant |
| `gmon.out` | Committed gprof output (19 KB), although `.gitignore:9` lists it |

## Architecture

The C++ library and the ROS 2 packages share no code. They describe the same kinematic chain twice: the joint origins, axes and limits in `yaskawa_kinematics.cpp:18-72` / `yaskawa_kinematics.hpp:34-41` equal those in `gp8_macro.xacro:47-167`. The web page holds a third copy in JavaScript (`index.html:160-176`, `230-233`). The page never calls the C++ kinematics. It rotates Three.js groups directly (`index.html:259-266`) and reaches C++ only by running the benchmark binary through `/api/benchmark` (`server.py:60-79`).

```mermaid
flowchart LR
  cli["robot (bash CLI)"] -->|cmake| lib["yaskawa_kinematics static lib"]
  hdr["header-only utilities (atomic_structures, compressed_logger, rt_logger, reflection, ...)"]
  lib --> bench["benchmark_cpp"]
  lib --> tst["test_cpp"]
  hdr --> bench
  hdr --> tst
  cli -->|run web| srv["web/server.py port 8080"]
  srv -->|GET /api/benchmark| bench
  srv -->|static files| page["static/index.html, Three.js r128 from CDN"]
  srv -->|GET /meshes/name.stl| meshes["meshes/visual STL files"]
  cli -->|run ros| scene["start_yaskawa_scene.sh"]
  scene -->|podman build| img["Containerfile, ROS 2 Humble"]
  scene -->|colcon build, ros2 launch| moveit["yaskawa_moveit_config: move_group, ros2_control_node, rviz2"]
  moveit --> desc["yaskawa_workcell_description: gp8_macro.xacro"]
  desc --> meshes
  bench --> prof["profiling/: gmon.out, callgrind.out, profile_report.txt"]
```

External dependencies at run time:
- **Three.js and its loaders** come from cdnjs and jsdelivr (`index.html:90-92`), so the page needs internet access.
- **The ROS scene** needs Podman, an X11 display and `/dev/dri` (`start_yaskawa_scene.sh:21-54`).
- **No hardware.** Nothing talks to a real robot: both ros2_control blocks use `mock_components/GenericSystem` (`gp8_macro.xacro:181`, `workcell.urdf.xacro:71`).

## Build and run

Prerequisites, with their sources:

| Item | Version / note | Source |
| --- | --- | --- |
| CMake | >= 3.14 | `cpp_solver/CMakeLists.txt:1` |
| C++ standard | C++23 (README says C++26) | `cpp_solver/CMakeLists.txt:4` |
| Compiler | "GCC 15+ / Clang 18+" is stated in the docs; CMake does not check it. CI uses the default `g++` of `ubuntu-latest` | `docs/install.md:5`, `.github/workflows/test.yaml:22` |
| Eigen3 | >= 3.3 (`libeigen3-dev`) | `cpp_solver/CMakeLists.txt:13`, `docs/install.md:7` |
| Threads | required | `cpp_solver/CMakeLists.txt:14` |
| gprof, valgrind | optional; used by `benchmark` only when found | `robot:86`, `robot:92` |
| Python 3 | standard library only | `cpp_solver/web/server.py:1-6` |
| Podman, X11 | for `run ros` | `start_yaskawa_scene.sh:13-54` |
| Base image | `docker.io/osrf/ros:humble-ros-base` | `Containerfile:1` |

C++ part (`README.md:11-27`, `docs/install.md:13-16`):

```bash
./robot init              # prints cmake, g++ and eigen3 versions (robot:42-48)
./robot build release     # or debug | profile | pgo (robot:50-64)
./robot test              # builds Release if test_cpp is missing, runs it (robot:66-75)
./robot benchmark         # Profile build, runs benchmark_cpp in profiling/ (robot:77-99)
./robot install           # copies both binaries to install/bin/ (robot:112-118)
./robot info              # metadata; exit code 1 if not installed (robot:132-143)
./robot debug             # Debug build with AddressSanitizer, runs test_cpp (robot:149-155)
./robot clean             # removes cpp_solver/build, profiling, install/bin (robot:126-130)
```

Every `./robot` call first creates `profiling/` in the project root (`robot:10`).

Web dashboard (`robot:101-109`, `docs/manual.md:8-11`):

```bash
./robot run          # same as ./robot run web: python3 cpp_solver/web/server.py
# then open http://localhost:8080
```

ROS 2 / MoveIt scene (`robot:103-105`):

```bash
./robot run ros      # runs start_yaskawa_scene.sh
```

`start_yaskawa_scene.sh` runs `podman build -t ros2-humble-yaskawa:latest -f Containerfile .` when the image is missing (line 15). It then runs `colcon build --symlink-install` in a throw-away container (line 37) and finally `ros2 launch yaskawa_moveit_config moveit_robot_only.launch.py` (line 54). `run_container.sh` opens an interactive shell in the same image with `src/`, `build/` and `install/` mounted. The other launch files (`display.launch.py`, `display_robot_only.launch.py`, `moveit_workcell.launch.py`) exist, but no project file shows how to invoke them.

## Configuration

There are no environment variables or CLI flags for the C++ executables. Everything below is a constant in a file.

| Name | Meaning | Default | Source |
| --- | --- | --- | --- |
| `./robot build <profile>` | CMake build type: `release`→Release, `debug`→Debug, `profile`→Profile, `pgo`→PGO_Generate | Release | `robot:50-58` |
| `CMAKE_BUILD_TYPE=PGO_Use` | PGO use pass; reachable only by calling CMake directly | none | `cpp_solver/CMakeLists.txt:56-61` |
| `./robot run <mode>` | `web` or `ros` | `web` | `robot:102` |
| `PORT` | Dashboard server port, bound on all interfaces | 8080 | `cpp_solver/web/server.py:8`, `:89` |
| `BENCHMARK_BIN` | Binary run by `/api/benchmark` | `cpp_solver/build/benchmark_cpp` | `server.py:11` |
| `MESHES_DIR` | Directory served under `/meshes/` | `src/yaskawa_workcell_description/meshes/visual` | `server.py:12` |
| `PORT` (manual tests) | Manual test page, bound on 127.0.0.1 | 8765 | `tests/manual/serve.py:6`, `:25` |
| `pos_tol`, `rot_tol`, `max_iters` | IK tolerances (m, rad) and iteration cap | 1e-4, 1e-3, 100 | `yaskawa_kinematics.hpp:87-94` |
| `num_samples` | Trajectory points | 100 | `yaskawa_trajectory.hpp:22-36` |
| `DISPLAY` | X display passed to the container | `:0` | `start_yaskawa_scene.sh:25`, `run_container.sh:13` |
| `rvizconfig` (launch arg) | RViz config of the display launch files | package `rviz/workcell.rviz` or `rviz/robot_only.rviz` | `display.launch.py:25-29` |
| `update_rate` | ros2_control controller manager rate | 100 Hz | `src/yaskawa_moveit_config/config/ros2_controllers.yaml:3` |
| `.claude/.env` | Local credentials file, read by `recipe.ps1:32-40`; template `.claude/.env.example` names `GITHUB_TOKEN` | none | `.claude/.env.example:4` |

## Usage

- **Check the solver.** Run `./robot debug` to get a test run with assertions active (Debug build, no `NDEBUG`). The output ends with `ALL UNIT TESTS PASSED SUCCESSFULLY` (`test_kinematics.cpp:204-206`).
- **Measure.** `./robot benchmark` prints three sections: FK latency and throughput over 1,000,000 calls; atomic, SPSC queue and triple-buffer throughput; parallel IK over 10,000 poses with a success rate (`benchmark_main.cpp:38-144`). With gprof and valgrind installed, it also writes `profiling/profile_report.txt` and `profiling/callgrind.out` (`robot:86-96`).
- **Look at the arm.** Run `./robot run` and open `http://localhost:8080`. Six sliders, limited to the joint ranges, rotate the S, L, U, R, B and T axes (`index.html:229-266`). The button "Run C++26 High-Speed Benchmark" runs `benchmark_cpp` on the server and prints its stdout in the console card (`index.html:280-295`). The binary must be built first: otherwise the JSON says "Benchmark binary not found" (`server.py:66-67`).
- **Plan with MoveIt.** `./robot run ros` is meant to open RViz with the MoveIt panel on the robot-only model. It was not launched, and the RViz config it loads is not installed (see [Known limitations](#known-limitations-and-problems), item 8). The SRDF defines the planning group `arm` (`base_link`→`flange`) and the named states `home` and `ready` (`yaskawa_workcell.srdf:5-26`).
- **Use the library.** Link `yaskawa_kinematics` and include `yaskawa_kinematics.hpp` / `yaskawa_trajectory.hpp`. `test_kinematics.cpp:20-68` shows an FK call, an IK round trip and a lazy trajectory loop.

## Testing

- **`test_cpp`** (`cpp_solver/src/test_kinematics.cpp`) runs 8 functions in sequence:
  - `test_forward_kinematics`: home pose at (0.38, 0, 0.715) m;
  - `test_inverse_kinematics`: FK→IK round trip, position error < 1e-3 m;
  - `test_coroutine_lazy_trajectory`: 50 points;
  - `test_lock_free_atomic_structures`: SPSC queue, triple buffer, stack, spinlock, `atomic_ref`, E-stop, counter, all single-threaded;
  - `test_cpp26_reflection`: 6 joints;
  - `test_bitfield_logger`: 100 frames = 1600 bytes;
  - `test_nvidia_stdexec_channel`;
  - `test_std_execution_policies`.

  It is a plain executable, not registered with CTest (`CMakeLists.txt` has no `enable_testing`/`add_test`).
- **Not covered by any test:** `planJointTrajectory` (the vector variant), `computeJacobian` on its own, `RealTimeLogger`, `ThreadPoolScheduler::submit`, `FixedMemoryPool`, `LockFreeRingBuffer`, any concurrent use of the lock-free structures, `server.py`, and the ROS 2 packages.
- **Manual test #1** (`tests/manual/tests.json`): moving the sliders rotates the links. `tests/manual/serve.py` shows the list on `127.0.0.1:8765`. The "Mark Passed" button only shows an alert and stores nothing (`tests/manual/index.html:24`).
- **CI.** `propose`, `test` and `release-gate` run `./robot init`, `build release` and `test`; `release` runs `build release` and `test` only; `sweep` only prunes branches. `test.yaml` also runs `./robot benchmark` and `python3 tools/wiki.py`; `release-gate.yaml` also runs `install`, `info` and `uninstall`.

## Known limitations and problems

Items marked *inference* come from reading the code and were not run.

1. **Assertions are off in the default test path.** `./robot test` builds Release when `test_cpp` is missing (`robot:67-70`), and so does CI (`build release`). CMake's Release flags for GCC append `-DNDEBUG` (checked in `Modules/Compiler/GNU.cmake` of the CMake 4.1 installed here). Every `assert` in `test_kinematics.cpp` is therefore removed, and `test_cpp` can fail only by crashing. *Inference.* `./robot debug` builds without `NDEBUG`.
2. **The C++ standard is C++23, not C++26.** `CMakeLists.txt:4` sets C++23. The "C++26 static reflection" (`reflection.hpp:15`) is built from `__PRETTY_FUNCTION__` and `std::index_sequence`. `nvidia_stdexec.hpp` is a local header: CMake links only Eigen3 and Threads (`CMakeLists.txt:25-31`).
3. **The triple buffer loses a slot on read.** `LockFreeTripleBuffer::read` writes the dirty index into the read slot but leaves the dirty slot unchanged, so the old read index is dropped (`atomic_structures.hpp:104`). A hand trace from the initial flags `0x00010200` shows that after write, read, write the writer targets the buffer the reader holds. *Inference*; only a single-threaded write→read is tested (`test_kinematics.cpp:87-94`).
4. **The benchmark trace file is probably never written.** `./robot benchmark` changes into `profiling/` (`robot:83`), and `benchmark_cpp` opens `profiling/ultra_compact_trace.bin` relative to that directory (`benchmark_main.cpp:30`), which resolves to `profiling/profiling/`. Nothing creates that directory, and `BitFieldLogger::flushToFile` drops the data silently when the file cannot be opened (`compressed_logger.hpp:86-93`). *Inference.* The 24-bit timestamp field wraps after about 16.7 s (`compressed_logger.hpp:24`).
5. **The web page does not use the C++ solver.** It also needs CDN access, and the server listens on all interfaces. Any client that can reach port 8080 can start `benchmark_cpp` with a GET request, and the server answers HTTP 200 even when the binary is missing (`server.py:61-67`, `:89`).
6. **No TCP or tool offset.** The joint 5 and joint 6 origins, and the flange joint, have zero translation (`yaskawa_kinematics.cpp:56-69`, `gp8_macro.xacro:142`, `:165`, `:175`), so the "flange" pose is the wrist centre. The trajectory planner does not check the velocity limits stored in `GP8_JOINT_LIMITS` (`yaskawa_trajectory.cpp:6-40`).
7. **Collision geometry uses the visual meshes.** It points to `meshes/visual/*.stl` (e.g. `gp8_macro.xacro:27`); the smaller files in `meshes/collision/` are unused.
8. **The ROS configuration has three questionable points.** *Inference*; none of them was launched.
   - `workcell.urdf.xacro:69-104` adds a second `ros2_control` block for the six joints that the macro already declares (`gp8_macro.xacro:179-226`).
   - The robot-only launch files publish two static transforms with the same child `base_link` (`moveit_robot_only.launch.py:38-50`, `display_robot_only.launch.py:17-29`).
   - `yaskawa_moveit_config/CMakeLists.txt:6-9` installs only `config` and `launch`, while the launch files read `rviz/moveit.rviz` from the installed share directory (`moveit_robot_only.launch.py:94`).
9. **The STL files show as modified.** `.gitattributes:11` sends `*.stl` through Git LFS, but the committed STL blobs are plain git objects. In this clone, `git status` lists all 14 STL files as modified (`git diff --stat`: e.g. "Bin 146184 -> 131 bytes"), although the files on disk are the full meshes.
10. **`.claude/.env` is tracked.** It holds a non-empty value for `GITHUB_KEY`, while `.gitignore:24` and `CLAUDE.md:42` say the file is ignored. Its variable name also differs from the template (`GITHUB_TOKEN`). The value is placeholder text in angle brackets with no GitHub token prefix, so it is not a credential (checked by pattern, without printing it).
11. **The license is stated twice, differently.** `LICENSE` is MIT; both `package.xml` files declare `Apache-2.0`.
12. **The requirements link is unreachable.** `README.md:5` and `CONTRIBUTING.md:14` link to a local file under `/home/.../Downloads`, which a reader of the repository cannot open.
13. **Some commands report success without doing the work.** `./robot install` ignores copy failures (`robot:115-116`). `release.yaml:30-33` always publishes the fixed tag `v1.0.0`.

## Repository tooling

The project uses the lab tooling of repo-quality-template (<https://github.com/IGORSVOLOHOVS/repo-quality-template>). `README.md:5` and `CLAUDE.md:3` state compliance with revision 4.0.0 of `BEST_REQUIREMENTS-v4.0.0.md`; no project file names repo-quality-template. What is specific here:

- **`recipe.ps1` variables.**
  - `$Name = 'waam-manipulator'`, `$Code = 'wmp'`, `$App = 'YaskawaGP8Solver'`, `$Version = '1.0.0'`.
  - `$Entry = 'cpp_solver/build/benchmark_cpp'`, `$Console = $true`, `$Include = @('cpp_solver')`.
  - `$Needs`, `$Tools`, `$Imports` and `$Provides` are empty.
  - `$CommitScopes` = core, build, ci, docs, deps; one reviewer login in `$Reviewers`.
  - `$OverridePhrase` is set (value not reproduced here) (`recipe.ps1:9-27`).
- **`recipe.ps1` verbs.**
  - `build`: CMake Release.
  - `install` / `uninstall`: copy to or remove `install/bin`.
  - `clean`: removes `cpp_solver/build` and `profiling`.
  - `run`: web server only.
  - `info`: prints metadata.
  - `test`: sets `core.hooksPath`, builds if needed, runs `test_cpp`.
  - `publish`: prints a line only.

  There is no `benchmark`, `init`, `debug` or `run ros` in `recipe.ps1` (`recipe.ps1:42-95`).
- **`./robot` comes first.** The bash script `./robot` is the primary interface (CLAUDE.md §1), and the CI workflows call `./robot`, not `recipe.ps1`. Only `propose.yaml:37` reads `$Code` from `recipe.ps1`.
- **Deviations.**
  - GitHub Actions replace `.gitea/` (commit `d133ffa`).
  - `.claude/settings.json` registers the hooks `session-start-stop.ps1`, `log.ps1` and `gate.ps1`, which are not in the repository; only `.claude/hooks/git/*` is tracked.
  - `.claude/hooks/git/commit-msg.ps1` and `pre-push.ps1` hard-code the commit types, the `wmp-` branch pattern and the override phrase instead of reading them from `recipe.ps1`.
  - Missing from the repository: `.pre-commit-config.yaml`, `SECURITY.md`, `CODE_OF_CONDUCT.md`, `CHANGELOG.md`, `docs/branching.md`, `docs/workflow.md`, `scripts/`.
  - `tools/wiki.py` copies only `docs/install.md` and `docs/manual.md` to `build/wiki/`.

## Related documents

- [../SPEC.md](../SPEC.md): software requirements specification reverse-engineered from the code
- [../README.md](../README.md): project README and `./robot` command table
- [install.md](install.md): installation guide
- [manual.md](manual.md): user manual
- [../CLAUDE.md](../CLAUDE.md): CLI, branch, commit and review rules
- [../CONTRIBUTING.md](../CONTRIBUTING.md): contribution steps
- [../src/yaskawa_workcell_description/meshes/README.md](../src/yaskawa_workcell_description/meshes/README.md): meshes directory note
- [../.github/ISSUES/1-b-axis-mesh-offset.md](../.github/ISSUES/1-b-axis-mesh-offset.md) and [../.github/PULL_REQUESTS/1-b-axis-mesh-offset-pr.md](../.github/PULL_REQUESTS/1-b-axis-mesh-offset-pr.md): issue #1 and its fix
- [../.claude/skills/cpp-optimization/SKILL.md](../.claude/skills/cpp-optimization/SKILL.md): C++ guidelines for the AI assistant
- [../LICENSE](../LICENSE): MIT license text

## About this document

Written on 2026-11-18 from commit `4961b01` (branch `docs/spec-and-docs`, from `origin/release`), by reading the project's files.

Commands run (all read-only):
- `git status -sb`, `git log`, `git ls-files`, `git diff --stat`, `git show --stat`, `git branch -a`, `git tag`, `git check-ignore -v .claude/.env`;
- `bash -n` on `robot`, `start_yaskawa_scene.sh` and `run_container.sh` (no syntax errors);
- a Python parse of every project `.py`, `.json`, `.xacro`, `.srdf`, `package.xml` and `config/*.yaml` file (all parsed);
- `grep` in CMake's `Modules/Compiler/GNU.cmake` for the Release flags.

Not run:
- any `./robot` verb, because each one creates `profiling/` in the tree;
- the CMake build, `test_cpp` and `benchmark_cpp` (no `g++` on the machine that wrote this);
- `server.py` and `tests/manual/serve.py`;
- Podman, `colcon` and `ros2 launch`;
- the GitHub workflows.
