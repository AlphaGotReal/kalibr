# Kalibr — Repository Architecture

This document maps the Kalibr repository: what each component does, where the
libraries and binaries live, and how the packages depend on each other. For the
ROS1-specific vs ROS-agnostic split, see:

- [`ros1-specific.md`](ros1-specific.md) — files and modules that depend on ROS1
- [`ros-agnostic.md`](ros-agnostic.md) — C++ libraries and Python modules that can be reused as-is

## 1. Repository layout

```
kalibr/
├── aslam_cv/                      Computer-vision + camera-model + Python bindings
├── aslam_offline_calibration/     The user-facing "kalibr" package + apriltag2
├── aslam_incremental_calibration/ Jerome Maye's incremental estimation engine
├── aslam_nonparametric_estimation/  B-splines + spline-based motion estimation
├── aslam_optimizer/               Non-linear optimization backend (aslam_backend)
├── Schweizer-Messer/              sm_* generic C++/Python utility libraries
├── catkin_simple/                 CMake convenience macros wrapping catkin
├── opencv2_catkin/                Find-module wrapper for system OpenCV
├── Dockerfile_ros1_16_04 / _18_04 / _20_04   ROS1 build environments
├── .github/workflows/             CI: build the Docker images
├── docs/                          This documentation
└── README.md / LICENSE            Top-level docs
```

Kalibr solves four calibration problems:

1. **Multi-camera calibration** — intrinsic + extrinsic of camera-systems with
   non-globally shared overlapping FoVs.
2. **Visual-inertial calibration (CAM-IMU)** — spatial + temporal calibration of
   an IMU w.r.t. a camera system, plus IMU intrinsic parameters.
3. **Multi-inertial calibration (IMU-IMU)** — spatial + temporal calibration of
   an IMU w.r.t. a base inertial sensor, plus IMU intrinsic parameters
   (requires one aiding camera).
4. **Rolling-shutter camera calibration** — full intrinsic calibration
   (projection, distortion, shutter parameters) of rolling-shutter cameras.

## 2. Per-component responsibilities

### 2.1 `Schweizer-Messer/` — Generic utilities (sm_*)

Lowest layer. Pure C++ / Boost.Python. Uses only `catkin` as the build system
plus Boost, Eigen, OpenCV, numpy. See [ros-agnostic.md](ros-agnostic.md) for the
detailed list.

| Package | Headers (`include/sm/...`) | Responsibility |
|---|---|---|
| `sm_common` | `sm/aligned_allocation.h`, `Id.hpp`, `hash_id.hpp`, `maths.hpp`, `numerical_comparisons.h`, `round.hpp`, `serialization_macros.hpp`, `string_routines.hpp`, `assert_macros.hpp`, `typetraits.h`, `source_file_pos.h`, `progress_info.hpp` | Generic helpers: typed IDs, hash IDs, numeric comparisons, assertions, string utilities, progress reporting |
| `sm_eigen` | `sm/eigen/*.hpp` | `NumericalDiff`, `matrix_sqrt`, Eigen property-tree I/O, random matrices, serialization, traits |
| `sm_kinematics` | `sm/kinematics/*.h*` | Lie-algebra rotation representations: Euler YPR/ZYX/ZXY, Euler-Rodriguez, quaternions, homogeneous points, rotation vectors, `Transformation`, `UncertainTransformation`, three-point methods, rotational kinematics |
| `sm_boost` | `sm/*`, `boost/*` | Thin Boost helpers used elsewhere |
| `sm_logging` | `sm/*` (Logger, Formatter, StdOutLogger, …) | Lightweight logging framework (used by all other libs) |
| `sm_matrix_archive` | `sm/MatrixArchive.hpp` | Binary archive format for Eigen matrices |
| `sm_property_tree` | `sm/BoostPropertyTree*.hpp` | Boost property-tree I/O wrappers |
| `sm_opencv` | (header-only) | OpenCV interop helpers |
| `sm_python` | `sm/python/*.hpp` | Boost.Python utility headers (stl_converters, Id pickling, register_ptr) |
| `sm_random` | (header-only) | Random number generation |
| `sm_timing` | `sm/timing/Timer.hpp`, `TimestampCorrector.hpp`, `NsecTimeUtilities.hpp` | High-resolution timing + time-stamp correction |
| `numpy_eigen` | autogen Boost.Python module | Auto-generated numpy↔Eigen type converters (dynamic + fixed-size matrices, vectors). `src/autogen_files.cmake`, `src/autogen_test_files.cmake`, `src/create_export_module.py` |
| `python_module` | (CMake macro only) | Provides the `add_python_export_library()` CMake macro used throughout the project to wrap C++ into a Python module |

### 2.2 `aslam_optimizer/` — Non-linear optimization backend

| Package | Source location | Responsibility |
|---|---|---|
| `aslam_backend` | `src/`: `Optimizer2.cpp`, `OptimizationProblem*.cpp`, `ErrorTerm*.cpp`, `MEstimatorPolicies.cpp`, `Marginalizer.cpp`, `CompressedColumnMatrix.cpp`, `JacobianContainer.cpp`, `DesignVariable*.cpp`, `LinearSolver*`, … | Core optimization engine: design variables, error terms, Gauss-Newton / Levenberg-Marquardt / DogLeg trust-region policies, M-estimators, marginalization prior, linear-system solvers |
| `aslam_backend_expressions` | `src/`: `EuclideanExpression.cpp`, `RotationExpression.cpp`, `HomogeneousExpression.cpp`, `TransformationExpression.cpp`, `ScalarExpression.cpp`, `MatrixExpression.cpp`, `ErrorTermEuclidean.cpp`, `ErrorTermTransformation.cpp`, … | Expression-tree wrappers for the backend (build differentiable graphs over design variables) |
| `aslam_backend_python` | `src/*.cpp` (Backend.cpp, OptimizationProblem.cpp, Optimizer.cpp, Descriptors.cpp, …) + `python/aslam_backend` | Boost.Python bindings for the backend, accessible as `import aslam_backend` |
| `sparse_block_matrix` | `include/sparse_block_matrix/*.h`, `src/sparse_block_matrix/*.cpp`, `src/solver_*.cpp` (cholmod/csparse/dense/pcg/spqr) | Block-sparse matrix + pluggable linear solvers (CHOLMOD, CSparse, dense, PCG, SPQR). Backbone of the optimizer |

### 2.3 `aslam_nonparametric_estimation/` — B-splines & motion models

| Package | Responsibility |
|---|---|
| `bsplines` (`include/bsplines/BSpline.hpp`, `BSplinePose.hpp`; `src/BSpline.cpp`, `BSplinePose.cpp`, `DiffManifoldBSpline.cpp`) | Generic B-spline implementation, including `BSplinePose` (rotation-aware) and `DiffManifoldBSpline` (used for pose splines on manifold) |
| `bsplines_python` | Python bindings for `bsplines` → `import bsplines` |
| `aslam_splines` (`include/aslam/splines/*.h*`, `include/aslam/backend/*.h*`; `src/BSplineExpressions.cpp`, `BSplinePoseDesignVariable.cpp`, `EuclideanBSplineDesignVariable.cpp`) | B-spline **design variables** + error terms (`BSplineMotionError`, `QuadraticIntegralError`, `SimpleSplineError`) that connect splines to the optimization backend |
| `aslam_splines_python` (`src/*.cpp`, `python/aslam_splines`) | Python bindings → `import aslam_splines` |

### 2.4 `aslam_incremental_calibration/` — Incremental estimator (Jerome Maye)

| Package | Responsibility |
|---|---|
| `incremental_calibration` (`include/aslam/calibration/{algorithms,base,core,data-structures,exceptions,functions,geometry,statistics,tpl,utils}`, `src/...`) | C++ library for calibrating robot sensors with generic algorithms: data structures, geometry, statistics, base/algorithms layers, template utility library, exceptions. Used by Kalibr for multi-IMU calibration. (License: LGPLv3, separate origin repo) |
| `incremental_calibration_python` (`src/IncrementalEstimator.cpp`, `LinearSolver.cpp`, `OptimizationProblem.cpp`, `VisionDataAssociation.cpp`, `module.cpp`) | Boost.Python bindings → `import incremental_calibration` |

### 2.5 `aslam_cv/` — Camera, frames, computer vision, Python bindings

| Package | Responsibility |
|---|---|
| `aslam_time` (`include/aslam/time/...`, `src/duration.cpp`, `src/time.cpp`) | Time/duration abstraction (decouples from system clock) |
| `aslam_cameras` (`include/aslam/cameras/*.hpp`, `src/*.cpp`) | Camera geometry: projections (`PinholeProjection`, `OmniProjection`, `ExtendedUnifiedProjection`, `DoubleSphereProjection`, `DepthProjection`), distortions (`NoDistortion`, `RadialTangentialDistortion`, `EquidistantDistortion`, `FovDistortion`), shutters (`GlobalShutter`, `RollingShutter`), geometry classes (`PinholeCameraGeometry`, `OmniCameraGeometry`, `SphericalCameraGeometry`, `DepthCameraGeometry`, `MaskedCameraGeometry`), grid calibration targets (`Checkerboard`, `Circlegrid`), detector, `Image`, `ImageMask`, `Keypoint`, `Frame`, `FrameBase`, `Landmark`, `Triangulation`, `BackProjection` |
| `aslam_cameras_april` (`include/aslam/cameras/GridCalibrationTargetAprilgrid.hpp`, `src/GridCalibrationTargetAprilgrid.cpp`, `src/module.cpp`, `src/createTargetPDF.py`, `python/aslam_cameras_april`) | AprilGrid calibration target implementation + C++-side Python bindings (`aslam_cameras_april`). `createTargetPDF.py` generates a printable AprilGrid PDF |
| `aslam_cv_backend` (`include/aslam/{CameraGeometryDesignVariableContainer.hpp,GridCalibrationTargetDesignVariableContainer.hpp,NCameraSystemDesignVariableContainer.hpp,NCameraSystemEstimation.hpp}`, `src/*.cpp`) | Wraps camera / target / multi-camera state into design variables and error terms for the optimizer. `NCameraSystemEstimation` is the multi-camera calibration driver |
| `aslam_cv_error_terms` (header-only under `include/aslam/cv_error_terms/`) | Reusable CV error terms (multi-view reprojection, etc.) |
| `aslam_cv_serialization` (`include/aslam/serialization/*.h*`, `src/*.cpp`, `autogen_*.cmake`, `gen_files.py`) | Boost-serialization for cameras, frames, multi-frames; autogenerated code for cameras/frames |
| `aslam_imgproc` (`include/aslam/imgproc/*.h*`, `src/UndistorterBase.cpp`, `src/calculateOverlappingFov.cpp`) | Undistortion + utilities like overlapping-FoV computation |
| `aslam_cv_python` (`src/*.cpp`, `python/aslam_cv`) | Boost.Python bindings → `import aslam_cv` |
| `aslam_cv_backend_python` (`src/*.cpp`, `python/aslam_cv_backend`) | Boost.Python bindings → `import aslam_cv_backend` |

### 2.6 `aslam_offline_calibration/` — The user-facing **kalibr** tool

This is the package that produces the `kalibr_*` binaries/scripts.

| Package | Responsibility |
|---|---|
| `ethz_apriltag2` (`include/apriltags/*.h`, `src/*.cc`, `src/example/{apriltags_demo.cpp,imu.cpp,Serial.*,arduino_tags/arduino_tags.ino}`) | Standalone C++ AprilTag-2 detector library (no ROS). The example binary `apriltags_demo` and the Arduino sketch are demos. The Kalibr apriltag target detector consumes this lib via `aslam_cameras_april` |
| `kalibr` | The user-facing tool (see below) |

#### `kalibr` package internals

- **C++ side** (`aslam_offline_calibration/kalibr/`):
  - `CMakeLists.txt` — declares the `kalibr` catkin package, builds a small
    error-term library and Boost.Python module.
  - `include/kalibr_errorterms/` — headers:
    - `EuclideanError.hpp` — generic 3-D Euclidean error term
    - `GyroscopeError.hpp` — gyroscope measurement error term
    - `AccelerometerError.hpp` — accelerometer measurement error term
  - `src/`:
    - `EuclideanError.cpp` — implements generic Euclidean error
    - `GyroscopeError.cpp` — implements gyro error (used by CAM-IMU)
    - `AccelerometerError.cpp` — implements accelerometer error (used by CAM-IMU)
    - `module.cpp` — Boost.Python export → `import kalibr_errorterms`

- **Python side** (`aslam_offline_calibration/kalibr/python/`):
  - `kalibr_common/` — shared utilities:
    - `ConfigReader.py` — YAML config parsing
    - `ImageDatasetReader.py` — reads camera messages from a ROS bag
    - `ImuDatasetReader.py` — reads IMU messages from a ROS bag
    - `TargetExtractor.py` — multi-process target (AprilGrid/Checkerboard/Circlegrid) extraction from images
  - `kalibr_camera_calibration/`:
    - `CameraCalibrator.py` — multi-camera calibration solver
    - `MulticamGraph.py` — connectivity graph for multi-cam systems
    - `CameraIntializers.py` — initialisation of intrinsics from detections
    - `ObsDb.py` — observation database (corners × views × cameras)
    - `CameraUtils.py` — helpers
  - `kalibr_imu_camera_calibration/`:
    - `IccCalibrator.py` — IMU-camera calibration (batch + continuous-time spline)
    - `IccSensors.py` — IMU model: noise density, bias, g-sensitivity, cross-axis, time offset
    - `IccUtil.py` — YAML config writing, report HTML/PDF generation
    - `IccPlots.py` — matplotlib plots
  - `kalibr_rs_camera_calibration/`:
    - `RsCalibrator.py` — rolling-shutter camera calibrator
    - `RsPlot.py` — rolling-shutter-specific plots
    - `ReprojectionErrorKnotSequenceUpdateStrategy.py`
  - `exporters/`:
    - `kalibr_okvis_config` — emit OKVIS config
    - `kalibr_rovio_config` — emit ROVIO config
    - `kalibr_msf_config` — emit ethz-asl MSF config
    - `kalibr_maplab_config` — emit maplab config
    - `auxiliary_files/` — header/footer text fragments for the above exporters
  - Top-level scripts installed as `kalibr_*` commands (declared in `CMakeLists.txt`):
    - `kalibr_bagcreater` — synthesises a ROS bag from CSV/folder input
    - `kalibr_bagextractor` — extracts raw data from a bag
    - `kalibr_camera_focus` — online tool to focus a camera
    - `kalibr_camera_validator` — live re-projection visualisation
    - `kalibr_calibrate_cameras` — multi-camera calibration entry point
    - `kalibr_calibrate_imu_camera` — IMU-camera calibration entry point
    - `kalibr_calibrate_rs_cameras` — rolling-shutter camera calibration entry point
    - `kalibr_create_target_pdf` — generate printable calibration target
    - `kalibr_visualize_calibration` — visualise an existing calibration report
    - `kalibr_visualize_distortion` — visualise distortion models
  - `test/`: `test_main.cpp`, `TestErrorTerms.cpp` — gtest for the C++ error-term library
  - `setup.py` — Python `catkin_python_setup()` glue

### 2.7 Build-system / packaging utilities

| Component | Responsibility |
|---|---|
| `catkin_simple/` (`cmake/`, `CMakeLists.txt`, `test/scenarios/...`) | CMake macro layer that auto-derives `find_package(catkin COMPONENTS ...)` from `package.xml` and provides `cs_add_library` / `cs_add_executable` / `cs_install` / `cs_export`. Reduces boilerplate in `CMakeLists.txt`. Vendored copy. Inherently ROS1/catkin |
| `opencv2_catkin/` (`cmake/`, `CMakeLists.txt`, `README.md`) | Tiny wrapper that adds an `opencv2_catkin`-named indirection around the system OpenCV. Used by other catkin packages to bring in system OpenCV |

### 2.8 Top-level infra

- `Dockerfile_ros1_16_04` (`FROM osrf/ros:kinetic-desktop-full`)
- `Dockerfile_ros1_18_04` (`FROM osrf/ros:melodic-desktop-full`)
- `Dockerfile_ros1_20_04` (`FROM osrf/ros:noetic-desktop-full`)
  - All three: install system deps (`libeigen3-dev`, `libboost-all-dev`,
    `libsuitesparse-dev`, `libopencv-dev`, `libtbb-dev`,
    `python3-catkin-tools`, `python3-scipy`, `python3-matplotlib`,
    `python3-wxgtk4.0`, `python3-tk`, `python3-igraph`, `python3-pyx`,
    `doxygen`, …), `catkin init`, `catkin config --extend /opt/ros/<distro>`,
    `catkin build`.
- `.github/workflows/docker_1604_build.yaml`, `docker_1804_build.yaml`,
  `docker_2004_build.yaml` — CI: build each Docker image.
- `.github/workflows/industrial_ci_action.yml.disable` — disabled
  `industrial_ci` action (not used in CI).
- `README.md` — introduction and references.
- `LICENSE` — BSD.
- `.gitignore`, `.github/`.

## 3. Library & binary locations

| Kind | Path |
|---|---|
| C++ libraries (`lib*.so`) | built under each package's `src/`, declared in their `CMakeLists.txt` (e.g. `aslam_optimizer/aslam_backend`, `aslam_cv/aslam_cameras`, `aslam_offline_calibration/ethz_apriltag2/libethz_apriltag2.so`, `aslam_offline_calibration/kalibr/libkalibr_errorterms.so`) |
| C++ Python module libs | e.g. `aslam_optimizer/aslam_backend_python/src`, `aslam_cv/aslam_cv_python/src`, `aslam_cv/aslam_cv_backend_python/src`, `aslam_nonparametric_estimation/aslam_splines_python/src`, `aslam_incremental_calibration/incremental_calibration_python/src`, `Schweizer-Messer/sm_python/src`, `Schweizer-Messer/numpy_eigen/src` |
| Standalone C++ executables | `aslam_offline_calibration/ethz_apriltag2/src/example/apriltags_demo.cpp` → `apriltags_demo` (linked against v4l2). All other user-facing tools are Python |
| Python user binaries (`kalibr_*`) | `aslam_offline_calibration/kalibr/python/kalibr_{bagcreater,bagextractor,calibrate_cameras,calibrate_imu_camera,calibrate_rs_cameras,camera_focus,camera_validator,create_target_pdf,visualize_calibration,visualize_distortion}` (no extension; declared executable in `CMakeLists.txt`) |
| Python package modules | `aslam_cv` (in `aslam_cv/aslam_cv_python/python`), `aslam_backend` (in `aslam_optimizer/aslam_backend_python/python`), `aslam_cv_backend` (in `aslam_cv/aslam_cv_backend_python/python`), `aslam_cameras_april` (in `aslam_cv/aslam_cameras_april/python`), `aslam_splines` (in `aslam_nonparametric_estimation/aslam_splines_python/python`), `bsplines` (in `aslam_nonparametric_estimation/bsplines_python/python`), `incremental_calibration` (in `aslam_incremental_calibration/incremental_calibration_python/python`), `sm` (in `Schweizer-Messer/sm_python/python`), `numpy_eigen` (in `Schweizer-Messer/numpy_eigen/src/numpy_eigen`), `kalibr_errorterms` (in `aslam_offline_calibration/kalibr/python/kalibr_errorterms`), `kalibr_common`, `kalibr_camera_calibration`, `kalibr_imu_camera_calibration`, `kalibr_rs_camera_calibration` (under `aslam_offline_calibration/kalibr/python/`) |
| Generated Python bindings | `Schweizer-Messer/numpy_eigen/src/autogen_module/*.cpp` |
| Test binaries | per-package `test/` folders, added with `catkin_add_gtest` (e.g. `aslam_cameras/test`, `aslam_offline_calibration/kalibr/test/TestErrorTerms.cpp`, `aslam_optimizer/aslam_backend/test`) |
| C++ headers (public API) | every package's `include/` (e.g. `aslam_cameras/include/aslam/cameras/*.hpp`, `aslam_backend/include/aslam/backend/*.h*`, `Schweizer-Messer/sm_*/include/sm/...`) |
| CMake macros | `Schweizer-Messer/python_module/cmake/`, `Schweizer-Messer/numpy_eigen/cmake/`, `Schweizer-Messer/sm_common/cmake/`, `Schweizer-Messer/sm_eigen/cmake/`, `Schweizer-Messer/sm_kinematics/cmake/`, `Schweizer-Messer/sm_matrix_archive/cmake/`, `opencv2_catkin/cmake/`, `catkin_simple/cmake/`, `aslam_optimizer/sparse_block_matrix/cmake/` |

## 4. Dependency graph (packages)

```
                              ┌────────────────────────────────────┐
                              │ Schweizer-Messer (utility layer)   │
                              │                                    │
                              │ sm_common, sm_eigen, sm_kinematics, │
                              │ sm_boost, sm_logging, sm_timing,   │
                              │ sm_random, sm_matrix_archive,      │
                              │ sm_property_tree, sm_opencv,       │
                              │ sm_python, numpy_eigen,            │
                              │ python_module                      │
                              └──────────────┬─────────────────────┘
                                             │
              ┌──────────────────────────────┼──────────────────────────────┐
              │                              │                              │
   ┌──────────▼──────────┐        ┌───────────▼───────────┐       ┌──────────▼─────────┐
   │ aslam_optimizer     │        │ aslam_nonparametric_  │       │ aslam_cv           │
   │  aslam_backend      │        │  bsplines             │       │  aslam_time        │
   │  aslam_backend_     │        │  bsplines_python      │       │  aslam_cameras     │
   │   expressions       │        │  aslam_splines        │       │  aslam_cameras_    │
   │  aslam_backend_     │        │  aslam_splines_       │       │   april            │
   │   python            │        │   python              │       │  aslam_cv_backend  │
   │  sparse_block_      │        │                       │       │  aslam_cv_error_   │
   │   matrix            │        │                       │       │   terms            │
   └─────────┬───────────┘        └─────────┬─────────────┘       │  aslam_cv_seria-   │
             │                              │                     │   lization        │
             │                              │                     │  aslam_imgproc     │
             │                              │                     │  aslam_cv_python   │
             │                              │                     │  aslam_cv_backend_ │
             │                              │                     │   python           │
             │                              │                     └──────────┬─────────┘
             │                              │                                │
             └──────────────┬───────────────┴────────────────────────────────┘
                            │
                ┌───────────▼────────────┐
                │ aslam_incremental_     │
                │  calibration           │
                │  incremental_calibration
                │  incremental_calibration_python
                └────────────┬───────────┘
                             │
                ┌────────────▼───────────┐         ┌─────────────────────────┐
                │ aslam_offline_         │         │ 3rd-party / system      │
                │  calibration           │         │  Eigen, Boost, OpenCV,   │
                │  ethz_apriltag2        │         │  SuiteSparse (CHOLMOD,  │
                │  kalibr                │         │  CSparse, SPQR), TBB,   │
                │   (errorterms lib +    │         │  Python3 + numpy/scipy/  │
                │    Python module +     │         │  matplotlib/pyx/wx      │
                │    user scripts)       │         │                         │
                └────────────────────────┘         └─────────────────────────┘
```

Selected transitive references:

- `aslam_cameras` → `sm_*` + `aslam_time` + `opencv2_catkin`
- `aslam_cameras_april` → `aslam_cameras` + `ethz_apriltag2` + `sm_python` + `numpy_eigen` + `python_module`
- `aslam_cv_backend` → `aslam_cameras` + `aslam_backend` + `aslam_backend_expressions` + `aslam_time` + `sparse_block_matrix` + `suitesparse`
- `aslam_cv_python` → `aslam_cameras` + `aslam_cv_serialization` + `aslam_imgproc` + `aslam_time` + `numpy_eigen` + `python_module`
- `aslam_cv_backend_python` → everything in `aslam_cv/` + `aslam_backend*` + `aslam_splines`
- `aslam_splines` → `aslam_backend*` + `bsplines` + `numpy_eigen` + `sparse_block_matrix` + `sm_common` + `sm_kinematics` + `sm_timing` + `opencv2_catkin` + `suitesparse`
- `incremental_calibration` → `aslam_backend` + `sm_eigen` + `suitesparse` + `tbb`
- `incremental_calibration_python` → `incremental_calibration` + `aslam_backend` + `numpy_eigen` + `python_module`
- `kalibr` → `aslam_cv_python` + `aslam_backend*` + `incremental_calibration_python` + `aslam_cameras_april` + `aslam_splines_python` + `numpy_eigen` + `python_module` + `sparse_block_matrix` + `sm_python` + `aslam_cv_backend_python`

## 5. How to navigate by task

- "I want to change a camera model" → `aslam_cv/aslam_cameras/` (projections,
  distortions, shutters under `include/aslam/cameras/`).
- "I want to change the optimization backend" → `aslam_optimizer/aslam_backend/`
  and `aslam_optimizer/aslam_backend_expressions/`; linear solvers live in
  `aslam_optimizer/sparse_block_matrix/`.
- "I want to add a new B-spline motion term" → `aslam_nonparametric_estimation/aslam_splines/`.
- "I want to add a new error term" → `aslam_offline_calibration/kalibr/include/kalibr_errorterms/`
  and `src/`.
- "I want to change ROS-bag I/O" → `aslam_offline_calibration/kalibr/python/kalibr_common/ImageDatasetReader.py`
  and `ImuDatasetReader.py`. See [ros1-specific.md](ros1-specific.md).
- "I want to add a new exporter" → `aslam_offline_calibration/kalibr/python/exporters/`.
- "I want to add a new user script" → drop a Python file in
  `aslam_offline_calibration/kalibr/python/` and list it in that package's
  `CMakeLists.txt` under `catkin_install_python(PROGRAMS …)`.
- "I want to port this to ROS2" → start from [ros1-specific.md](ros1-specific.md).
