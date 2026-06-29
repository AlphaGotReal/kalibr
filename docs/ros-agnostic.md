# ROS-Agnostic Components

This is the concrete list of components in the Kalibr repository that do
**not** have any runtime ROS dependency. They use `catkin` only as a build
system; their C++ source and Python module bindings link only against
Boost, Eigen, OpenCV, SuiteSparse, TBB, numpy, and similar non-ROS libraries.

These components can be reused as-is in a non-ROS context, in a different
build system (plain CMake, colcon, ament_cmake), or in a ROS2 workspace
(after the build-system migration described in
[`ros1-specific.md`](ros1-specific.md)).

> **Verification method.** For C++ packages, a grep for any of
> `roscpp`, `rospy`, `cv_bridge`, `rosbag`, `sensor_msgs`, `image_transport`,
> `std_msgs`, `message_generation`, `message_runtime`, `geometry_msgs`, `tf`,
> `nav_msgs` in `package.xml` and `CMakeLists.txt` files returns **no hits
> outside of the files listed in `ros1-specific.md`**. For Python, no file
> outside of those listed in `ros1-specific.md` imports `rosbag`, `rospy`,
> `rospkg`, `cv_bridge`, `sensor_msgs`, or any `ros*` package.

## 1. C++ libraries (all packages under `Schweizer-Messer/`, `aslam_optimizer/`, `aslam_nonparametric_estimation/`, `aslam_incremental_calibration/`, `aslam_cv/`, and the C++ side of `aslam_offline_calibration/`)

### 1.1 `Schweizer-Messer/` — generic utilities

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `sm_common` | Typed `Id`, hash IDs, numeric comparisons, assertions, string utilities, progress reporting, serialization macros | Boost |
| `sm_eigen` | `NumericalDiff`, `matrix_sqrt`, Eigen property-tree I/O, random matrices, Eigen serialization, traits | Eigen, `sm_common`, `sm_random` |
| `sm_kinematics` | Euler YPR/ZYX/ZXY, Euler-Rodriguez, quaternions, homogeneous points, rotation vectors, `Transformation`, `UncertainTransformation`, three-point methods, rotational kinematics | Eigen, `sm_boost`, `sm_common`, `sm_eigen`, `sm_random` |
| `sm_boost` | Thin Boost helpers | `sm_common`, Boost |
| `sm_logging` | Logger, Formatter, StdOutLogger | (none) |
| `sm_matrix_archive` | Binary archive format for Eigen matrices | Eigen, `sm_common` |
| `sm_property_tree` | Boost property-tree I/O wrappers | Boost, `sm_common` |
| `sm_opencv` | OpenCV interop helpers (header-only) | OpenCV, `sm_common` |
| `sm_python` | Boost.Python utility headers (stl_converters, Id pickling, register_ptr) | Eigen, `sm_common`, `numpy_eigen`, `python_module`, `sm_kinematics`, `sm_timing`, `sm_logging`, `sm_matrix_archive`, `sm_property_tree` |
| `sm_random` | Random number generation (header-only) | (none) |
| `sm_timing` | `Timer`, `TimestampCorrector`, `NsecTimeUtilities` | `sm_common`, `sm_random` |
| `numpy_eigen` | Auto-generated numpy↔Eigen type converters (dynamic + fixed-size matrices, vectors). Generator script: `src/create_export_module.py` | Eigen, `python_module` |
| `python_module` | CMake macro `add_python_export_library()` (build-system only, no runtime) | numpy |

### 1.2 `aslam_optimizer/` — non-linear optimization backend

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `aslam_backend` | Design variables, error terms, Gauss-Newton / Levenberg-Marquardt / DogLeg trust-region policies, M-estimators, marginalization, linear-system solvers | `sparse_block_matrix`, `sm_boost`, `sm_random`, `sm_timing`, `sm_logging`, `sm_property_tree`, SuiteSparse, TBB |
| `aslam_backend_expressions` | Expression-tree wrappers for the backend (differentiable graphs over design variables) | `aslam_backend`, `sm_boost`, `sm_random`, `sm_kinematics`, Eigen, `sparse_block_matrix`, SuiteSparse, `sm_timing` |
| `aslam_backend_python` | Boost.Python bindings → `import aslam_backend` | `aslam_backend`, `aslam_backend_expressions`, `numpy_eigen`, `python_module`, `sparse_block_matrix`, `sm_common`, `sm_kinematics`, `sm_timing`, SuiteSparse |
| `sparse_block_matrix` | Block-sparse matrix + pluggable linear solvers (CHOLMOD, CSparse, dense, PCG, SPQR) | TBB, `sm_common`, `sm_eigen`, SuiteSparse, Eigen |

### 1.3 `aslam_nonparametric_estimation/` — B-splines & motion models

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `bsplines` | `BSpline`, `BSplinePose`, `DiffManifoldBSpline` (generic B-splines including rotation-aware pose splines) | `sm_common`, `sm_timing`, `sm_eigen`, `sm_kinematics`, `sparse_block_matrix`, SuiteSparse |
| `bsplines_python` | Python bindings → `import bsplines` | `bsplines`, `numpy_eigen`, `python_module`, `sparse_block_matrix`, `sm_common`, SuiteSparse, `sm_kinematics` |
| `aslam_splines` | B-spline design variables + error terms (`BSplineMotionError`, `QuadraticIntegralError`, `SimpleSplineError`) connecting splines to the optimizer | `aslam_backend`, `aslam_backend_expressions`, `bsplines`, `numpy_eigen`, `sparse_block_matrix`, SuiteSparse, `sm_common`, `sm_kinematics`, `sm_timing`, OpenCV |
| `aslam_splines_python` | Python bindings → `import aslam_splines` | `aslam_splines`, `bsplines_python`, `bsplines`, `numpy_eigen`, `python_module`, `sparse_block_matrix`, `sm_common`, SuiteSparse, `sm_kinematics`, `aslam_backend_expressions`, `aslam_backend`, `aslam_backend_python`, `sm_timing`, `aslam_cameras`, `aslam_time`, `sm_opencv`, `sm_property_tree`, `sm_logging`, OpenCV |

### 1.4 `aslam_incremental_calibration/` — incremental estimator

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `incremental_calibration` | C++ library for generic sensor calibration: data structures, geometry, statistics, base/algorithms layers, template utility library, exceptions. Used by Kalibr for multi-IMU calibration. LGPLv3, separate origin repo | `sm_eigen`, `aslam_backend`, SuiteSparse, TBB |
| `incremental_calibration_python` | Boost.Python bindings → `import incremental_calibration` | `incremental_calibration`, `numpy_eigen`, `python_module`, `aslam_backend` |

### 1.5 `aslam_cv/` — camera, frames, computer vision, Python bindings

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `aslam_time` | Time/duration abstraction (decouples from system clock) | Boost |
| `aslam_cameras` | Projections (`PinholeProjection`, `OmniProjection`, `ExtendedUnifiedProjection`, `DoubleSphereProjection`, `DepthProjection`), distortions (`NoDistortion`, `RadialTangentialDistortion`, `EquidistantDistortion`, `FovDistortion`), shutters (`GlobalShutter`, `RollingShutter`), geometry classes (`PinholeCameraGeometry`, `OmniCameraGeometry`, `SphericalCameraGeometry`, `DepthCameraGeometry`, `MaskedCameraGeometry`), grid calibration targets (`Checkerboard`, `Circlegrid`), detector, `Image`, `ImageMask`, `Keypoint`, `Frame`, `FrameBase`, `Landmark`, `Triangulation`, `BackProjection` | `sm_*` + `aslam_time` + OpenCV + `sm_random` |
| `aslam_cameras_april` | AprilGrid target implementation + C++-side Python bindings (`aslam_cameras_april`). `src/createTargetPDF.py` generates a printable AprilGrid PDF | `sm_python`, `aslam_cameras`, `ethz_apriltag2`, `numpy_eigen`, `sm_common`, `sm_logging`, `sm_boost`, `sm_eigen`, `python_module` |
| `aslam_cv_backend` | Wraps camera / target / multi-camera state into design variables and error terms for the optimizer; `NCameraSystemEstimation` is the multi-camera calibration driver | `sm_*` + `aslam_backend*` + `aslam_time` + `aslam_cameras` + OpenCV + SuiteSparse + `sparse_block_matrix` |
| `aslam_cv_error_terms` | Reusable CV error terms (multi-view reprojection, etc.) — header-only | `sm_*` + `aslam_time` + `aslam_cameras` + `aslam_backend*` + `sm_boost` + Eigen + `sm_timing` + `sparse_block_matrix` + SuiteSparse + OpenCV + `aslam_splines` |
| `aslam_cv_serialization` | Boost-serialization for cameras, frames, multi-frames; autogenerated code for cameras/frames | `aslam_cameras` + `aslam_time` + `sm_*` + OpenCV + `sm_random` + Eigen |
| `aslam_imgproc` | Undistortion + utilities like overlapping-FoV computation | `sm_*` + `aslam_time` + `aslam_cameras` + OpenCV + `numpy_eigen` |
| `aslam_cv_python` | Boost.Python bindings → `import aslam_cv` | `sm_*` + `aslam_cv_serialization` + `aslam_imgproc` + `aslam_cameras` + `aslam_time` + `python_module` + OpenCV |
| `aslam_cv_backend_python` | Boost.Python bindings → `import aslam_cv_backend` | everything in `aslam_cv/` + `aslam_backend*` + `aslam_splines` + `sm_*` + `python_module` + `numpy_eigen` + OpenCV + SuiteSparse + `sparse_block_matrix` |

### 1.6 `aslam_offline_calibration/` — C++ side of the user-facing tool

| Package | What you get | External (non-ROS) deps |
|---|---|---|
| `ethz_apriltag2` | Standalone C++ AprilTag-2 detector library. Demo binary `apriltags_demo` (linked against v4l2), Arduino sketch `arduino_tags/arduino_tags.ino` | Eigen, OpenCV |
| `kalibr` (C++ side) | The `kalibr_errorterms` library: `EuclideanError`, `GyroscopeError`, `AccelerometerError`, plus the matching Boost.Python module `kalibr_errorterms` | `aslam_cv_python`, `aslam_backend*`, `incremental_calibration_python`, `aslam_cameras_april`, `aslam_splines_python`, `numpy_eigen`, `python_module`, `sparse_block_matrix`, `sm_python`, `aslam_cv_backend_python` |

## 2. Python modules (no ROS imports)

| Module (Python import name) | Path | Notes |
|---|---|---|
| `sm` | `Schweizer-Messer/sm_python/python/sm/` | Includes `PlotCollection.py`, `plotCoordinateFrame.py`, `Progress.py`, `saveFigTight.py`, plus Boost.Python exports for logging, kinematics, time, transformations, matrix archive, etc. |
| `numpy_eigen` | `Schweizer-Messer/numpy_eigen/src/numpy_eigen/` | Auto-generated numpy↔Eigen converters |
| `aslam_backend` | `aslam_optimizer/aslam_backend_python/python/aslam_backend` | |
| `aslam_cv` | `aslam_cv/aslam_cv_python/python/aslam_cv` | |
| `aslam_cv_backend` | `aslam_cv/aslam_cv_backend_python/python/aslam_cv_backend` | |
| `aslam_cameras_april` | `aslam_cv/aslam_cameras_april/python/aslam_cameras_april` | |
| `aslam_splines` | `aslam_nonparametric_estimation/aslam_splines_python/python/aslam_splines` | |
| `bsplines` | `aslam_nonparametric_estimation/bsplines_python/python/bsplines` | |
| `incremental_calibration` | `aslam_incremental_calibration/incremental_calibration_python/python/incremental_calibration` | |
| `kalibr_errorterms` | `aslam_offline_calibration/kalibr/python/kalibr_errorterms` | C++ error terms `EuclideanError`, `GyroscopeError`, `AccelerometerError` |

### 2.1 Pure-Python submodules of `kalibr`

These are the Python packages under
`aslam_offline_calibration/kalibr/python/` that have no ROS imports
themselves:

| Module | Path | Notes |
|---|---|---|
| `kalibr_common` | `aslam_offline_calibration/kalibr/python/kalibr_common/` | `ConfigReader.py` and `TargetExtractor.py` are ROS-free. The I/O readers (`ImageDatasetReader.py`, `ImuDatasetReader.py`) are ROS1-specific and are listed in [`ros1-specific.md`](ros1-specific.md) |
| `kalibr_camera_calibration` | `aslam_offline_calibration/kalibr/python/kalibr_camera_calibration/` | `CameraCalibrator.py`, `MulticamGraph.py`, `CameraIntializers.py`, `ObsDb.py`, `CameraUtils.py` |
| `kalibr_imu_camera_calibration` | `aslam_offline_calibration/kalibr/python/kalibr_imu_camera_calibration/` | `IccCalibrator.py`, `IccSensors.py`, `IccUtil.py`, `IccPlots.py` |
| `kalibr_rs_camera_calibration` | `aslam_offline_calibration/kalibr/python/kalibr_rs_camera_calibration/` | `RsCalibrator.py`, `RsPlot.py`, `ReprojectionErrorKnotSequenceUpdateStrategy.py` |

### 2.2 Top-level user scripts that are themselves ROS-free

These scripts don't import any ROS modules directly. The two
calibration entry points (`kalibr_calibrate_imu_camera`,
`kalibr_bagextractor`) use `kalibr_common` and therefore are
**transitively** ROS1-coupled through the bag I/O layer; replace
that layer and they become ROS-free too.

| Script | Path | ROS-free? |
|---|---|---|
| `kalibr_create_target_pdf` | `aslam_offline_calibration/kalibr/python/kalibr_create_target_pdf` | Yes (uses PyX, no ROS) |
| `kalibr_visualize_calibration` | `aslam_offline_calibration/kalibr/python/kalibr_visualize_calibration` | Yes (uses matplotlib, no ROS) |
| `kalibr_visualize_distortion` | `aslam_offline_calibration/kalibr/python/kalibr_visualize_distortion` | Yes (uses matplotlib, no ROS) |
| `kalibr_calibrate_imu_camera` | `aslam_offline_calibration/kalibr/python/kalibr_calibrate_imu_camera` | Direct imports: no ROS. Transitive: yes, via `kalibr_common` |
| `kalibr_bagextractor` | `aslam_offline_calibration/kalibr/python/kalibr_bagextractor` | Direct imports: no ROS. Transitive: yes, via `kalibr_common` |
| `exporters/kalibr_maplab_config` | `aslam_offline_calibration/kalibr/python/exporters/kalibr_maplab_config` | Yes (no ROS) |

## 3. Build helpers (catkin-only, but no runtime ROS)

These CMake-side helpers are not C++/Python source, but they assume the
catkin build system. They are ROS-agnostic in terms of *runtime behaviour* —
you can keep them as is if you stay on catkin, or you can port their
functionality to `ament_cmake` / plain CMake.

| Component | Path | Purpose |
|---|---|---|
| `catkin_simple` | `catkin_simple/` | CMake macro layer: `catkin_simple()`, `cs_add_library`, `cs_add_executable`, `cs_install`, `cs_install_scripts`, `cs_export` |
| `opencv2_catkin` | `opencv2_catkin/` | OpenCV find-module wrapper exposed as a catkin package |
| `python_module` (CMake macros) | `Schweizer-Messer/python_module/cmake/` | Provides `add_python_export_library()` used by every Boost.Python binding package |
| `numpy_eigen` (CMake macros) | `Schweizer-Messer/numpy_eigen/cmake/` | Autogen script `create_export_module.py` + CMake glue for generating numpy↔Eigen converters |
| `sparse_block_matrix` (CMake macros) | `aslam_optimizer/sparse_block_matrix/cmake/` | CMake helpers for SuiteSparse-based solvers |
| `sm_common` / `sm_eigen` / `sm_kinematics` / `sm_matrix_archive` (CMake macros) | under each `cmake/` subdir | Find-module / config glue for the corresponding library |

## 4. Summary

- **The entire C++ codebase** is ROS-agnostic in terms of runtime API. The
  only ROS touchpoint in the C++ side is the use of `catkin` (and a few
  catkin-only CMake macros) as the build system.
- **The Python math/optimization layer** is ROS-agnostic. It depends only
  on `sm`, `numpy_eigen`, the `aslam_*` modules, and standard scientific
  Python (numpy, scipy, matplotlib, PyX, optionally wxPython for the
  PlotCollection GUI).
- **The Kalibr Python tools** are ROS-agnostic *except* for the
  bag/topic I/O and the `rospkg`-based exporters. See
  [`ros1-specific.md`](ros1-specific.md) for the file list and a
  porting checklist.
