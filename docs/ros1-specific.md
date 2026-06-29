# ROS1-Specific Files

This is the concrete list of files / modules that have **runtime** ROS1
dependencies (`rosbag`, `rospy`, `cv_bridge`, `rospkg`, `sensor_msgs`, …). To
port Kalibr to ROS2 (or to run it without any ROS), these are the files you
need to modify, replace, or re-implement.

The high-level pattern:

- **I/O boundary** — only the data ingest from ROS bags and the online ROS
  topics are ROS1-coupled.
- **Math / optimization / camera-geometry layer** — entirely ROS-agnostic, see
  [`ros-agnostic.md`](ros-agnostic.md).
- **Build system** — every `package.xml` uses `catkin` and a few
  catkin-only macros; if you switch to `colcon`/`ament_cmake` you'll need to
  rewrite the `CMakeLists.txt`s, but no C++ source needs to change.

## 1. Python files with direct ROS1 imports

### 1.1 ROS-bag I/O (the central porting target)

| File | ROS1 imports | Notes |
|---|---|---|
| `aslam_offline_calibration/kalibr/python/kalibr_common/ImageDatasetReader.py` | `rosbag`, `cv_bridge`, `sensor_msgs` | Reads camera messages (`sensor_msgs/Image`, `sensor_msgs/CompressedImage`) from a bag and yields OpenCV images. This is the single file used by `kalibr_calibrate_cameras`, `kalibr_calibrate_rs_cameras`, `kalibr_bagextractor`, `TargetExtractor.py`, and indirectly by `kalibr_calibrate_imu_camera` (for camera timestamps). **Replace with a ROS2 `rclpy` + `sensor_msgs/msg/Image` reader, or a generic bag reader (e.g. `rosbags`) for offline use** |
| `aslam_offline_calibration/kalibr/python/kalibr_common/ImuDatasetReader.py` | `rosbag` | Reads IMU messages from a bag. **Replace with ROS2 reader or generic bag reader** |

### 1.2 Online / live ROS scripts

| File | ROS1 imports | Notes |
|---|---|---|
| `aslam_offline_calibration/kalibr/python/kalibr_bagcreater` | `rosbag`, `rospy`, `sensor_msgs.msg.{Image, Imu}` | Synthesises a ROS bag from CSV/folder input. Port to ROS2 or drop ROS entirely (write `mcap` / `rosbags` / `sqlite3` directly) |
| `aslam_offline_calibration/kalibr/python/kalibr_camera_focus` | `rospy`, `sensor_msgs.msg.{Image, CompressedImage}`, `cv_bridge`, `message_filters` | Live topic subscriber to focus a camera. ROS2 port needs `rclpy` + `sensor_msgs/msg/Image` |
| `aslam_offline_calibration/kalibr/python/kalibr_camera_validator` | `rospy`, `std_msgs.msg.String`, `sensor_msgs.msg.{Image, CompressedImage}`, `cv_bridge`, `message_filters` | Live re-projection visualisation. ROS2 port needs `rclpy` + `sensor_msgs/msg/Image` |

### 1.3 Top-level entry scripts (transitive ROS1 dependency)

These scripts do not directly import ROS modules but they delegate I/O to
`kalibr_common/{Image,Imu}DatasetReader.py`, so they are ROS1-coupled at
runtime through the I/O layer:

| File | Notes |
|---|---|
| `aslam_offline_calibration/kalibr/python/kalibr_calibrate_cameras` | Direct imports: `rosbag`, `cv_bridge` (the file itself uses them; main I/O is via `kalibr_common`) |
| `aslam_offline_calibration/kalibr/python/kalibr_calibrate_rs_cameras` | Direct imports: `rosbag`, `cv_bridge` |
| `aslam_offline_calibration/kalibr/python/kalibr_calibrate_imu_camera` | No direct ROS imports, but uses `kalibr_common` (and therefore `rosbag`/`cv_bridge`) |
| `aslam_offline_calibration/kalibr/python/kalibr_bagextractor` | No direct ROS imports, but uses `kalibr_common` |

### 1.4 Exporters that use `rospkg` to resolve package paths

| File | ROS1 imports | Notes |
|---|---|---|
| `aslam_offline_calibration/kalibr/python/exporters/kalibr_okvis_config` | `rospkg` | Looks up the OKVIS package path. Replace with a hard-coded path or with `ament_index_python` on ROS2 |
| `aslam_offline_calibration/kalibr/python/exporters/kalibr_rovio_config` | `rospkg` | Looks up the ROVIO package path. Same as above |
| `aslam_offline_calibration/kalibr/python/exporters/kalibr_msf_config` | `rospkg` | Looks up the ethz-asl MSF package path. Same as above |

`aslam_offline_calibration/kalibr/python/exporters/kalibr_maplab_config` does
**not** use `rospkg` — it only writes YAML files.

## 2. Build system & packaging (catkin = ROS1)

The following are not runtime ROS dependencies but they are part of the ROS1
build infrastructure and must be re-targeted if you want a non-ROS1 build:

- **Every `package.xml`** uses `<buildtool_depend>catkin</buildtool_depend>`.
  To build with `colcon` / `ament_cmake`, convert these to `<buildtool_depend>ament_cmake</buildtool_depend>` (or drop them if moving to plain CMake).
- **`catkin_simple/`** — vendored CMake macro library that wraps catkin.
  Replace usages (`find_package(catkin_simple REQUIRED)`,
  `catkin_simple()`, `cs_add_library`, `cs_add_executable`, `cs_install`,
  `cs_install_scripts`, `cs_export`) with direct `ament_cmake` / `catkin`
  calls, or port to plain CMake.
- **`opencv2_catkin/`** — vendored OpenCV find-module wrapper. Replace with
  `find_package(OpenCV REQUIRED)` directly, or use the ROS2 `cv_bridge` /
  `vision_opencv` package.
- **`python_module/`** — provides `add_python_export_library()`. Used by
  every Python-binding package:
  - `aslam_cv/aslam_cameras_april/CMakeLists.txt`
  - `aslam_cv/aslam_cv_backend_python/CMakeLists.txt`
  - `aslam_cv/aslam_cv_python/CMakeLists.txt`
  - `aslam_optimizer/aslam_backend_python/CMakeLists.txt`
  - `aslam_nonparametric_estimation/aslam_splines_python/CMakeLists.txt`
  - `aslam_nonparametric_estimation/bsplines_python/CMakeLists.txt`
  - `aslam_incremental_calibration/incremental_calibration_python/CMakeLists.txt`
  - `aslam_offline_calibration/kalibr/CMakeLists.txt` (used for
    `kalibr_errorterms_python`)
  - `Schweizer-Messer/sm_python/CMakeLists.txt`
  - `Schweizer-Messer/numpy_eigen/CMakeLists.txt`
- **`Schweizer-Messer/sm_python/package.xml`** has a conditional
  `exec_depend condition="$ROS_PYTHON_VERSION == 2">python-wxtools` — only
  relevant if you're on ROS1 + Python 2.
- **`Schweizer-Messer/python_module/package.xml`** has conditional
  `build_depend` on `python-numpy` (Py2) vs `python3-numpy` (Py3).

## 3. Docker / CI (ROS1 only)

- `Dockerfile_ros1_16_04` — base `osrf/ros:kinetic-desktop-full`
- `Dockerfile_ros1_18_04` — base `osrf/ros:melodic-desktop-full`
- `Dockerfile_ros1_20_04` — base `osrf/ros:noetic-desktop-full`
- `.github/workflows/docker_1604_build.yaml` — builds `Dockerfile_ros1_16_04`
- `.github/workflows/docker_1804_build.yaml` — builds `Dockerfile_ros1_18_04`
- `.github/workflows/docker_2004_build.yaml` — builds `Dockerfile_ros1_20_04`

For a ROS2 port, replace these with `osrf/ros:<distro>-desktop` (foxy,
humble, jazzy, …) and update the `catkin build` invocation to `colcon build`.

## 4. Summary — what to change for a ROS2 port

In order of effort:

1. **Replace the I/O layer** in
   `aslam_offline_calibration/kalibr/python/kalibr_common/ImageDatasetReader.py`
   and `ImuDatasetReader.py` with a ROS2-aware reader (or a `rosbags`-based
   offline reader that works on both ROS1 and ROS2 bag files).
2. **Port the live scripts** `kalibr_bagcreater`, `kalibr_camera_focus`,
   `kalibr_camera_validator` to `rclpy`.
3. **Replace `rospkg` in the three exporters**
   (`kalibr_okvis_config`, `kalibr_rovio_config`, `kalibr_msf_config`).
4. **Update the build system**: convert every `CMakeLists.txt`/`package.xml`
   to either `colcon` + `ament_cmake` (recommended) or to plain CMake +
   custom Boost.Python rules. Keep `python_module`'s
   `add_python_export_library()` if you stay on catkin, or port it to
   `ament_cmake`'s Python helpers.
5. **Update Docker / CI** to the new ROS2 base images.

Everything else — camera geometry, error terms, the optimizer, the splines,
the IMU models, all the maths — is **ROS-agnostic and reusable as-is**. See
[`ros-agnostic.md`](ros-agnostic.md).
