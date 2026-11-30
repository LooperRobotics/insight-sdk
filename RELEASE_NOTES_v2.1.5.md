# Insight SDK v2.1.5 Release Notes

Compared with: v2.1.4 → v2.1.5

## Highlights

- **New macOS SDK**: same interface as the Windows SDK (`Insight9SDK.h`), for Apple Silicon and Intel Macs.
- **New point cloud API** (Linux / Windows / macOS): depth-to-point-cloud conversion, camera-to-world transform, and a global point cloud map.
- **New `pointcloud_example` sample**: live 3D preview and PLY export.
- **Run log for the example**: `example -l` saves the run log to a file.
- **Windows SDK no longer depends on FFmpeg**: a much smaller package and a simpler build.
- **Linux hot-plug fixes**: IMU/VIO HID node detection and UVC video/metadata node pairing.
- **Windows fixes**: a long hang when the SDK exits, plus several thread-safety issues.

Header changes are additions only, so existing code builds unchanged. Before upgrading, read **Upgrade Notes** at the end.

---

## New Features

### macOS SDK (`MAC-SDK/`)

- Uses the same C/C++ interface as the Windows SDK (`Insight9SDK.h`). `cam_id` numbering also matches Windows, which differs from Linux.
- macOS has no V4L2, and AVFoundation can neither deliver the `Z16`/`Y8I` formats nor reach the UVC extension unit. The SDK therefore drives the device directly from user space over **libusb**:
  - Video: user-space UVC, with isochronous or bulk streaming.
  - Camera parameters, calibration and VIO status: UVC class requests to the extension unit.
  - IMU / VIO: raw HID reports over libusb.
  - Frame timestamps: taken from the UVC payload header (vendor metadata if present, otherwise PTS).
- Requirements:
  - macOS 12 or newer.
  - Homebrew, plus the `cmake`, `pkg-config` and `libusb` (1.0.25 or newer) packages.
  - `opencv`, needed only for the samples.
- Scripts:
  - `install_deps.sh` installs all dependencies. `--cn-mirror` uses the TUNA Homebrew mirror, and `--no-opencv` installs only what the library needs.
  - `build.sh` builds the SDK in one step.
- Works with units that have no separate RGB interface (Insight 3u). On these units `insight9_receive_has_camera(INSIGHT9_CAM_RGB)` returns 0.
- **Note**:
  - Programs must run with `sudo`; otherwise libusb reports `LIBUSB_ERROR_ACCESS`.
  - While the SDK is running, other apps (FaceTime, Zoom, ...) cannot use the camera. `insight9_receive_cleanup()` hands it back to macOS.

### Point Cloud API (all platforms)

The new source file `Insight9PointCloud.cpp` adds these functions:

| Function | Description |
|---|---|
| `insight9_pointcloud_default_params()` | Fills in default parameters (every 2nd pixel, max depth 2.0 m) |
| `insight9_pointcloud_max_points()` | Returns the point count to size the output buffer for |
| `insight9_receive_depth_to_pointcloud()` | Converts a Z16 depth frame to a point cloud using the LEFT camera intrinsics |
| `insight9_pointcloud_pose_to_transform()` | Builds `T_world_left` from a VIO pose and the LEFT→VIO body extrinsic |
| `insight9_pointcloud_map_create/destroy/clear/insert/get()` | Global point cloud map |

- **Point format**: `insight9_point { float x, y, z; uint32_t rgb; }`, in metres, with colour as `0x00RRGGBB`. The memory layout matches `pcl::PointXYZRGB` and a ROS `PointCloud2` with fields `x,y,z,rgb`, so the array can be copied directly.
- **Colour** (optional):
  - `INSIGHT9_PC_COLOR_GRAY8` uses the LEFT grayscale image, which is pixel-aligned with depth. For Y8I, set `color_pixel_stride = 2`.
  - `INSIGHT9_PC_COLOR_RGB8` / `BGR8` use the RGB camera image and also need `rgb_calib`.
- **World frame**: set `params.transform` to `T_world_left` to get points in the world frame. Without it, points stay in the LEFT camera optical frame.
- **Global map**:
  - A new keyframe is added only when the camera has moved at least 3 cm or turned at least 1°.
  - Each keyframe is downsampled to 5 cm voxels.
  - Data more than 100 m from the current position is dropped.
  - The map functions are thread-safe.

See the "Point Cloud" section of each platform's README for details.

### `pointcloud_example` Sample

Shows the full pipeline: depth frame → point cloud → world frame → global map → preview and export.

- **Startup**: calibration is read only after the device sends real depth frames, and no control transfers are sent before then. Control transfers during stream startup can keep depth from starting.
- **Map quality**: the VIO pose is interpolated at each depth frame's capture time, which reduces ghosting in the map while the camera moves.
- **Preview**: orbit and zoom with the mouse, and switch between the current frame and the global map.
- **Keys**: `s` saves PLY files, `d` saves the raw depth frame as a 16-bit PNG, `c` clears the map.
- **Saving on exit**: the last frame and the global map are saved automatically.
- **PLY file names follow the device model**, for example `insight9_frame.ply`, `insight7_map.ply`, `insight3_map.ply`. Use `--out PREFIX` to choose your own prefix.
- **Common options**: `--no-gui`, `--color gray|rgb|none`, `--step N`, `--max-depth M`, `--voxel V`, `--no-map`, `--body-to-left calib|flu|none`, `--pose-delay MS`.

### Run Log for `example`

- `example` accepts a new `-l` option. Output still appears on the console and is also written to `example_YYYYMMDD_HHMMSS.log` in the current directory.
- Output from the SDK's internal threads is captured too, so you can attach a complete log when reporting an issue.

---

## Fixes and Improvements

### Linux

- **IMU/VIO HID nodes are identified by role**: IMU and VIO used to be told apart by sorting hidraw numbers, an order the kernel does not guarantee. After a re-enumeration, VIO could be opened as IMU and stay that way.
  - Nodes are now identified by their HID report descriptor: the HID Sensor page (0x20) is IMU and the vendor page 0xFF00 is VIO. The USB interface number (5 = IMU, 6 = VIO) is a cross-check, and the fallback when the descriptor cannot be read.
  - Devices are matched on VID as well as PID, and IMU and VIO must belong to the same unit.
  - On reconnect, nodes are looked up again by role instead of reusing a stale hidraw path.
  - A hint is printed when the device is in ROS mode (PID 0x0731, which has no HID interfaces).
- **UVC video/metadata node pairing fixed**: after a USB re-enumeration, the stereo camera could bind to a stale metadata node and never recover. The log then showed `S_FMT`/`REQBUFS` failing with `EINVAL` over and over.
  - Video and metadata nodes are now told apart with `VIDIOC_QUERYCAP`. The matching metadata node is found through sysfs (same parent device, index + 1). The pairing is checked again on every device refresh.
- **Camera start/stop**:
  - Starting a camera no longer opens the video node twice. Each restart used to run `S_FMT`/`REQBUFS` an extra time.
  - Failing to create the capture thread now returns an error instead of failing silently.
  - Stopping a camera now waits for the capture thread to exit before releasing the mmap buffers. Previously a callback could still be reading a released frame.
  - Starting no longer reopens the UVC extension unit when it is already working, which avoids control transfer timeouts.
- Fixed a file descriptor that `UvcExtensionUnit` could close twice. The second close could hit an unrelated descriptor that had reused the number.

### Windows

- **FFmpeg dependency removed**: the `ffmpeg-z16/` directory and the CMake option `USE_SYSTEM_FFMPEG` are gone. Building and shipping no longer need FFmpeg DLLs.
- **Hang on exit fixed**: stopping the IMU used to block for about 10 seconds per sensor. The SDK now exits immediately.
- **Thread-safe callbacks**: the image, IMU and VIO callback pointer and its user pointer are now read together under a lock. Re-registering a callback while streaming can no longer pair them wrongly or hit a null pointer.
- **COM initialization**: the SDK now uninitializes only the COM it initialized itself. If the host thread is already STA (Qt, WinForms, ...), the SDK reuses it and leaves the host's COM apartment intact.
- `insight9_receive_start_camera()` / `stop_camera()` called before `insight9_receive_start()` now return -1. Previously this could crash the program (`std::terminate`).
- `insight9_receive_switch_camera_config()` called before `start()` now stores the configuration, and `start()` applies it. A failed switch also no longer leaves VIO paused for good.
- Fixed an index overrun on the metadata stream. Fixed an initial-parameter cache array that did not cover all 3 logical cameras.

### Documentation

- All three platform READMEs now document the point cloud API and the point cloud sample. FFmpeg references were removed from the Windows README.
- `insight9_api_browser.html` now lists the point cloud functions.

---

## Upgrade Notes

- **API compatibility**: functions were only added; existing signatures and behaviour are unchanged. The one exception is the Windows start/stop-before-`start()` behaviour described above.
- **Projects that compile the SDK sources directly**: if you don't use the bundled CMake, add `Insight9PointCloud.cpp` to your build.
- **Windows**:
  - Remove any `-DUSE_SYSTEM_FFMPEG=...` from your build commands.
  - You no longer need to ship FFmpeg DLLs with your application.
- **macOS**:
  - Programs must run as root.
  - While the SDK is running, other apps cannot use the camera.
