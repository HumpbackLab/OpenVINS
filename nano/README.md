# TideSense Nano OpenVINS

See the [build instructions and dependency versions](../TIDESENSE.md).
Run the commands below in the deployed OpenVINS directory unless indicated.

## Live Nano camera and IMU

Copy the contents of `bundle/` to the Nano, including `live/`. Run as root on
the Nano kernel with LSM6DSO IIO and FSIN support. The live bundle includes
the matching camera libraries, modules, loader and OV9281 register table.

Live mode reads `config/` by default. The bundle includes a
[reference Nano calibration](../config/tidesense_nano/) for a first run.
Calibrate each board before relying on its poses. Apply the result with
TideConfigurator or set `OPENVINS_CONFIG_DIR` to your calibration directory.
The bundle omits `camera.conf` and uses the camera defaults. Live mode picks up
an optional `camera.conf` in the calibration directory unless `OPENVINS_CAMERA_CONFIG` is set.

Use a Nano-specific OpenVINS calibration directory with `max_cameras: 1`,
native OV9281 resolution `[640, 400]`, camera intrinsics, camera-to-LSM6DSO
extrinsics, and IMU noise parameters for this board. Use the LSM6DSO sensor
axes and the captured image orientation when calibrating. `timeshift_cam_imu`
applies to the camera's monotonic VI PTS and the monotonic IIO clock. It is
defined so that camera timestamp plus the shift is the IMU time. Set
`downsample_cameras: false`. OV9281 outputs 640×400 directly to MIPI with its
full-field sub-sampling mode. Record the AprilGrid in this mode to calibrate it.

```sh
OPENVINS_BACKEND=mixed sh run-board.sh live nano 0
```

Set the frame limit to a positive number for a finite run. Live VIO defaults
to IVE Lucas–Kanade tracking. The camera worker runs LK on a separate thread
in the camera's MPP session. OpenCV builds the image pyramids. Outlier rejection uses the gyro prior
or the fundamental matrix as described below. When most valid matches move less than one pixel,
the live worker repeats LK at full resolution from the original points.
This reduces coarse-level mismatches during stationary initialization.
The hardware job count includes these second passes.

For 640×400 input, IVE uses four pyramid levels (`max_level = 3`). The
worker rejects an 80×50 top level, so the runner repeats the last row of
each level during upload to give IVE heights of 512, 256, 128 and 64.
Feature detection, gyro prediction, calibration and match bounds still use
640×400. Other resolutions keep three levels. Both paths use 10 iterations,
an eigenvalue threshold of 100 and an epsilon of 2 in SDK units.

Deploy the live runner, camera worker and
`live/lib/tidesense-nano/libss_mpi_ive.so` together. After stopping VIO,
check `results/<run>-live.log` for the number of completed IVE jobs.
Set `OPENVINS_LIVE_LK=cpu` for a CPU comparison. Calibration recording
leaves the IVE module disabled.

Live monocular tracking caps fundamental-matrix RANSAC at 64 iterations.
After initialization it uses calibrated gyro samples between the two image
timestamps to predict a starting pixel for each LK search. It applies the
current camera time offset, IMU biases and camera model. The original pixel
is used before initialization, during negligible rotation, for missing IMU
coverage or when the prediction falls outside the image. An IMU gap above
10 ms or an image gap above 500 ms disables prediction for that frame.
Existing acquisition checks still reject larger IMU discontinuities.

Two independent experiments are off by default. Both need gyro prediction
enabled and operate only on the live mono stream.

- `OPENVINS_FLOW_TRANSLATION=1` augments rotation with camera translation.
  Starting at the last filter state, the front end integrates velocity and
  calibrated acceleration over the same IMU interval and accounts for the
  camera lever arm. It triangulates a depth for accepted tracks from the
  previous pair. A robust dominant-plane fit can seed newly detected points.
  Unavailable depth falls back to rotation. The estimates do not enter the
  EKF as depth measurements.
- `OPENVINS_IVE_ADAPTIVE=1` groups points into two-level and full-depth
  IVE batches. With rotation alone, only points with a predicted parallax
  below 3 pixels use two levels. With translation enabled, plane-supported
  predictions below 80 pixels also qualify. Each image pyramid is sent
  once. The response is restored to the original feature order. Build and
  deploy the matching IVE camera worker with the estimator for this option.

Both experiments discard depth history on missing IMU coverage, image gaps
over 120 ms or a stale filter timestamp. A translation above 1.5 cm may
activate prediction even when rotation is negligible. The RANSAC thresholds
and iteration limits are unchanged.

### Dual-core mono pipeline

Set `OPENVINS_DUAL_CORE=1` for mono KLT in live or replay mode. The default
is serial. For a live comparison with both optional predictors enabled, use

```sh
OPENVINS_DUAL_CORE=1 OPENVINS_FLOW_TRANSLATION=1 OPENVINS_IVE_ADAPTIVE=1 \
OPENVINS_BACKEND=mixed OPENVINS_CONFIG_DIR=/mnt/sdcard/openvins/config \
    sh run-board.sh live pipeline 600
```

The camera thread processes the pyramid, detection, LK and geometric
filtering. One backend thread consumes ordered batches of IMU samples
and observations, including recovered source-image observations, and owns
the feature database, ZUPT, propagation, filter corrections and pose
output. Initialization stays synchronous until the filter is ready.
Tracking can advance one frame while the previous correction is running.
A busy backend blocks the next handoff. Shutdown drains the last frame.
This bounds internal buffering. A live camera can still drop frames.

Live prediction takes a value snapshot of the last completed filter state.
If that snapshot predates the source image, the frontend first propagates
velocity and gravity to the source time, then integrates the image pair.
A gap in that first interval disables translation for the pair. Timing
can change which snapshot is available and therefore which matches survive.
The generic dataset runner retains its unseeded KLT for both modes.

Use fixed camera intrinsics and time offset, one camera, synchronous
initialization and the default build with active retriangulation disabled.
ArUco and camera downsampling are unsupported in this mode.
The replay JSON fields `output_interval_mean_ms` and
`output_interval_p95_ms` measure time between completions including input
work. `vio_mean_ms` measures processing latency from decoded image to
filter result, including handoff waits. Overlapping frames can increase
latency while reducing the output interval.

### Tracking checks

When a gyro prior is valid, the live tracker removes failed LK matches before
fitting the motion model, then maps the inlier mask back to the original
track IDs. A failed IVE slot can still contain its predicted pixel.

For turns above one degree between images, IVE uses the gyro rotation to
fit the translation direction from two pairs of bearings. It tests 48
deterministic hypotheses with an angular tolerance of approximately two
pixels at the optical axis. Fewer than 12 matches, degenerate geometry or
insufficient support (a truncated score below the larger of eight perfect
matches and 33% of the inputs) fall back to the fundamental matrix.
CPU LK keeps the fundamental-matrix path.

During these turns the monocular tracker also makes two changes to point creation.

- Saves the previous image measurement for newly detected IDs once their
  first temporal match passes LK, RANSAC and mask checks. This lets a track
  visible in only two frames reach triangulation. Existing IDs never have
  their observations reinserted.
- Fills each FAST cell from the strongest unmasked, separated candidates.
  Skipped candidates do not consume the per-cell quota. New points are
  refined with at most five subpixel iterations and a 0.03 px tolerance.

Stationary startup keeps the original extraction and refinement settings.
For live Nano input, the triangulation condition number limit defaults to
40,000 and the feature distance to baseline ratio limit defaults to 80.
Explicit `fi_max_cond_number` and `fi_max_baseline` settings in
`estimator_config.yaml` override these defaults. Use 10,000 and 40 to
restore the original geometry limits. The point target, depth limits,
pixel noise and chi-square gate are unchanged.

For replay comparisons use the per-camera-frame `accepted` field
in the EKF CSV, including zero-count frames, and report ZUPT separately.
A tracked ID can contribute to an MSCKF update later when its track ends
or reaches the clone window limit.

Set `OPENVINS_GYRO_PREDICTION=0` to compare against the same 64-iteration
limit without gyro seeding. The live summary reports `gyro_predictions`,
the number of frames with a usable rotation prior. Offline dataset runners
retain their original initialization and RANSAC settings.

The camera worker uses `tide_cam` to capture one mono8 frame per FSIN
edge. The current driver divides the nominal 208 Hz gyroscope cadence by ten.
The Nano boot script `S89gyro` selects ±2000 °/s and ±16 g on the LSM6DSO.
Live VIO and recording read both IIO scales at startup and report angular
velocity in rad/s and acceleration in m/s². Keep both scales fixed during capture.
The runner interpolates accelerometer measurements at gyroscope timestamps and
feeds IMU samples through the first one after each camera's IMU-time boundary.
It reports frame drops in the `tide_cam` queue and rejects IMU discontinuities.

Set `OPENVINS_CAMERA_CONFIG` to a `tide_cam` settings file to apply acquisition
parameters such as `exposure_max_us` or `left_inverted`. The hardware trigger
controls the frame rate. Poses are written to `results/<run>-poses.csv` once
OpenVINS initializes, and capture diagnostics go to `results/<run>-live.log`.
Set `OPENVINS_ROS2=1` to publish the same pose and tracking topics used for
replay. Live pose messages carry the camera's monotonic acquisition timestamp.

The optional standalone recording mode captures mono8 and raw SI IMU
samples without loading an estimator configuration. Use a new output directory
on the SD card. Images are losslessly compressed and carry their original VI
timestamps. Recording metadata reports skipped camera frames. The Configurator UI uses the separate shared
`tidesense_record` preview session for calibration recording.

```sh
sh run-board.sh record /path/on/sd/nano-capture 30 0123456789abcdef0123456789abcdef
```

### Frame diagnostics and experimental MSCKF controls

The Nano FP32 and mixed runners enable long-track staggering by default
for monocular runs with SLAM and ArUco disabled. CSV logging, Huber
weighting and the weak-update guard remain off by default. Keep
`max_slam: 0` when comparing MSCKF settings.

```sh
OPENVINS_EKF_CSV=/mnt/sdcard/openvins/results/ekf.csv \
OPENVINS_MSCKF_HUBER=1 OPENVINS_MSCKF_GUARD=1 \
OPENVINS_BACKEND=mixed OPENVINS_CONFIG_DIR=/mnt/sdcard/openvins/config \
    sh run-board.sh live diagnostic 600
```

Use a new file name for each run. The CSV is truncated at startup. Each
camera frame has one row per EKF correction, or a single `none` row when
there is no correction. Join to poses on camera `timestamp_ns`. The
`pre_` and `post_` columns are IMU position in metres and velocity in m/s
in the world frame. For `none` both fields contain the current state.
`kind` separates MSCKF, zero-velocity and other updates.

- `tracked` counts frontend IDs. `candidates`, `triangulated` and `accepted`
  count tracks sent to MSCKF, passing triangulation and passing the
  chi-square gate respectively.
- `lost`, `marginal` and `full_length` count the disjoint sets of lost
  tracks, remaining tracks touching the oldest clone, and full tracks
  before the update limit. `early` counts active tracks pulled forward.
  `over_limit` counts candidates omitted from this update, including
  `over_limit_multi` with at least two observations. Omitted tracks may
  be candidates again, so these counts do not measure unique losses.
- `projected_rms_px` and `peak_track_rms_px` describe the unweighted
  nullspace residuals after gating. `res_before` and `res_after` are
  norms of the compressed residual and linearized residual after applying
  the increment. Their scale includes any prior weighting. Compare rows of
  the same kind and dimension. ZUPT residuals have IMU noise scaling.
- Nano keeps `max_msckf_in_update: 40` in `estimator_config.yaml`.
  OpenVINS keeps the longest tracks when this limit is exceeded.
- By default, long tracks are spread across the last four frames of a
  full window. Set `OPENVINS_MSCKF_STAGGER=0` to disable this scheduling.
  With `max_clones: 11`, contiguous tracks with 9–11 observations can be
  processed early. The scheduler fills only unused slots, in order of
  expiry. KLT can keep tracking the same ID after the update, starting a
  new observation sequence. Shorter sequences can reduce parallax.
- `OPENVINS_MSCKF_HUBER=1` applies a Huber weight per accepted track
  based on its projected RMS, with cutoff 1.5 times the configured pixel
  noise standard deviation. The square root of the weight scales both the
  residual and its Jacobian before compression.
- `OPENVINS_MSCKF_GUARD=1` tests weak batches with at most five tracks,
  fewer than three tracks with at least one degree of triangulation
  angle, or RMS radial spread below 0.08 in normalized image coordinates.
  Spread uses the final observation of each accepted track. The thresholds
  are experimental. A weak batch proposing a position increment above
  0.05 m or velocity increment above 0.25 m/s receives a reduced gain
  so both increments stay within these bounds. The full state increment
  is scaled together. For gain scale a, the covariance reduction is
  multiplied by a(2−a). `gain_scale` records a, while `proposed_dp_m`
  and `proposed_dv_mps` retain the unscaled norms.

Run the policy checks from this directory with a host compiler and Eigen.

```sh
g++ -std=c++17 -I/usr/include/eigen3 tests/msckf-policy.cpp -o /tmp/nano-msckf-test
/tmp/nano-msckf-test
g++ -std=c++17 tests/msckf-schedule.cpp -o /tmp/nano-schedule-test
/tmp/nano-schedule-test
```

Check the pyramid transfer and real-image bounds with host OpenCV and a
socket pair. This test requires no board.

```sh
g++ -std=c++17 -pthread tests/frame-worker.cpp -o /tmp/nano-frame-worker-test
/tmp/nano-frame-worker-test
g++ -std=c++17 -I/usr/include/eigen3 tests/flow-depth.cpp -o /tmp/nano-depth-test
/tmp/nano-depth-test
g++ -std=c++17 -pthread tests/ive-pyramid.cpp ive-frontend.cpp \
    $(pkg-config --cflags --libs opencv4) -o /tmp/nano-ive-test
/tmp/nano-ive-test
```

## Dataset replay

Place the contents of the generated `bundle/` alongside the `ive/` and `npu/`
directories on the Nano. The default mode is IVE LK. Build with `OPENVINS_NPU=ON` to include the optional NPU files. Use the appropriate
camera and IMU configuration for the original-resolution EuRoC-format input.

```sh
OPENVINS_BACKEND=mixed OPENVINS_CONFIG_DIR=inputs/uzh-outdoor-1/config-mixed \
    sh run-board.sh ive outdoor-1 0 inputs/uzh-outdoor-1
```

Set `OPENVINS_TRACKER=orb` to select the descriptor frontend with
`USAC_FAST` on normalized camera coordinates in CPU mode.

```sh
OPENVINS_BACKEND=mixed OPENVINS_TRACKER=orb \
    OPENVINS_CONFIG_DIR=inputs/uzh-outdoor-1/config-mixed \
    sh run-board.sh cpu outdoor-1-orb 0 inputs/uzh-outdoor-1
```

Select `npu` to run the same ORB frontend with NPU Gaussian smoothing. The
bundled model accepts full-resolution 640×480 grayscale images and implements
the 7×7, sigma-2 filter. The worker logs successful NPU calls to
`results/<run>-npu.log`.

```sh
OPENVINS_BACKEND=mixed OPENVINS_CONFIG_DIR=inputs/uzh-outdoor-1/config-mixed \
    sh run-board.sh npu outdoor-1-orb-npu 0 inputs/uzh-outdoor-1
```

The UZH Outdoor Forward 1 regression used 2,390 frames. Mean VIO time went
from 53.5 ms on the CPU to 38.3 ms with NPU Gaussian smoothing. Over the same
1,164 ground-truth timestamps, ATE changed from 10.64 m to 11.56 m.

To regenerate the OM, use NumPy and ONNX to export the filter and calibration
input from the Forward 1 PGM frames. Convert them with the HiSilicon SVP
5.0.3.14 ATC for the Hi3516CV610.

```sh
python3 make-gaussian-model.py /path/to/uzh-outdoor-1/mav0/cam0/data gaussian-model
cd gaussian-model
atc --framework=5 --soc_version=Hi3516CV610 --model=gaussian.onnx \
    --output=gaussian-u8 --image_list=input:calibration.bin \
    --input_type=input:U8 --output_type=U8
```

## Zero-velocity updates

Set `OPENVINS_REPLAY_ZUPT=1` to test zero-velocity updates during mono offline
replay. After motion has been observed, the detector looks for sustained
agreement between low tracked-pixel displacement and low IMU motion. A
confirmed stop allows velocity observations through the existing EKF update.
The detector writes its decision and the velocity before and after each
update to `results/<run>-zupt.csv`. The regular replay defaults to leaving
this experiment disabled.

The on-board regression used 19 full sequences and 25,958 images. Sixteen
trajectories matched their original CSVs. UZH Outdoor Forward 1 improved
from 18.32 m to 2.36 m ATE and Forward 3 improved from 4.65 m to 4.22 m.
The TideSense recording `tidesense-1012-084638` showed a 123.9 m position
step when a stationary update corrected an already divergent velocity.
That recording has no position ground truth.

## ROS 2 pose output

The optional publisher uses TideSense's native ROS 2 bridge with Cyclone DDS.
It runs in a separate process on the Nano and ROS 2 subscribers connect
directly. The publisher build uses the pinned native DDS sources prepared by
`$TIDESENSE_SDK/scripts/schurvins/native_dds/build.sh` and an ARMv7 glibc cross compiler.

```sh
bash nano/build-ros2.sh "$TIDESENSE_SDK"
```

Deploy the generated `ros2/` directory alongside `run-board.sh` on the Nano.
Enable publication in live or replay mode with `OPENVINS_ROS2=1`.

```sh
OPENVINS_ROS2=1 ROS_DOMAIN_ID=0 OPENVINS_BACKEND=mixed \
    OPENVINS_CONFIG_DIR=inputs/uzh-outdoor-1/config-mixed \
    sh run-board.sh ive outdoor-1-ros2 0 inputs/uzh-outdoor-1
```

- `/tidesense/pose` publishes `geometry_msgs/msg/PoseStamped`. It reports
  the position and Hamilton xyzw orientation of the IMU in `odom` after an
  accepted camera update. It uses the original input timestamp.
- `/tidesense/tracking` publishes `std_msgs/msg/Bool`. A false update
  indicates the current frame has no fresh valid estimate.

Both topics use best-effort QoS. Set the same `ROS_DOMAIN_ID` on the subscriber
and the Nano. For fixed-peer discovery, adapt the network interface and peer
addresses in Sophpi's `scripts/schurvins/native_dds/cyclonedds.xml` on both
hosts and set `CYCLONEDDS_URI`. On the Nano, include
`<Internal><MultipleReceiveThreads>false</MultipleReceiveThreads></Internal>`
inside the XML's `Domain` so the publisher can shut down without a UDP
self-wakeup. This is the default when no XML is supplied. Publisher
diagnostics are in `results/<run>-ros2.log`.

```sh
ros2 topic echo /tidesense/pose geometry_msgs/msg/PoseStamped --qos-reliability best_effort
```
