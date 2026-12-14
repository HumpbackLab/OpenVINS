# OpenVINS source history

The core, initialization, MSCKF, EuRoC example configuration and license originate from
[rpng/open_vins at 93adc241](https://github.com/rpng/open_vins/tree/93adc241390d13e99232652cf05cbe18a93c7bea).
The suffix in `SOURCE_REVISION` records local changes.

- The initial import comes from `fpga_openvins` commit `0d7052e6d20d` and the
  `scripts/vio-compare/probes/rv1103-profile` instrumentation and backend preparation
  in TideSense `20a9e9c9175f`. The FP32 overlay uses double nominal states,
  timestamps, initialization and camera models. Both precision variants retain
  MSCKF and SLAM chi-square rejection. Visualization-only retriangulation can
  be disabled separately.
- Nano changes originate from `Hi3516CV610` commit `58f62af4efd0`, including
  gyro-guided LK tracking, IVE transport, mixed covariance, EKF diagnostics,
  opt-in robust MSCKF weighting and weak-update checks. The former build-time
  edits are maintained as ordinary C++ sources. CMake selects the backend.
- The static dependency build is based on `fpga_vio` commit `8fecb19d88e5`.
  The ARM build uses only the checked-in sources and a dependency prefix.
  For live input, the TideSense IMU samples are converted to OpenVINS types in
  `nano/live.cpp`.

The original license and copyright notices are retained. The local repositories
listed above describe provenance and are unnecessary for a standalone replay build.
