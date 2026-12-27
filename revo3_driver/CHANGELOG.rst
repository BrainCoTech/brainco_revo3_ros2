^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package revo3_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.1 (2026-12-27)
------------------

* Add ``touch_regions`` to read fingertips, finger pads, the palm or a
  combination directly through the SDK. Omitting the parameter selects all
  modules. The supplied left-hand configuration now requests fingertips at
  60 Hz. The right-hand configuration retains full-hand sampling at 20 Hz.
* Schedule motor I/O, health checks and touch snapshots independently on
  one driver thread. Run motor I/O first when tasks are due together.
  Bound catch-up after overruns and allow touch rates above the motor rate.
* Add ``log_io_stats`` to report successful motor reads, command writes and
  touch reads per second, mean call durations, failure counts and the
  maximum motor feedback gap. Log configured and resolved serial paths.
* Accept SDK-reported touch layouts without hardcoded layout names or a
  fixed VisionTouch module list. Validate point arrays and verify calibrated
  force output in the driver and diagnostic tools. Keep point-count checks
  for the left-hand tactile image map.
* Skip touch rate validation when ``touch_mode`` is ``disable``.
* Add tests for touch output modes, regional selection, sparse module IDs
  and scheduling under load. Document configuration and timing diagnostics.

2.0.0 (2026-11-30)
------------------

* Migrate the legacy SDK v1.0.4 driver to the SDK v2 C++ API and bundle
  SDK v2.3.5, its build manifest, USB/udev libraries and third-party licenses.
  Pin the required SDK version and validate it during CMake configuration.
* Support Modbus, CAN FD and automatic transport discovery. Replace
  protocol_modbus_left.yaml and protocol_modbus_right.yaml with
  protocol_left.yaml and protocol_right.yaml.
* Replace legacy Modbus sessions and SDK helpers with serialized SDK I/O,
  latest-value buffering and activation-bound ServoSession handling.
* Select SDK position or MIT command mode according to the interfaces claimed
  by the active controller, supporting position, trajectory and MIT control.
* Validate device identity, command limits and startup health. Clear motor
  faults during configuration and enable automatic motor fault clearing.
  Add velocity command limiting and configurable runtime health fault handling.
* Default the bundled protocol configurations to
  fail_on_runtime_health_fault=false: report runtime health faults without
  forcing a lifecycle error. Startup validation and SDK/command errors
  remain enforced.
* Add layout-aware touch acquisition, TouchFrame and TouchModuleData messages,
  scalar state interfaces, a touch summary broadcaster and a touch tare service.
  Configure touch output through disable, summary, raw or both modes.
* Add optional ViTai acquisition, HandVisionState messages, sensor/viewer
  launch files, SDK/model download helpers and camera diagnostic tools.
* Include the left-hand tactile image node, its background image and
  calibrated pixel-coordinate map.
* Update single/dual-hand launch files, ros2_control configuration, device
  setup scripts and joint-mapping tools. Replace the compiled serial
  detector with the Python detector.
* Update build, configuration, interface and ViTai documentation.
