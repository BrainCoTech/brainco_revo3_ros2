^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package revo3_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
