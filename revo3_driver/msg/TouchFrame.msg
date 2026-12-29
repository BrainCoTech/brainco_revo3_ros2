# Coherent touch snapshot. header.stamp is ROS publication time.
std_msgs/Header header

# Device identity is repeated so every frame is independently interpretable.
string serial_number
string firmware_version
string hardware_version
uint64 sequence

# Original SDK timestamp. sdk_clock: 0=process monotonic, 1=Unix realtime.
int64 sdk_seconds
int64 sdk_nanoseconds
uint8 sdk_clock

# Modules are identified by module_id; array position is not a public ID.
TouchModuleData[] modules
