# Lifecycle state and physical identity, published reliably with transient-local QoS.
# SDK hand_side: 0=left, 1=right. No USB enumeration order is used for routing.
bool active
bool vision_touch
uint8 hand_side
string hand_serial_number
# Firmware descriptors; consumers match only exact SNs found by the vision SDK.
string[] touch_serial_numbers
