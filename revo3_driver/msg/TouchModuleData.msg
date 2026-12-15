# One module record from a coherent touch snapshot.
uint8 REGION_UNKNOWN=0
uint8 REGION_FINGERTIP=1
uint8 REGION_FINGER_PAD=2
uint8 REGION_PALM=3

uint8 SIGNAL_UNKNOWN=0
uint8 SIGNAL_TOUCH_POINT=1

uint8 SAMPLE_UNKNOWN=0
uint8 SAMPLE_VALID=1
uint8 SAMPLE_DISABLED=2
uint8 SAMPLE_NOT_SAMPLED=3
uint8 SAMPLE_READ_FAILED=4
uint8 SAMPLE_UNAVAILABLE=5
uint8 SAMPLE_WARMING_UP=6
uint8 SAMPLE_SENSOR_FAULT=7

uint16 module_id
uint8 region
uint8 region_index
string layout_id
# Static decoding metadata copied from the validated SDK layout.
uint8[] signals
uint16 point_count
uint8 sample_state

uint16[] points

