uint8 LEASE=1
uint8 OPERATION=2
uint8 REGISTERS=3
uint8 CAPABILITIES=4
uint8 OPERATION_RESULT=5
uint8 CONTROL_RATE=6
uint8 TASK_START=7
uint8 TASK_CANCEL=8
uint8 LEGACY_ENABLE=9
uint8 LEGACY_RESET=10
uint8 TARGET=11
uint8 THERMAL_LIMITS=13
uint8 ACQUIRE=1
uint8 RENEW=2
uint8 RELEASE=3
uint8 ENABLE=1
uint8 DISABLE=2
uint8 RESET_HOST_FAULT=3
uint8 SET_MODE=4
uint8 CLEAR_MOTOR_FAULT=5
uint8 SET_DEVICE_ZERO=6
uint8 SET_SOFTWARE_ZERO=7
uint8 SAVE_PARAMETERS=8
# Torque-only manual drag input contract; both enable paths use the same thermal policy.
uint8 ENABLE_MANUAL_DRAG=9
# Withdraw this client's active output while leaving the motor enabled.
uint8 NEUTRAL=10
std_msgs/Header header
string client_id
uint64 request_id
float64 valid_for
uint8 kind
string token
# LEASE is a non-exclusive keepalive for held output, not command authorization.
# OPERATION, REGISTERS and TASK requests do not require a token.
uint8 operation
string owner
float64 duration
uint8 mode
float64 value
bool data
bool write
uint8[] addresses
uint32[] raw_values
uint64 operation_id
uint64 task_id
MotorTask task
# THERMAL_LIMITS updates both thresholds atomically; values are degrees Celsius.
float64 mos_temperature_stop
float64 rotor_temperature_stop
