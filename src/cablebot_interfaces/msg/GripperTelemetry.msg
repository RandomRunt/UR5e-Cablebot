# Electrical measurements only: not measured jaw width or confirmed grasp.
std_msgs/Header header
uint32 mcu_time_ms
bool shunt_verified
bool valid
bool actuator_enabled
bool fault
float64 bus_voltage_v
float64 shunt_voltage_mv
float64 current_a
float64 power_w
uint16 commanded_pulse_us
string detail
# Last current-based CLOSE observation; cleared by new motion, STOP or fault.
# Historical electrical contact, not present cable retention or measured jaw width.
bool contact_checked
bool current_contact_detected
uint32 contact_command_id
# Runtime sensor selection negotiated over serial; false before host selection.
bool sensor_mode_selected
bool ina219_enabled
