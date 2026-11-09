# Raw FSR divider measurement, not calibrated force or measured jaw position.
std_msgs/Header header
uint32 mcu_time_ms
bool valid
bool actuator_enabled
bool fault
uint16 force_raw_adc
float64 force_voltage_v
uint16 commanded_pulse_us
string detail
# Historical sustained CLOSE contact; not current retention evidence.
bool contact_checked
bool force_contact_detected
uint32 contact_command_id
bool sensor_mode_selected
bool fsr_enabled
