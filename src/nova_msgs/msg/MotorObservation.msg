# One physical motor, raw values in the MOTOR frame (no offsets/direction applied).
uint8 MODE_RESET = 0
uint8 MODE_CALIBRATION = 1
uint8 MODE_RUN = 2

# fault_flags bits (from the feedback frame, bits 16..21 of the CAN id)
uint8 FAULT_UNDERVOLTAGE = 1
uint8 FAULT_OVERCURRENT = 2
uint8 FAULT_OVERTEMPERATURE = 4
uint8 FAULT_MAGNETIC_ENCODER = 8
uint8 FAULT_STALL_OR_HALL = 16
uint8 FAULT_UNCALIBRATED = 32

string name
string bus
uint8 can_id
string model
bool online           # feedback received recently
bool enabled          # motor is in Run mode under our control
uint8 mode
uint8 fault_flags
uint32 fault_report   # raw value of the last type-21 fault frame (0 = none)
float32 position      # rad, motor frame
float32 velocity      # rad/s
float32 torque        # N*m (motor estimate)
float32 temperature   # deg C
float32 feedback_age_ms
