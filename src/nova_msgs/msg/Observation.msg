# Observation message shared by every NOVA node (topic: /nova/observations).
# Each node publishes only the part it owns and sets `source`:
#   source "motors"  -> joints, motors, controller_mode, last_event
#   source "sensors" -> imu, contacts
# Subscribers keep the latest message per source and merge them.
std_msgs/Header header      # stamp = time the data was MEASURED
string source
uint64 seq

string controller_mode      # DISABLED | ENABLING | SOFT_START | STANDBY | ACTIVE | DAMP
string last_event
JointObservation[] joints   # in the configured observation order
MotorObservation[] motors

bool imu_valid
sensor_msgs/Imu imu
ContactObservation[] contacts
