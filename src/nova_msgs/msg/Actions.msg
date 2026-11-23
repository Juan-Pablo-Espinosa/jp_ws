# Joint targets for the NOVA lower body (topic: /nova/actions).
#
# Send any subset of joints; joints not listed keep their last target.
# Units:
#   revolute joints  -> rad, in JOINT space (ankle given as pitch / roll, the Pi maps to motors)
#   prismatic joints -> mm  (0 = fully retracted)
#
# Revolute targets are only applied while the controller is ACTIVE (armed).
# Prismatic targets are applied while STANDBY or ACTIVE.
# Every target goes through the safety layer: range clamp + rate limit.
std_msgs/Header header
string[] name
float64[] position
