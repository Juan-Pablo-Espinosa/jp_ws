# One joint, in joint space (what the policy sees).
uint8 TYPE_REVOLUTE = 0
uint8 TYPE_PRISMATIC = 1

string name
uint8 type
float64 position     # rad (revolute) | mm (prismatic)
float64 velocity     # rad/s | mm/s
float64 effort       # N*m in joint space (revolute) | motor torque N*m (prismatic)
float64 target       # target actually being applied after range clamp + rate limit
float64 requested    # last target requested on /nova/actions (NaN if none yet)
bool valid           # false if any motor behind this joint has no fresh feedback
