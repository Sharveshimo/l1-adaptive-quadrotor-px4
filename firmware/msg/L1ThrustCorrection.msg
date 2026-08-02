# PX4-native L1 thrust-only correction handoff.
#
# Milestone 11A publishes this typed request from l1_quad_control to
# mc_rate_control. mc_rate_control independently limits and may apply
# only the body-z correction during a qualified SITL hover.

uint64 timestamp                 # publication time
uint64 timestamp_sample          # source vehicle_angular_velocity sample
uint32 sequence                  # strictly increasing source sequence
uint8 schema_version             # message semantic version
uint8 activation_state           # l1_quad activation state enum

bool ready                       # source mapper gates are valid
bool thrust_only                 # rotational correction is excluded
bool apply_requested             # true only while the source mapper is ready
bool flight_envelope_valid
bool observer_valid
bool timing_valid
bool authority_valid

float32 correction_n             # capped/slew/headroom-limited thrust correction
float32 thrust_z_delta           # proposed normalized body-z thrust delta
float32 source_thrust_z          # source vehicle_thrust_setpoint z
float32 proposed_thrust_z        # source_thrust_z + thrust_z_delta
float32 maximum_correction_n
float32 maximum_slew_rate_n_per_s
