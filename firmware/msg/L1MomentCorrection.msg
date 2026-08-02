# PX4-native L1 rotational handoff.
#
# Milestone 12B transports bounded body-FRD roll and pitch moment
# candidates from l1_quad_control to mc_rate_control. The receiver
# independently limits and slew-rates tiny SITL-only roll/pitch
# authority. Yaw correction remains exactly zero.

uint64 timestamp
uint64 timestamp_sample
uint32 sequence
uint8 schema_version
uint8 activation_state

bool ready
bool shadow_only
bool apply_requested
bool flight_envelope_valid
bool observer_valid
bool timing_valid
bool authority_valid
bool body_frame_frd
bool units_n_m

float32[3] raw_correction_moment_n_m
float32[3] correction_moment_n_m
float32[3] baseline_moment_n_m
float32[3] proposed_moment_n_m
float32[3] source_torque_setpoint
float32 maximum_roll_pitch_correction_n_m
float32 maximum_yaw_correction_n_m
