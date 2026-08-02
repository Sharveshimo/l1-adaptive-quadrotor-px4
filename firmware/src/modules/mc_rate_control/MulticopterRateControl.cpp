/****************************************************************************
 *
 *   Copyright (c) 2013-2019 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "MulticopterRateControl.hpp"

#include <drivers/drv_hrt.h>
#include <circuit_breaker/circuit_breaker.h>
#include <mathlib/math/Limits.hpp>
#include <mathlib/math/Functions.hpp>
#include <px4_platform_common/events.h>

#include <cmath>
#include <cstring>
#include <limits>

using namespace matrix;
using namespace time_literals;
using math::radians;

ModuleBase::Descriptor MulticopterRateControl::desc{task_spawn, custom_command, print_usage};

namespace
{

constexpr std::uint64_t kMaximumL1AttitudeSkewUs = 20000;

l1_quad::L1ThrustHandoffParameters activeL1ThrustHandoffParameters()
{
	l1_quad::L1ThrustHandoffParameters parameters{};
	parameters.application_enabled = true;
	parameters.maximum_applied_correction_n = 0.05f;
	parameters.maximum_applied_slew_rate_n_per_s = 0.05f;
	parameters.maximum_applied_absolute_delta_z = 0.002f;
	parameters.maximum_tilt_rad = radians(10.f);
	parameters.maximum_body_rate_rad_s = 1.f;
	return parameters;
}

l1_quad::L1MomentHandoffParameters activeL1MomentHandoffParameters()
{
	l1_quad::L1MomentHandoffParameters parameters{};
	parameters.schema_version = 2;
	parameters.application_enabled = true;
	parameters.maximum_applied_roll_pitch_moment_n_m =
		0.00025f;
	parameters.maximum_applied_slew_rate_n_m_per_s =
		0.00025f;
	parameters.maximum_applied_normalized_torque =
		0.00008f;
	parameters.maximum_tilt_rad = radians(10.f);
	parameters.maximum_body_rate_rad_s = 1.f;

	// Validated x500 SITL mapping from physical body-FRD N*m
	// to PX4 normalized roll/pitch torque. No affine intercept.
	parameters.normalized_roll_from_roll_n_m =
		0.289309867f;
	parameters.normalized_roll_from_pitch_n_m =
		0.001824125f;
	parameters.normalized_pitch_from_roll_n_m =
		-0.001275864f;
	parameters.normalized_pitch_from_pitch_n_m =
		0.174125476f;
	return parameters;
}

std::uint64_t absoluteDifference(
	std::uint64_t first,
	std::uint64_t second)
{
	return first >= second ? first - second : second - first;
}

} // namespace

MulticopterRateControl::MulticopterRateControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_vehicle_thrust_setpoint_pub(vtol ? ORB_ID(vehicle_thrust_setpoint_virtual_mc) : ORB_ID(vehicle_thrust_setpoint)),
	_vehicle_torque_setpoint_pub(vtol ? ORB_ID(vehicle_torque_setpoint_virtual_mc) : ORB_ID(vehicle_torque_setpoint)),
	_l1_thrust_handoff(activeL1ThrustHandoffParameters()),
	_l1_moment_handoff(activeL1MomentHandoffParameters()),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	_vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

	parameters_updated();
	_controller_status_pub.advertise();
}

MulticopterRateControl::~MulticopterRateControl()
{
	perf_free(_loop_perf);
}

bool
MulticopterRateControl::init()
{
	_l1_handoff_self_test =
		l1_quad::L1ThrustHandoff::runSelfTest();

	if (!_l1_handoff_self_test.passed) {
		PX4_ERR("L1 thrust-handoff self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_l1_handoff_self_test.checks,
			(unsigned)_l1_handoff_self_test.failures,
			(double)_l1_handoff_self_test.maximum_error);
		return false;
	}

	PX4_INFO("L1 thrust-handoff milestone 11A.1 self-test passed: checks=%u max_error=%.6g application_enabled=1 max_authority=0.05N",
		 (unsigned)_l1_handoff_self_test.checks,
		 (double)_l1_handoff_self_test.maximum_error);

	_l1_moment_self_test =
		l1_quad::L1MomentHandoff::runSelfTest();

	if (!_l1_moment_self_test.passed) {
		PX4_ERR("L1 moment-active self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_l1_moment_self_test.checks,
			(unsigned)_l1_moment_self_test.failures,
			(double)_l1_moment_self_test.maximum_error);
		return false;
	}

	PX4_INFO("L1 moment-active milestone 12B self-test passed: checks=%u max_error=%.6g application_enabled=1 max_authority=0.00025N_m yaw=0",
		 (unsigned)_l1_moment_self_test.checks,
		 (double)_l1_moment_self_test.maximum_error);

	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void
MulticopterRateControl::parameters_updated()
{
	// rate control parameters
	// The controller gain K is used to convert the parallel (P + I/s + sD) form
	// to the ideal (K * [1 + 1/sTi + sTd]) form
	const Vector3f rate_k = Vector3f(_param_mc_rollrate_k.get(), _param_mc_pitchrate_k.get(), _param_mc_yawrate_k.get());

	_rate_control.setPidGains(
		rate_k.emult(Vector3f(_param_mc_rollrate_p.get(), _param_mc_pitchrate_p.get(), _param_mc_yawrate_p.get())),
		rate_k.emult(Vector3f(_param_mc_rollrate_i.get(), _param_mc_pitchrate_i.get(), _param_mc_yawrate_i.get())),
		rate_k.emult(Vector3f(_param_mc_rollrate_d.get(), _param_mc_pitchrate_d.get(), _param_mc_yawrate_d.get())));

	_rate_control.setIntegratorLimit(
		Vector3f(_param_mc_rr_int_lim.get(), _param_mc_pr_int_lim.get(), _param_mc_yr_int_lim.get()));

	_rate_control.setFeedForwardGain(
		Vector3f(_param_mc_rollrate_ff.get(), _param_mc_pitchrate_ff.get(), _param_mc_yawrate_ff.get()));


	// manual rate control acro mode rate limits
	_acro_rate_max = Vector3f(radians(_param_mc_acro_r_max.get()), radians(_param_mc_acro_p_max.get()),
				  radians(_param_mc_acro_y_max.get()));

	_output_lpf_yaw.setCutoffFreq(_param_mc_yaw_tq_cutoff.get());
}

void
MulticopterRateControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	// Check if parameters have changed
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams();
		parameters_updated();
	}

	/* run controller on gyro changes */
	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {

		const hrt_abstime now = angular_velocity.timestamp_sample;

		// Guard against too small (< 0.125ms) and too large (> 20ms) dt's.
		const float dt = math::constrain(((now - _last_run) * 1e-6f), 0.000125f, 0.02f);
		_last_run = now;

		const Vector3f rates{angular_velocity.xyz};
		const Vector3f angular_accel{angular_velocity.xyz_derivative};

		/* check for updates in other topics */
		_vehicle_control_mode_sub.update(&_vehicle_control_mode);
		_vehicle_attitude_sub.update(&_vehicle_attitude);
		_l1_request_updated = _l1_thrust_correction_sub.update(
			&_l1_thrust_correction);
		_l1_moment_request_updated =
			_l1_moment_correction_sub.update(
				&_l1_moment_correction);

		if (_vehicle_land_detected_sub.updated()) {
			vehicle_land_detected_s vehicle_land_detected;

			if (_vehicle_land_detected_sub.copy(&vehicle_land_detected)) {
				_landed = vehicle_land_detected.landed;
				_maybe_landed = vehicle_land_detected.maybe_landed;
			}
		}

		_vehicle_status_sub.update(&_vehicle_status);

		// use rates setpoint topic
		vehicle_rates_setpoint_s vehicle_rates_setpoint{};

		if (_vehicle_control_mode.flag_control_manual_enabled && !_vehicle_control_mode.flag_control_attitude_enabled) {
			// generate the rate setpoint from sticks
			manual_control_setpoint_s manual_control_setpoint;

			if (_manual_control_setpoint_sub.update(&manual_control_setpoint)) {
				// manual rates control - ACRO mode
				const Vector3f man_rate_sp{
					math::superexpo(manual_control_setpoint.roll, _param_mc_acro_expo.get(), _param_mc_acro_supexpo.get()),
					math::superexpo(-manual_control_setpoint.pitch, _param_mc_acro_expo.get(), _param_mc_acro_supexpo.get()),
					math::superexpo(manual_control_setpoint.yaw, _param_mc_acro_expo_y.get(), _param_mc_acro_supexpoy.get())};

				_rates_setpoint = man_rate_sp.emult(_acro_rate_max);
				_thrust_setpoint(2) = -(manual_control_setpoint.throttle + 1.f) * .5f;
				_thrust_setpoint(0) = _thrust_setpoint(1) = 0.f;

				// publish rate setpoint
				vehicle_rates_setpoint.roll = _rates_setpoint(0);
				vehicle_rates_setpoint.pitch = _rates_setpoint(1);
				vehicle_rates_setpoint.yaw = _rates_setpoint(2);
				_thrust_setpoint.copyTo(vehicle_rates_setpoint.thrust_body);
				vehicle_rates_setpoint.timestamp = hrt_absolute_time();

				_vehicle_rates_setpoint_pub.publish(vehicle_rates_setpoint);
			}

		} else if (_vehicle_rates_setpoint_sub.update(&vehicle_rates_setpoint)) {
			_rates_setpoint(0) = PX4_ISFINITE(vehicle_rates_setpoint.roll)  ? vehicle_rates_setpoint.roll  : rates(0);
			_rates_setpoint(1) = PX4_ISFINITE(vehicle_rates_setpoint.pitch) ? vehicle_rates_setpoint.pitch : rates(1);
			_rates_setpoint(2) = PX4_ISFINITE(vehicle_rates_setpoint.yaw)   ? vehicle_rates_setpoint.yaw   : rates(2);
			_thrust_setpoint = Vector3f(vehicle_rates_setpoint.thrust_body);
		}

		// run the rate controller
		if (_vehicle_control_mode.flag_control_rates_enabled) {

			// reset integral if disarmed
			if (!_vehicle_control_mode.flag_armed || _vehicle_status.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
				_rate_control.resetIntegral();
			}

			// update saturation status from control allocation feedback
			control_allocator_status_s control_allocator_status;

			if (_control_allocator_status_sub.update(&control_allocator_status)) {
				Vector<bool, 3> saturation_positive;
				Vector<bool, 3> saturation_negative;

				if (!control_allocator_status.torque_setpoint_achieved) {
					for (size_t i = 0; i < 3; i++) {
						if (control_allocator_status.unallocated_torque[i] > FLT_EPSILON) {
							saturation_positive(i) = true;

						} else if (control_allocator_status.unallocated_torque[i] < -FLT_EPSILON) {
							saturation_negative(i) = true;
						}
					}
				}

				// TODO: send the unallocated value directly for better anti-windup
				_rate_control.setSaturationStatus(saturation_positive, saturation_negative);
			}

			// run rate controller
			Vector3f torque_setpoint =
				_rate_control.update(rates, _rates_setpoint, angular_accel, dt, _maybe_landed || _landed);

			// apply low-pass filtering on yaw axis to reduce high frequency torque caused by rotor acceleration
			torque_setpoint(2) = _output_lpf_yaw.update(torque_setpoint(2), dt);

			// publish rate controller status
			rate_ctrl_status_s rate_ctrl_status{};
			_rate_control.getRateControlStatus(rate_ctrl_status);
			rate_ctrl_status.timestamp = hrt_absolute_time();
			_controller_status_pub.publish(rate_ctrl_status);

			// publish thrust and torque setpoints
			vehicle_thrust_setpoint_s vehicle_thrust_setpoint{};
			vehicle_torque_setpoint_s vehicle_torque_setpoint{};

			_thrust_setpoint.copyTo(vehicle_thrust_setpoint.xyz);
			vehicle_torque_setpoint.xyz[0] = PX4_ISFINITE(torque_setpoint(0)) ? torque_setpoint(0) : 0.f;
			vehicle_torque_setpoint.xyz[1] = PX4_ISFINITE(torque_setpoint(1)) ? torque_setpoint(1) : 0.f;
			vehicle_torque_setpoint.xyz[2] = PX4_ISFINITE(torque_setpoint(2)) ? torque_setpoint(2) : 0.f;

			// scale setpoints by battery status if enabled
			if (_param_mc_bat_scale_en.get()) {
				if (_battery_status_sub.updated()) {
					battery_status_s battery_status;

					if (_battery_status_sub.copy(&battery_status) && battery_status.connected && battery_status.scale > 0.f) {
						_battery_status_scale = battery_status.scale;
					}
				}

				if (_battery_status_scale > 0.f) {
					for (int i = 0; i < 3; i++) {
						vehicle_thrust_setpoint.xyz[i] = math::constrain(vehicle_thrust_setpoint.xyz[i] * _battery_status_scale, -1.f, 1.f);
						vehicle_torque_setpoint.xyz[i] = math::constrain(vehicle_torque_setpoint.xyz[i] * _battery_status_scale, -1.f, 1.f);
					}
				}
			}

			updateL1MomentHandoff(
				vehicle_torque_setpoint,
				angular_velocity,
				dt);

			updateL1ThrustHandoff(
				vehicle_thrust_setpoint,
				angular_velocity,
				dt);

			vehicle_thrust_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
			_vehicle_thrust_setpoint_pub.publish(vehicle_thrust_setpoint);

			vehicle_torque_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_torque_setpoint.timestamp = hrt_absolute_time();
			_vehicle_torque_setpoint_pub.publish(vehicle_torque_setpoint);

			updateActuatorControlsStatus(vehicle_torque_setpoint, dt);

		} else {
			/*
			 * Milestone 11A.1 keeps the active receiver lifecycle running even
			 * after the rates-control branch shuts down. This guarantees
			 * an explicit local-gate-loss reset and a final diagnostic
			 * without publishing any thrust or torque setpoint.
			 */
			vehicle_torque_setpoint_s last_vehicle_torque_setpoint{};

			for (int axis = 0; axis < 3; ++axis) {
				last_vehicle_torque_setpoint.xyz[axis] =
					_last_l1_local_torque[axis];
			}

			updateL1MomentHandoff(
				last_vehicle_torque_setpoint,
				angular_velocity,
				dt);

			vehicle_thrust_setpoint_s last_vehicle_thrust_setpoint{};
			last_vehicle_thrust_setpoint.xyz[2] =
				_last_l1_local_thrust_z;
			updateL1ThrustHandoff(
				last_vehicle_thrust_setpoint,
				angular_velocity,
				dt);
		}
	}

	perf_end(_loop_perf);
}

void MulticopterRateControl::updateL1MomentHandoff(
	vehicle_torque_setpoint_s &vehicle_torque_setpoint,
	const vehicle_angular_velocity_s &angular_velocity,
	float dt)
{
	for (int axis = 0; axis < 3; ++axis) {
		_last_l1_local_torque[axis] =
			vehicle_torque_setpoint.xyz[axis];
	}

	l1_quad::L1MomentHandoffInput input{};
	input.now = hrt_absolute_time();
	input.local_timestamp_sample =
		angular_velocity.timestamp_sample;
	input.dt_s = dt;

	for (int axis = 0; axis < 3; ++axis) {
		input.local_torque_setpoint[axis] =
			vehicle_torque_setpoint.xyz[axis];
	}

	const bool attitude_finite =
		PX4_ISFINITE(_vehicle_attitude.q[0])
		&& PX4_ISFINITE(_vehicle_attitude.q[1])
		&& PX4_ISFINITE(_vehicle_attitude.q[2])
		&& PX4_ISFINITE(_vehicle_attitude.q[3]);
	const std::uint64_t attitude_skew_us = absoluteDifference(
		_vehicle_attitude.timestamp_sample,
		angular_velocity.timestamp_sample);
	input.attitude_valid =
		_vehicle_attitude.timestamp_sample != 0
		&& attitude_finite
		&& attitude_skew_us <= kMaximumL1AttitudeSkewUs;

	if (input.attitude_valid) {
		const Quatf attitude_q{_vehicle_attitude.q};
		const Dcmf rotation_body_to_ned{attitude_q};
		input.tilt_rad = std::acos(
			math::constrain(
				rotation_body_to_ned(2, 2),
				-1.f,
				1.f));

	} else {
		input.tilt_rad =
			std::numeric_limits<float>::infinity();
	}

	input.body_rate_norm_rad_s =
		Vector3f{angular_velocity.xyz}.norm();
	input.request_updated = _l1_moment_request_updated;
	input.armed = _vehicle_control_mode.flag_armed;
	input.rates_control_enabled =
		_vehicle_control_mode.flag_control_rates_enabled;
	input.rotary_wing =
		_vehicle_status.vehicle_type
		== vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	input.landed = _landed;
	input.maybe_landed = _maybe_landed;

	input.request.timestamp = _l1_moment_correction.timestamp;
	input.request.timestamp_sample =
		_l1_moment_correction.timestamp_sample;
	input.request.sequence = _l1_moment_correction.sequence;
	input.request.schema_version =
		_l1_moment_correction.schema_version;
	input.request.activation_state =
		_l1_moment_correction.activation_state;
	input.request.ready = _l1_moment_correction.ready;
	input.request.shadow_only =
		_l1_moment_correction.shadow_only;
	input.request.apply_requested =
		_l1_moment_correction.apply_requested;
	input.request.flight_envelope_valid =
		_l1_moment_correction.flight_envelope_valid;
	input.request.observer_valid =
		_l1_moment_correction.observer_valid;
	input.request.timing_valid =
		_l1_moment_correction.timing_valid;
	input.request.authority_valid =
		_l1_moment_correction.authority_valid;
	input.request.body_frame_frd =
		_l1_moment_correction.body_frame_frd;
	input.request.units_n_m =
		_l1_moment_correction.units_n_m;

	for (int axis = 0; axis < 3; ++axis) {
		input.request.raw_correction_moment_n_m[axis] =
			_l1_moment_correction
				.raw_correction_moment_n_m[axis];
		input.request.correction_moment_n_m[axis] =
			_l1_moment_correction
				.correction_moment_n_m[axis];
		input.request.baseline_moment_n_m[axis] =
			_l1_moment_correction.baseline_moment_n_m[axis];
		input.request.proposed_moment_n_m[axis] =
			_l1_moment_correction.proposed_moment_n_m[axis];
		input.request.source_torque_setpoint[axis] =
			_l1_moment_correction.source_torque_setpoint[axis];
	}

	input.request.maximum_roll_pitch_correction_n_m =
		_l1_moment_correction
			.maximum_roll_pitch_correction_n_m;
	input.request.maximum_yaw_correction_n_m =
		_l1_moment_correction.maximum_yaw_correction_n_m;

	_l1_moment_output =
		_l1_moment_handoff.update(input);

	/*
	 * Milestone 12B applies only the receiver-limited roll/pitch
	 * normalized delta. Yaw remains exact stock. On every rejected,
	 * stale, or locally ineligible cycle the handoff returns the
	 * unmodified local PX4 torque setpoint immediately.
	 */
	for (int axis = 0; axis < 3; ++axis) {
		vehicle_torque_setpoint.xyz[axis] =
			_l1_moment_output.output_torque_setpoint[axis];
	}

	publishL1MomentHandoffDiagnostic(
		input.now,
		_l1_moment_output.receiver_reset);
	_l1_moment_request_updated = false;
}

void MulticopterRateControl::updateL1ThrustHandoff(
	vehicle_thrust_setpoint_s &vehicle_thrust_setpoint,
	const vehicle_angular_velocity_s &angular_velocity,
	float dt)
{
	_last_l1_local_thrust_z = vehicle_thrust_setpoint.xyz[2];

	l1_quad::L1ThrustHandoffInput input{};
	input.now = hrt_absolute_time();
	input.local_timestamp_sample =
		angular_velocity.timestamp_sample;
	input.local_thrust_z = vehicle_thrust_setpoint.xyz[2];
	input.dt_s = dt;

	const bool attitude_finite =
		PX4_ISFINITE(_vehicle_attitude.q[0])
		&& PX4_ISFINITE(_vehicle_attitude.q[1])
		&& PX4_ISFINITE(_vehicle_attitude.q[2])
		&& PX4_ISFINITE(_vehicle_attitude.q[3]);
	const std::uint64_t attitude_skew_us = absoluteDifference(
		_vehicle_attitude.timestamp_sample,
		angular_velocity.timestamp_sample);
	input.attitude_valid =
		_vehicle_attitude.timestamp_sample != 0
		&& attitude_finite
		&& attitude_skew_us <= kMaximumL1AttitudeSkewUs;

	if (input.attitude_valid) {
		const Quatf attitude_q{_vehicle_attitude.q};
		const Dcmf rotation_body_to_ned{attitude_q};
		input.tilt_rad = std::acos(
			math::constrain(
				rotation_body_to_ned(2, 2),
				-1.f,
				1.f));

	} else {
		input.tilt_rad =
			std::numeric_limits<float>::infinity();
	}

	input.body_rate_norm_rad_s =
		Vector3f{angular_velocity.xyz}.norm();
	input.request_updated = _l1_request_updated;
	input.armed = _vehicle_control_mode.flag_armed;
	input.rates_control_enabled =
		_vehicle_control_mode.flag_control_rates_enabled;
	input.rotary_wing =
		_vehicle_status.vehicle_type
		== vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	input.landed = _landed;
	input.maybe_landed = _maybe_landed;

	input.request.timestamp =
		_l1_thrust_correction.timestamp;
	input.request.timestamp_sample =
		_l1_thrust_correction.timestamp_sample;
	input.request.sequence =
		_l1_thrust_correction.sequence;
	input.request.schema_version =
		_l1_thrust_correction.schema_version;
	input.request.activation_state =
		_l1_thrust_correction.activation_state;
	input.request.ready =
		_l1_thrust_correction.ready;
	input.request.thrust_only =
		_l1_thrust_correction.thrust_only;
	input.request.apply_requested =
		_l1_thrust_correction.apply_requested;
	input.request.flight_envelope_valid =
		_l1_thrust_correction.flight_envelope_valid;
	input.request.observer_valid =
		_l1_thrust_correction.observer_valid;
	input.request.timing_valid =
		_l1_thrust_correction.timing_valid;
	input.request.authority_valid =
		_l1_thrust_correction.authority_valid;
	input.request.correction_n =
		_l1_thrust_correction.correction_n;
	input.request.thrust_z_delta =
		_l1_thrust_correction.thrust_z_delta;
	input.request.source_thrust_z =
		_l1_thrust_correction.source_thrust_z;
	input.request.proposed_thrust_z =
		_l1_thrust_correction.proposed_thrust_z;
	input.request.maximum_correction_n =
		_l1_thrust_correction.maximum_correction_n;
	input.request.maximum_slew_rate_n_per_s =
		_l1_thrust_correction.maximum_slew_rate_n_per_s;

	_l1_handoff_output = _l1_thrust_handoff.update(input);

	/*
	 * Milestone 11A.1 applies only the independently limited receiver
	 * body-z delta. mc_rate_control remains the sole publisher of
	 * vehicle_thrust_setpoint; roll, pitch, and yaw are unchanged.
	 */
	vehicle_thrust_setpoint.xyz[2] =
		_l1_handoff_output.output_thrust_z;

	publishL1HandoffDiagnostic(
		input.now,
		_l1_handoff_output.receiver_reset);
	_l1_request_updated = false;
}

void MulticopterRateControl::publishL1HandoffDiagnostic(
	hrt_abstime now,
	bool force)
{
	constexpr hrt_abstime publish_interval_us = 20_ms;

	if (!force
	    && _last_l1_handoff_debug_publish != 0
	    && now - _last_l1_handoff_debug_publish
	    < publish_interval_us) {
		return;
	}

	debug_array_s message{};
	message.timestamp = now;
	message.id = l1_quad::kHandoffDebugArrayId;
	std::memcpy(
		message.name,
		l1_quad::kHandoffDebugArrayName,
		sizeof(l1_quad::kHandoffDebugArrayName));

	constexpr std::size_t schema_count =
		static_cast<std::size_t>(
			l1_quad::HandoffDebugIndex::Count);
	static_assert(
		schema_count <= debug_array_s::ARRAY_SIZE,
		"L1 handoff schema exceeds debug_array capacity");

	auto set = [&message](
		l1_quad::HandoffDebugIndex index,
		float value) {
		message.data[static_cast<std::size_t>(index)] = value;
	};

	l1_quad::L1ThrustHandoffRequest request{};
	request.timestamp = _l1_thrust_correction.timestamp;
	request.timestamp_sample =
		_l1_thrust_correction.timestamp_sample;
	request.sequence = _l1_thrust_correction.sequence;
	request.schema_version =
		_l1_thrust_correction.schema_version;
	request.activation_state =
		_l1_thrust_correction.activation_state;
	request.ready = _l1_thrust_correction.ready;
	request.thrust_only =
		_l1_thrust_correction.thrust_only;
	request.apply_requested =
		_l1_thrust_correction.apply_requested;
	request.flight_envelope_valid =
		_l1_thrust_correction.flight_envelope_valid;
	request.observer_valid =
		_l1_thrust_correction.observer_valid;
	request.timing_valid =
		_l1_thrust_correction.timing_valid;
	request.authority_valid =
		_l1_thrust_correction.authority_valid;
	request.correction_n =
		_l1_thrust_correction.correction_n;
	request.thrust_z_delta =
		_l1_thrust_correction.thrust_z_delta;
	request.source_thrust_z =
		_l1_thrust_correction.source_thrust_z;
	request.proposed_thrust_z =
		_l1_thrust_correction.proposed_thrust_z;
	request.maximum_correction_n =
		_l1_thrust_correction.maximum_correction_n;
	request.maximum_slew_rate_n_per_s =
		_l1_thrust_correction.maximum_slew_rate_n_per_s;

	set(
		l1_quad::HandoffDebugIndex::SchemaVersion,
		l1_quad::kHandoffDebugSchemaVersion);
	set(
		l1_quad::HandoffDebugIndex::RequestSchemaVersion,
		static_cast<float>(request.schema_version));
	set(
		l1_quad::HandoffDebugIndex::RequestReceived,
		_l1_handoff_output.request_received ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestUpdated,
		_l1_handoff_output.request_updated ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::Fresh,
		_l1_handoff_output.fresh ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::SequenceValid,
		_l1_handoff_output.sequence_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::SampleValid,
		_l1_handoff_output.sample_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::Finite,
		_l1_handoff_output.finite ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::SourceFlagsValid,
		_l1_handoff_output.source_flags_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::BoundsValid,
		_l1_handoff_output.bounds_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::SignValid,
		_l1_handoff_output.sign_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::IdentityValid,
		_l1_handoff_output.identity_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::BaseMatch,
		_l1_handoff_output.base_match ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::LocalEligible,
		_l1_handoff_output.local_eligible ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::CandidateInMargin,
		_l1_handoff_output.candidate_in_margin ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::Accepted,
		_l1_handoff_output.accepted ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::ApplicationEnabled,
		_l1_handoff_output.application_enabled ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::ApplyRequested,
		_l1_handoff_output.apply_requested ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::CorrectionApplied,
		_l1_handoff_output.correction_applied ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::Armed,
		_vehicle_control_mode.flag_armed ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RatesControlEnabled,
		_vehicle_control_mode.flag_control_rates_enabled
		? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::Landed,
		_landed ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::MaybeLanded,
		_maybe_landed ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestReady,
		request.ready ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestThrustOnly,
		request.thrust_only ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestEnvelopeValid,
		request.flight_envelope_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestObserverValid,
		request.observer_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestTimingValid,
		request.timing_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestAuthorityValid,
		request.authority_valid ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::RequestAgeMs,
		_l1_handoff_output.request_age_ms);
	set(
		l1_quad::HandoffDebugIndex::SampleSkewMs,
		_l1_handoff_output.sample_skew_ms);
	set(
		l1_quad::HandoffDebugIndex::BaseError,
		_l1_handoff_output.base_error);
	set(
		l1_quad::HandoffDebugIndex::CorrectionN,
		request.correction_n);
	set(
		l1_quad::HandoffDebugIndex::RequestedDeltaZ,
		request.thrust_z_delta);
	set(
		l1_quad::HandoffDebugIndex::SourceThrustZ,
		request.source_thrust_z);
	set(
		l1_quad::HandoffDebugIndex::LocalThrustZ,
		_last_l1_local_thrust_z);
	set(
		l1_quad::HandoffDebugIndex::SourceProposedThrustZ,
		request.proposed_thrust_z);
	set(
		l1_quad::HandoffDebugIndex::LocalCandidateThrustZ,
		_l1_handoff_output.candidate_thrust_z);
	set(
		l1_quad::HandoffDebugIndex::OutputThrustZ,
		_l1_handoff_output.output_thrust_z);
	set(
		l1_quad::HandoffDebugIndex::AppliedDeltaZ,
		_l1_handoff_output.applied_delta_z);
	set(
		l1_quad::HandoffDebugIndex::RequestMaximumCorrectionN,
		request.maximum_correction_n);
	set(
		l1_quad::HandoffDebugIndex::
			RequestMaximumSlewRateNPerS,
		request.maximum_slew_rate_n_per_s);
	set(
		l1_quad::HandoffDebugIndex::RequestSequence,
		static_cast<float>(request.sequence));
	set(
		l1_quad::HandoffDebugIndex::LastAcceptedSequence,
		static_cast<float>(
			_l1_thrust_handoff.lastAcceptedSequence()));
	set(
		l1_quad::HandoffDebugIndex::RequestCycles,
		static_cast<float>(
			_l1_thrust_handoff.requestCycles()));
	set(
		l1_quad::HandoffDebugIndex::AcceptedCycles,
		static_cast<float>(
			_l1_thrust_handoff.acceptedCycles()));
	set(
		l1_quad::HandoffDebugIndex::RejectedCycles,
		static_cast<float>(
			_l1_thrust_handoff.rejectedCycles()));
	set(
		l1_quad::HandoffDebugIndex::LocalGateEntryEvents,
		static_cast<float>(
			_l1_thrust_handoff.localGateEntryEvents()));
	set(
		l1_quad::HandoffDebugIndex::LocalGateExitEvents,
		static_cast<float>(
			_l1_thrust_handoff.localGateExitEvents()));
	set(
		l1_quad::HandoffDebugIndex::ReceiverResetEvents,
		static_cast<float>(
			_l1_thrust_handoff.receiverResetEvents()));
	set(
		l1_quad::HandoffDebugIndex::ReceiverResetThisCycle,
		_l1_handoff_output.receiver_reset ? 1.f : 0.f);
	set(
		l1_quad::HandoffDebugIndex::ResetReason,
		static_cast<float>(
			static_cast<std::uint8_t>(
				_l1_handoff_output.reset_reason)));
	set(
		l1_quad::HandoffDebugIndex::TiltRad,
		_l1_handoff_output.tilt_rad);
	set(
		l1_quad::HandoffDebugIndex::BodyRateNormRadS,
		_l1_handoff_output.body_rate_norm_rad_s);
	set(
		l1_quad::HandoffDebugIndex::ReceiverLimitedCorrectionN,
		_l1_handoff_output.receiver_limited_correction_n);
	set(
		l1_quad::HandoffDebugIndex::ReceiverTargetDeltaZ,
		_l1_handoff_output.receiver_target_delta_z);
	set(
		l1_quad::HandoffDebugIndex::ReceiverAppliedCorrectionN,
		_l1_handoff_output.receiver_applied_correction_n);
	set(
		l1_quad::HandoffDebugIndex::DirectApplicationCycles,
		static_cast<float>(
			_l1_thrust_handoff.directApplicationCycles()));

	if (_l1_handoff_debug_pub.publish(message)) {
		++_l1_handoff_debug_publications;

	} else {
		++_l1_handoff_debug_failures;
	}

	_last_l1_handoff_debug_publish = now;
}

void MulticopterRateControl::publishL1MomentHandoffDiagnostic(
	hrt_abstime now,
	bool force)
{
	constexpr hrt_abstime publish_interval_us = 20_ms;

	if (!force
	    && _last_l1_moment_debug_publish != 0
	    && now - _last_l1_moment_debug_publish
	    < publish_interval_us) {
		return;
	}

	debug_array_s message{};
	message.timestamp = now;
	message.id = l1_quad::kMomentHandoffDebugArrayId;
	std::memcpy(
		message.name,
		l1_quad::kMomentHandoffDebugArrayName,
		sizeof(l1_quad::kMomentHandoffDebugArrayName));

	constexpr std::size_t schema_count =
		static_cast<std::size_t>(
			l1_quad::MomentHandoffDebugIndex::Count);
	static_assert(
		schema_count <= debug_array_s::ARRAY_SIZE,
		"L1 moment handoff schema exceeds debug_array capacity");

	auto set = [&message](
		l1_quad::MomentHandoffDebugIndex index,
		float value) {
		message.data[static_cast<std::size_t>(index)] = value;
	};

	const auto &request = _l1_moment_correction;
	const auto &output = _l1_moment_output;
	const auto &parameters = _l1_moment_handoff.parameters();

	set(
		l1_quad::MomentHandoffDebugIndex::SchemaVersion,
		l1_quad::kMomentHandoffDebugSchemaVersion);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestSchemaVersion,
		static_cast<float>(request.schema_version));
	set(
		l1_quad::MomentHandoffDebugIndex::RequestReceived,
		output.request_received ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestUpdated,
		output.request_updated ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::Fresh,
		output.fresh ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::SequenceValid,
		output.sequence_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::SampleValid,
		output.sample_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::Finite,
		output.finite ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::SourceFlagsValid,
		output.source_flags_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::BoundsValid,
		output.bounds_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::ClampIdentityValid,
		output.clamp_identity_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::ProposalIdentityValid,
		output.proposal_identity_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::BaseMatch,
		output.base_match ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::AttitudeValid,
		output.attitude_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::TiltValid,
		output.tilt_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::BodyRateValid,
		output.body_rate_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::LocalEligible,
		output.local_eligible ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::Accepted,
		output.accepted ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::ApplicationEnabled,
		output.application_enabled ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::ApplyRequested,
		output.apply_requested ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::CorrectionApplied,
		output.correction_applied ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestReady,
		request.ready ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestShadowOnly,
		request.shadow_only ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestEnvelopeValid,
		request.flight_envelope_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestObserverValid,
		request.observer_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestTimingValid,
		request.timing_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestAuthorityValid,
		request.authority_valid ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestBodyFrameFrd,
		request.body_frame_frd ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestUnitsNm,
		request.units_n_m ? 1.f : 0.f);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestAgeMs,
		output.request_age_ms);
	set(
		l1_quad::MomentHandoffDebugIndex::SampleSkewMs,
		output.sample_skew_ms);
	set(
		l1_quad::MomentHandoffDebugIndex::BaseError,
		output.base_error);
	set(
		l1_quad::MomentHandoffDebugIndex::TiltRad,
		output.tilt_rad);
	set(
		l1_quad::MomentHandoffDebugIndex::BodyRateNormRadS,
		output.body_rate_norm_rad_s);
	set(
		l1_quad::MomentHandoffDebugIndex::RawRollMomentNm,
		request.raw_correction_moment_n_m[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::RawPitchMomentNm,
		request.raw_correction_moment_n_m[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::RawYawMomentNm,
		request.raw_correction_moment_n_m[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::TransportRollMomentNm,
		request.correction_moment_n_m[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::TransportPitchMomentNm,
		request.correction_moment_n_m[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::TransportYawMomentNm,
		request.correction_moment_n_m[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::AppliedRollMomentNm,
		output.receiver_applied_moment_n_m[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::AppliedPitchMomentNm,
		output.receiver_applied_moment_n_m[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::AppliedYawMomentNm,
		output.receiver_applied_moment_n_m[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::NormalizedRollTorque,
		output.normalized_torque_correction[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::NormalizedPitchTorque,
		output.normalized_torque_correction[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::NormalizedYawTorque,
		output.normalized_torque_correction[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::LocalTorqueX,
		_last_l1_local_torque[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::LocalTorqueY,
		_last_l1_local_torque[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::LocalTorqueZ,
		_last_l1_local_torque[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::OutputTorqueX,
		output.output_torque_setpoint[0]);
	set(
		l1_quad::MomentHandoffDebugIndex::OutputTorqueY,
		output.output_torque_setpoint[1]);
	set(
		l1_quad::MomentHandoffDebugIndex::OutputTorqueZ,
		output.output_torque_setpoint[2]);
	set(
		l1_quad::MomentHandoffDebugIndex::OutputError,
		output.output_error);
	set(
		l1_quad::MomentHandoffDebugIndex::
			MaximumAppliedRollPitchMomentNm,
		parameters.maximum_applied_roll_pitch_moment_n_m);
	set(
		l1_quad::MomentHandoffDebugIndex::
			MaximumAppliedNormalizedTorque,
		parameters.maximum_applied_normalized_torque);
	set(
		l1_quad::MomentHandoffDebugIndex::RequestSequence,
		static_cast<float>(request.sequence));
	set(
		l1_quad::MomentHandoffDebugIndex::AcceptedCycles,
		static_cast<float>(
			_l1_moment_handoff.acceptedCycles()));
	set(
		l1_quad::MomentHandoffDebugIndex::RejectedCycles,
		static_cast<float>(
			_l1_moment_handoff.rejectedCycles()));

	if (_l1_moment_debug_pub.publish(message)) {
		++_l1_moment_debug_publications;

	} else {
		++_l1_moment_debug_failures;
	}

	_last_l1_moment_debug_publish = now;
}

int MulticopterRateControl::print_status()
{
	PX4_INFO("L1 thrust handoff milestone 11A.1: near-zero-safe active thrust, application_enabled=1 max_authority=0.05N");
	PX4_INFO("L1 handoff self-test pass=%d checks=%u failures=%u max_error=%.6g",
		 _l1_handoff_self_test.passed,
		 (unsigned)_l1_handoff_self_test.checks,
		 (unsigned)_l1_handoff_self_test.failures,
		 (double)_l1_handoff_self_test.maximum_error);
	PX4_INFO("L1 request schema/sequence=%u/%u received/updated/fresh/seq/sample=%d/%d/%d/%d/%d",
		 (unsigned)_l1_thrust_correction.schema_version,
		 (unsigned)_l1_thrust_correction.sequence,
		 _l1_handoff_output.request_received,
		 _l1_handoff_output.request_updated,
		 _l1_handoff_output.fresh,
		 _l1_handoff_output.sequence_valid,
		 _l1_handoff_output.sample_valid);
	PX4_INFO("L1 validation flags/source/bounds/sign/identity/base/local/margin/accepted=%d/%d/%d/%d/%d/%d/%d/%d/%d",
		 _l1_handoff_output.finite,
		 _l1_handoff_output.source_flags_valid,
		 _l1_handoff_output.bounds_valid,
		 _l1_handoff_output.sign_valid,
		 _l1_handoff_output.identity_valid,
		 _l1_handoff_output.base_match,
		 _l1_handoff_output.local_eligible,
		 _l1_handoff_output.candidate_in_margin,
		 _l1_handoff_output.accepted);
	PX4_INFO("L1 values requested/limited/applied_N=[%.6f %.6f %.6f] requested/target/applied_delta=[%.6f %.6f %.6f] local/output=[%.6f %.6f]",
		 (double)_l1_thrust_correction.correction_n,
		 (double)_l1_handoff_output.receiver_limited_correction_n,
		 (double)_l1_handoff_output.receiver_applied_correction_n,
		 (double)_l1_thrust_correction.thrust_z_delta,
		 (double)_l1_handoff_output.receiver_target_delta_z,
		 (double)_l1_handoff_output.applied_delta_z,
		 (double)_last_l1_local_thrust_z,
		 (double)_l1_handoff_output.output_thrust_z);
	PX4_INFO("L1 safety tilt/rate=[%.4f %.4f] valid[attitude/tilt/rate]=%d/%d/%d slew_limited=%d",
		 (double)_l1_handoff_output.tilt_rad,
		 (double)_l1_handoff_output.body_rate_norm_rad_s,
		 _l1_handoff_output.attitude_valid,
		 _l1_handoff_output.tilt_valid,
		 _l1_handoff_output.body_rate_valid,
		 _l1_handoff_output.application_slew_limited);
	PX4_INFO("L1 lifecycle eligible/entered/lost/reset/reason=%d/%d/%d/%d/%u entries/exits/local_resets/receiver_resets=%llu/%llu/%llu/%llu",
		 _l1_handoff_output.local_eligible,
		 _l1_handoff_output.local_gate_entered,
		 _l1_handoff_output.local_gate_lost,
		 _l1_handoff_output.receiver_reset,
		 (unsigned)static_cast<std::uint8_t>(
			 _l1_handoff_output.reset_reason),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.localGateEntryEvents()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.localGateExitEvents()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.localGateResetEvents()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.receiverResetEvents()));
	PX4_INFO("L1 counters request/accepted/rejected/stale/sequence/sample/base/direct_apply=%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu debug_pub/fail=%llu/%llu",
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.requestCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.acceptedCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.rejectedCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.staleCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.sequenceRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.sampleRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.baseMismatchCycles()),
		 static_cast<unsigned long long>(
			 _l1_thrust_handoff.directApplicationCycles()),
		 static_cast<unsigned long long>(
			 _l1_handoff_debug_publications),
		 static_cast<unsigned long long>(
			 _l1_handoff_debug_failures));
	PX4_INFO("L1 moment active milestone 12B: application_enabled=%d apply_requested=%d correction_applied=%d candidate_margin=%d output_error=%.9f",
		 _l1_moment_output.application_enabled,
		 _l1_moment_output.apply_requested,
		 _l1_moment_output.correction_applied,
		 _l1_moment_output.candidate_in_margin,
		 (double)_l1_moment_output.output_error);
	PX4_INFO("L1 moment request schema/sequence=%u/%u received/updated/fresh/seq/sample=%d/%d/%d/%d/%d accepted=%d",
		 (unsigned)_l1_moment_correction.schema_version,
		 (unsigned)_l1_moment_correction.sequence,
		 _l1_moment_output.request_received,
		 _l1_moment_output.request_updated,
		 _l1_moment_output.fresh,
		 _l1_moment_output.sequence_valid,
		 _l1_moment_output.sample_valid,
		 _l1_moment_output.accepted);
	PX4_INFO("L1 moment validation flags/source/bounds/clamp/proposal/base/local=%d/%d/%d/%d/%d/%d/%d frame_frd=%d units_Nm=%d",
		 _l1_moment_output.finite,
		 _l1_moment_output.source_flags_valid,
		 _l1_moment_output.bounds_valid,
		 _l1_moment_output.clamp_identity_valid,
		 _l1_moment_output.proposal_identity_valid,
		 _l1_moment_output.base_match,
		 _l1_moment_output.local_eligible,
		 _l1_moment_correction.body_frame_frd,
		 _l1_moment_correction.units_n_m);
	PX4_INFO("L1 moment physical raw=[%.6f %.6f %.6f] transport=[%.6f %.6f %.6f] target=[%.7f %.7f %.7f] applied=[%.7f %.7f %.7f]Nm",
		 (double)_l1_moment_correction.raw_correction_moment_n_m[0],
		 (double)_l1_moment_correction.raw_correction_moment_n_m[1],
		 (double)_l1_moment_correction.raw_correction_moment_n_m[2],
		 (double)_l1_moment_correction.correction_moment_n_m[0],
		 (double)_l1_moment_correction.correction_moment_n_m[1],
		 (double)_l1_moment_correction.correction_moment_n_m[2],
		 (double)_l1_moment_output.receiver_target_moment_n_m[0],
		 (double)_l1_moment_output.receiver_target_moment_n_m[1],
		 (double)_l1_moment_output.receiver_target_moment_n_m[2],
		 (double)_l1_moment_output.receiver_applied_moment_n_m[0],
		 (double)_l1_moment_output.receiver_applied_moment_n_m[1],
		 (double)_l1_moment_output.receiver_applied_moment_n_m[2]);
	PX4_INFO("L1 moment normalized_delta=[%.9f %.9f %.9f] local/output=[%.6f %.6f %.6f]/[%.6f %.6f %.6f] slew_limited=%d",
		 (double)_l1_moment_output.normalized_torque_correction[0],
		 (double)_l1_moment_output.normalized_torque_correction[1],
		 (double)_l1_moment_output.normalized_torque_correction[2],
		 (double)_last_l1_local_torque[0],
		 (double)_last_l1_local_torque[1],
		 (double)_last_l1_local_torque[2],
		 (double)_l1_moment_output.output_torque_setpoint[0],
		 (double)_l1_moment_output.output_torque_setpoint[1],
		 (double)_l1_moment_output.output_torque_setpoint[2],
		 _l1_moment_output.application_slew_limited);
	PX4_INFO("L1 moment safety tilt/rate=[%.4f %.4f] valid[attitude/tilt/rate/dt]=%d/%d/%d/%d reset/reason=%d/%u",
		 (double)_l1_moment_output.tilt_rad,
		 (double)_l1_moment_output.body_rate_norm_rad_s,
		 _l1_moment_output.attitude_valid,
		 _l1_moment_output.tilt_valid,
		 _l1_moment_output.body_rate_valid,
		 _l1_moment_output.dt_valid,
		 _l1_moment_output.receiver_reset,
		 (unsigned)static_cast<std::uint8_t>(
			 _l1_moment_output.reset_reason));
	PX4_INFO("L1 moment age/skew/base_error=[%.3f %.3f %.6f] counters request/accepted/rejected/stale/sequence/sample/base/validation/apply/reset/margin/slew=%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu debug_pub/fail=%llu/%llu",
		 (double)_l1_moment_output.request_age_ms,
		 (double)_l1_moment_output.sample_skew_ms,
		 (double)_l1_moment_output.base_error,
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.requestCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.acceptedCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.rejectedCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.staleCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.sequenceRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.sampleRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.baseMismatchCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.validationRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.directApplicationCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.receiverResetEvents()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.marginRejectCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_handoff.slewLimitedCycles()),
		 static_cast<unsigned long long>(
			 _l1_moment_debug_publications),
		 static_cast<unsigned long long>(
			 _l1_moment_debug_failures));

	perf_print_counter(_loop_perf);
	return 0;
}

void MulticopterRateControl::updateActuatorControlsStatus(const vehicle_torque_setpoint_s &vehicle_torque_setpoint,
		float dt)
{
	for (int i = 0; i < 3; i++) {
		_control_energy[i] += vehicle_torque_setpoint.xyz[i] * vehicle_torque_setpoint.xyz[i] * dt;
	}

	_energy_integration_time += dt;

	if (_energy_integration_time > 500e-3f) {

		actuator_controls_status_s status;
		status.timestamp = vehicle_torque_setpoint.timestamp;

		for (int i = 0; i < 3; i++) {
			status.control_power[i] = _control_energy[i] / _energy_integration_time;
			_control_energy[i] = 0.f;
		}

		_actuator_controls_status_pub.publish(status);
		_energy_integration_time = 0.f;
	}
}

int MulticopterRateControl::task_spawn(int argc, char *argv[])
{
	bool vtol = false;

	if (argc > 1) {
		if (strcmp(argv[1], "vtol") == 0) {
			vtol = true;
		}
	}

	MulticopterRateControl *instance = new MulticopterRateControl(vtol);

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int MulticopterRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MulticopterRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
This implements the multicopter rate controller. It takes rate setpoints (in acro mode
via `manual_control_setpoint` topic) as inputs and outputs actuator control messages.

The controller has a PID loop for angular rate error.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int mc_rate_control_main(int argc, char *argv[])
{
	return ModuleBase::main(MulticopterRateControl::desc, argc, argv);
}
