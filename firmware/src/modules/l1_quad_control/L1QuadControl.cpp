/****************************************************************************
 *
 *   Copyright (c) 2026 L1 Quadrotor Project Contributors.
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
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 *
 ****************************************************************************/

#include "L1QuadControl.hpp"

#include <px4_platform_common/log.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdio>
#include <cstring>

using namespace time_literals;

ModuleBase::Descriptor L1QuadControl::desc{task_spawn, custom_command, print_usage};

namespace
{

constexpr float kMinimumValidDtS = 0.002f;
constexpr float kMaximumValidDtS = 0.0065f;
constexpr float kMaximumAngularVelocityAgeMs = 20.f;
constexpr float kMaximumAttitudeAgeMs = 20.f;
constexpr float kMaximumLocalPositionAgeMs = 100.f;
constexpr float kMaximumLandDetectorAgeMs = 2000.f;
constexpr float kMaximumAllocatorAgeMs = 200.f;
constexpr float kMaximumAttitudeRateSkewMs = 20.f;
constexpr float kMaximumPositionRateSkewMs = 100.f;
constexpr float kMaximumMotorAgeMs = 20.f;
constexpr float kMaximumMotorRateSkewMs = 12.f;
constexpr float kMaximumSetpointAgeMs = 20.f;
constexpr float kMaximumSetpointPairSkewMs = 4.f;
constexpr float kMaximumSetpointRateSkewMs = 12.f;
constexpr hrt_abstime kReportIntervalUs = 1_s;
constexpr hrt_abstime kDiagnosticPublishIntervalUs = 20_ms;
constexpr float kLiveL1DtS = 0.004f;
constexpr std::uint8_t kL1ThrustCorrectionSchemaVersion = 1;
constexpr std::uint8_t kL1MomentCorrectionSchemaVersion = 2;
constexpr float kMaximumTransportRollPitchMomentNm = 0.020f;
constexpr float kMaximumTransportYawMomentNm = 0.005f;
static_assert(
	actuator_motors_s::NUM_CONTROLS >= l1_quad::kX500MotorCount,
	"actuator_motors must expose at least four x500 motor controls");

l1_quad::ActivationParameters activationParameters()
{
	l1_quad::ActivationParameters parameters{};
	parameters.airborne_qualification_s = 1.f;
	parameters.shadow_qualification_s = 0.5f;
	return parameters;
}

l1_quad::NativeL1Parameters liveL1Parameters()
{
	l1_quad::NativeL1Parameters parameters{};
	parameters.enabled = false;
	parameters.dt_s = kLiveL1DtS;
	parameters.max_adaptive_thrust_n = 1.f;
	parameters.max_adaptive_roll_pitch_moment_n_m = 0.f;
	parameters.max_adaptive_yaw_moment_n_m = 0.f;
	return parameters;
}

} // namespace

L1QuadControl::L1QuadControl() :
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_activation_state_machine(activationParameters()),
	_live_l1_adaptive(
		l1_quad::NativeVehicleParameters{},
		liveL1Parameters()),
	_input_l1_adaptive(
		l1_quad::NativeVehicleParameters{},
		liveL1Parameters())
{
}

L1QuadControl::~L1QuadControl()
{
	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);
}

bool L1QuadControl::init()
{
	_l1_self_test = l1_quad::NativeL1Adaptive::runSelfTest();

	if (!_l1_self_test.passed) {
		PX4_ERR("native 400 Hz L1 self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_l1_self_test.checks,
			(unsigned)_l1_self_test.failures,
			(double)_l1_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native 400 Hz L1 self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_l1_self_test.checks,
		 (double)_l1_self_test.maximum_error);

	_geometric_self_test = l1_quad::NativeGeometricController::runSelfTest();

	if (!_geometric_self_test.passed) {
		PX4_ERR("native geometric self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_geometric_self_test.checks,
			(unsigned)_geometric_self_test.failures,
			(double)_geometric_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native geometric self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_geometric_self_test.checks,
		 (double)_geometric_self_test.maximum_error);

	_live_shadow_self_test =
		l1_quad::NativeLiveShadowBridge::runSelfTest();

	if (!_live_shadow_self_test.passed) {
		PX4_ERR("native live-shadow bridge self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_live_shadow_self_test.checks,
			(unsigned)_live_shadow_self_test.failures,
			(double)_live_shadow_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native live-shadow bridge self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_live_shadow_self_test.checks,
		 (double)_live_shadow_self_test.maximum_error);

	_motor_wrench_self_test =
		l1_quad::Px4MotorWrenchBridge::runSelfTest();

	if (!_motor_wrench_self_test.passed) {
		PX4_ERR("native PX4 motor-wrench self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_motor_wrench_self_test.checks,
			(unsigned)_motor_wrench_self_test.failures,
			(double)_motor_wrench_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native PX4 motor-wrench self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_motor_wrench_self_test.checks,
		 (double)_motor_wrench_self_test.maximum_error);

	_flight_envelope_self_test =
		l1_quad::FlightEnvelope::runSelfTest();

	if (!_flight_envelope_self_test.passed) {
		PX4_ERR("native flight-envelope self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_flight_envelope_self_test.checks,
			(unsigned)_flight_envelope_self_test.failures,
			(double)_flight_envelope_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native flight-envelope self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_flight_envelope_self_test.checks,
		 (double)_flight_envelope_self_test.maximum_error);

	_prospective_thrust_self_test =
		l1_quad::ProspectiveThrustMapper::runSelfTest();

	if (!_prospective_thrust_self_test.passed) {
		PX4_ERR("native prospective-thrust self-test failed: checks=%u failures=%u max_error=%.6g",
			(unsigned)_prospective_thrust_self_test.checks,
			(unsigned)_prospective_thrust_self_test.failures,
			(double)_prospective_thrust_self_test.maximum_error);
		return false;
	}

	PX4_INFO("native prospective-thrust self-test passed: checks=%u max_error=%.6g",
		 (unsigned)_prospective_thrust_self_test.checks,
		 (double)_prospective_thrust_self_test.maximum_error);

	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("vehicle_angular_velocity callback registration failed");
		return false;
	}

	PX4_INFO("native milestone 12B initialized; active thrust retained; tiny roll/pitch moment requests enabled; yaw request=0");
	return true;
}

void L1QuadControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);
	perf_count(_loop_interval_perf);

	vehicle_angular_velocity_s angular_velocity{};

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {
		_vehicle_attitude_sub.update(&_vehicle_attitude);
		_vehicle_local_position_sub.update(&_vehicle_local_position);
		_home_position_sub.update(&_home_position);
		_vehicle_status_sub.update(&_vehicle_status);
		_vehicle_land_detected_sub.update(&_vehicle_land_detected);
		_control_allocator_status_sub.update(&_control_allocator_status);
		_actuator_motors_sub.update(&_actuator_motors);
		_vehicle_thrust_setpoint_sub.update(
			&_vehicle_thrust_setpoint);
		_vehicle_torque_setpoint_sub.update(
			&_vehicle_torque_setpoint);

		updateDiagnostics(angular_velocity);
	}

	perf_end(_loop_perf);
}

void L1QuadControl::updateDiagnostics(const vehicle_angular_velocity_s &angular_velocity)
{
	const hrt_abstime now = hrt_absolute_time();

	if (_first_sample_time == 0) {
		_first_sample_time = now;
		_last_report_time = now;
	}

	++_sample_count;

	float dt_s = 0.f;
	_timestamp_monotonic = true;

	if (_last_angular_velocity_sample != 0) {
		if (angular_velocity.timestamp_sample > _last_angular_velocity_sample) {
			dt_s = static_cast<float>(angular_velocity.timestamp_sample - _last_angular_velocity_sample) * 1e-6f;
			_sum_dt_s += static_cast<double>(dt_s);
			++_dt_sample_count;

			if (_dt_sample_count == 1) {
				_minimum_dt_s = dt_s;
				_maximum_dt_s = dt_s;

			} else {
				_minimum_dt_s = std::min(_minimum_dt_s, dt_s);
				_maximum_dt_s = std::max(_maximum_dt_s, dt_s);
			}

		} else {
			_timestamp_monotonic = false;
			++_timestamp_regression_count;
		}
	}

	if (_vehicle_attitude.timestamp_sample != 0 && _last_attitude_sample != 0
	    && _vehicle_attitude.timestamp_sample < _last_attitude_sample) {
		_timestamp_monotonic = false;
		++_timestamp_regression_count;
	}

	if (_vehicle_local_position.timestamp_sample != 0 && _last_local_position_sample != 0
	    && _vehicle_local_position.timestamp_sample < _last_local_position_sample) {
		_timestamp_monotonic = false;
		++_timestamp_regression_count;
	}

	if (_actuator_motors.timestamp_sample != 0 && _last_motor_sample != 0
	    && _actuator_motors.timestamp_sample < _last_motor_sample) {
		_timestamp_monotonic = false;
		++_timestamp_regression_count;
	}

	if (_vehicle_thrust_setpoint.timestamp_sample != 0
	    && _last_thrust_setpoint_sample != 0
	    && _vehicle_thrust_setpoint.timestamp_sample
	    < _last_thrust_setpoint_sample) {
		_timestamp_monotonic = false;
		++_timestamp_regression_count;
	}

	if (_vehicle_torque_setpoint.timestamp_sample != 0
	    && _last_torque_setpoint_sample != 0
	    && _vehicle_torque_setpoint.timestamp_sample
	    < _last_torque_setpoint_sample) {
		_timestamp_monotonic = false;
		++_timestamp_regression_count;
	}

	_current_dt_s = dt_s;

	_last_angular_velocity_sample = angular_velocity.timestamp_sample;

	if (_vehicle_attitude.timestamp_sample != 0) {
		_last_attitude_sample = _vehicle_attitude.timestamp_sample;
	}

	if (_vehicle_local_position.timestamp_sample != 0) {
		_last_local_position_sample = _vehicle_local_position.timestamp_sample;
	}

	if (_actuator_motors.timestamp_sample != 0) {
		_last_motor_sample = _actuator_motors.timestamp_sample;
	}

	if (_vehicle_thrust_setpoint.timestamp_sample != 0) {
		_last_thrust_setpoint_sample =
			_vehicle_thrust_setpoint.timestamp_sample;
	}

	if (_vehicle_torque_setpoint.timestamp_sample != 0) {
		_last_torque_setpoint_sample =
			_vehicle_torque_setpoint.timestamp_sample;
	}

	_angular_velocity_age_ms = ageMs(now, angular_velocity.timestamp_sample);
	_attitude_age_ms = ageMs(now, _vehicle_attitude.timestamp_sample);
	_local_position_age_ms = ageMs(now, _vehicle_local_position.timestamp_sample);
	_land_detector_age_ms = ageMs(now, _vehicle_land_detected.timestamp);
	_allocator_age_ms = ageMs(now, _control_allocator_status.timestamp);
	_motor_age_ms = ageMs(now, _actuator_motors.timestamp);
	_thrust_setpoint_age_ms = ageMs(
		now,
		_vehicle_thrust_setpoint.timestamp);
	_torque_setpoint_age_ms = ageMs(
		now,
		_vehicle_torque_setpoint.timestamp);

	_attitude_rate_skew_ms = skewMs(_vehicle_attitude.timestamp_sample, angular_velocity.timestamp_sample);
	_position_rate_skew_ms = skewMs(_vehicle_local_position.timestamp_sample, angular_velocity.timestamp_sample);
	_motor_rate_skew_ms = skewMs(
		_actuator_motors.timestamp_sample,
		angular_velocity.timestamp_sample);
	_thrust_torque_skew_ms = skewMs(
		_vehicle_thrust_setpoint.timestamp_sample,
		_vehicle_torque_setpoint.timestamp_sample);
	_thrust_rate_skew_ms = skewMs(
		_vehicle_thrust_setpoint.timestamp_sample,
		angular_velocity.timestamp_sample);
	_torque_rate_skew_ms = skewMs(
		_vehicle_torque_setpoint.timestamp_sample,
		angular_velocity.timestamp_sample);

	const bool angular_velocity_valid = angular_velocity.timestamp_sample != 0 && finite3(angular_velocity.xyz);
	const bool attitude_valid = attitudeValid(_vehicle_attitude);
	const bool local_position_valid = localPositionValid(_vehicle_local_position);

	_state_valid = angular_velocity_valid && attitude_valid && local_position_valid;

	const bool dt_valid = _dt_sample_count > 0 && std::isfinite(dt_s)
			      && dt_s >= kMinimumValidDtS && dt_s <= kMaximumValidDtS;

	_timing_valid = dt_valid
			&& _timestamp_monotonic
			&& _angular_velocity_age_ms <= kMaximumAngularVelocityAgeMs
			&& _attitude_age_ms <= kMaximumAttitudeAgeMs
			&& _local_position_age_ms <= kMaximumLocalPositionAgeMs
			&& _attitude_rate_skew_ms <= kMaximumAttitudeRateSkewMs
			&& _position_rate_skew_ms <= kMaximumPositionRateSkewMs;

	_motor_fresh = _actuator_motors.timestamp != 0
			&& _motor_age_ms <= kMaximumMotorAgeMs;
	_motor_timing_valid = _motor_fresh
			&& _actuator_motors.timestamp_sample != 0
			&& _motor_rate_skew_ms <= kMaximumMotorRateSkewMs;
	_thrust_setpoint_fresh =
		_vehicle_thrust_setpoint.timestamp != 0
		&& _thrust_setpoint_age_ms <= kMaximumSetpointAgeMs
		&& finite3(_vehicle_thrust_setpoint.xyz);
	_torque_setpoint_fresh =
		_vehicle_torque_setpoint.timestamp != 0
		&& _torque_setpoint_age_ms <= kMaximumSetpointAgeMs
		&& finite3(_vehicle_torque_setpoint.xyz);
	_setpoint_pair_valid = _thrust_setpoint_fresh
			&& _torque_setpoint_fresh
			&& _thrust_torque_skew_ms
			<= kMaximumSetpointPairSkewMs
			&& _thrust_rate_skew_ms
			<= kMaximumSetpointRateSkewMs
			&& _torque_rate_skew_ms
			<= kMaximumSetpointRateSkewMs;

	_armed = _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;

	const bool land_detector_fresh = _vehicle_land_detected.timestamp != 0
					 && _land_detector_age_ms <= kMaximumLandDetectorAgeMs;

	_airborne = _armed
		    && land_detector_fresh
		    && !_vehicle_land_detected.landed
		    && !_vehicle_land_detected.maybe_landed
		    && !_vehicle_land_detected.ground_contact;

	_allocator_fresh = _control_allocator_status.timestamp != 0
			   && _allocator_age_ms <= kMaximumAllocatorAgeMs;
	_allocator_achieved =
		_control_allocator_status.torque_setpoint_achieved
		&& _control_allocator_status.thrust_setpoint_achieved;
	_actuator_authority_ok = _allocator_fresh
				 && _allocator_achieved;
	_maximum_unallocated_normalized = std::max(
		maximumAbsolute3(
			_control_allocator_status.unallocated_torque),
		maximumAbsolute3(
			_control_allocator_status.unallocated_thrust));

	l1_quad::FlightEnvelopeInput envelope_input{};
	envelope_input.armed = _armed;
	envelope_input.basic_airborne = _airborne;
	envelope_input.ground_contact =
		land_detector_fresh
		&& (_vehicle_land_detected.landed
		    || _vehicle_land_detected.maybe_landed
		    || _vehicle_land_detected.ground_contact);
	envelope_input.local_position_valid =
		local_position_valid;
	envelope_input.takeoff_reference_valid =
		homePositionValid(_home_position);
	envelope_input.position_z_ned =
		_vehicle_local_position.z;
	envelope_input.takeoff_z_ned =
		_home_position.z;
	_flight_envelope_output =
		_flight_envelope.update(envelope_input);

	if (_flight_envelope_output.entered) {
		++_flight_envelope_entry_count;
	}

	if (_flight_envelope_output.exited) {
		++_flight_envelope_exit_count;
	}

	l1_quad::ActivationInput activation_input{};
	activation_input.enabled_requested = true;
	activation_input.active_requested = false;
	activation_input.armed = _armed;
	activation_input.airborne =
		_airborne
		&& _flight_envelope_output.inside;
	activation_input.state_valid = _state_valid;
	activation_input.timing_valid = _timing_valid
				      && _motor_timing_valid;
	activation_input.actuator_authority_ok = _actuator_authority_ok;
	activation_input.dt_s = dt_s;

	_activation_output = _activation_state_machine.update(activation_input);

	if (_activation_output.state_changed) {
		++_activation_transition_count;
	}

	if (_activation_output.update_predictor) {
		++_shadow_cycle_count;
	}

	updateLiveShadow(angular_velocity);
	updateInputConsistentShadow();
	updateProspectiveThrustCorrection();
	publishThrustCorrectionRequest(now, angular_velocity);
	publishMomentCorrectionRequest(now, angular_velocity);
	publishShadowDiagnostic(now, angular_velocity);

	if (now - _last_report_time >= kReportIntervalUs) {
		report();
		_last_report_time = now;
	}
}

void L1QuadControl::resetLivePredictors()
{
	_live_l1_adaptive.reset();
	_live_l1_debug = {};
	_live_adaptive_candidate = {};
	_live_l1_valid = false;
	++_live_l1_reset_count;

	_input_l1_adaptive.reset();
	_input_l1_debug = {};
	_input_adaptive_candidate = {};
	_input_l1_valid = false;
	++_input_l1_reset_count;

	_prospective_thrust_mapper.reset();
	_prospective_thrust_output = {};
	++_prospective_thrust_reset_count;
}

void L1QuadControl::updateLiveShadow(
	const vehicle_angular_velocity_s &angular_velocity)
{
	if (_activation_output.reset_predictor) {
		resetLivePredictors();
	}

	l1_quad::Matrix3f rotation_body_ned{};
	const l1_quad::NativeQuaternion quaternion {
		_vehicle_attitude.q[0],
		_vehicle_attitude.q[1],
		_vehicle_attitude.q[2],
		_vehicle_attitude.q[3]
	};

	const bool rotation_valid =
		l1_quad::NativeLiveShadowBridge::
		quaternionToRotationBodyNed(
			quaternion,
			rotation_body_ned);

	_live_vehicle_state = {};
	_live_vehicle_state.position_ned = {
		_vehicle_local_position.x,
		_vehicle_local_position.y,
		_vehicle_local_position.z
	};
	_live_vehicle_state.velocity_ned = {
		_vehicle_local_position.vx,
		_vehicle_local_position.vy,
		_vehicle_local_position.vz
	};
	_live_vehicle_state.rotation_body_ned =
		rotation_body_ned;
	_live_vehicle_state.angular_velocity_body_frd = {
		angular_velocity.xyz[0],
		angular_velocity.xyz[1],
		angular_velocity.xyz[2]
	};
	_live_vehicle_state.velocity_valid =
		localPositionValid(_vehicle_local_position);
	_live_vehicle_state.attitude_valid =
		attitudeValid(_vehicle_attitude)
		&& rotation_valid;
	_live_vehicle_state.angular_velocity_valid =
		angular_velocity.timestamp_sample != 0
		&& finite3(angular_velocity.xyz);

	const bool live_state_valid =
		_live_vehicle_state.velocity_valid
		&& _live_vehicle_state.attitude_valid
		&& _live_vehicle_state.angular_velocity_valid;

	if (!live_state_valid) {
		_live_baseline_command = {};
		_live_baseline_valid = false;
		_live_l1_valid = false;
		++_live_invalid_cycle_count;
		return;
	}

	if (!_live_reference_valid) {
		_live_hold_reference =
			l1_quad::NativeLiveShadowBridge::
			holdReference(_live_vehicle_state);
		_live_reference_valid =
			_live_hold_reference.valid;

		if (_live_reference_valid) {
			++_live_reference_capture_count;
		}
	}

	if (!_armed || !_airborne) {
		_live_hold_reference =
			l1_quad::NativeLiveShadowBridge::
			holdReference(_live_vehicle_state);
		_live_reference_valid =
			_live_hold_reference.valid;
		_live_reference_frozen = false;

	} else if (!_live_reference_frozen) {
		_live_hold_reference =
			l1_quad::NativeLiveShadowBridge::
			holdReference(_live_vehicle_state);
		_live_reference_valid =
			_live_hold_reference.valid;
		_live_reference_frozen =
			_live_reference_valid;

		if (_live_reference_valid) {
			++_live_reference_capture_count;
		}
	}

	_live_baseline_command =
		_live_geometric_controller.compute(
			_live_vehicle_state,
			_live_hold_reference,
			&_live_geometric_debug);
	_live_baseline_valid =
		_live_reference_valid
		&& _live_baseline_command.valid
		&& _live_geometric_debug.valid;

	if (!_live_baseline_valid) {
		_live_l1_valid = false;
		++_live_invalid_cycle_count;
		return;
	}

	++_live_baseline_cycle_count;

	if (!_activation_output.update_predictor) {
		_live_l1_valid = false;
		return;
	}

	_live_adaptive_candidate =
		_live_l1_adaptive.update(
			_live_vehicle_state,
			_live_baseline_command,
			&_live_l1_debug);
	_live_l1_valid = _live_l1_debug.valid;
	++_live_l1_update_count;

	if (!_live_l1_valid) {
		++_live_invalid_cycle_count;
		return;
	}

	if (_live_l1_debug.command_limited) {
		++_live_l1_limit_count;
	}

	_live_maximum_raw_adaptive = std::max(
		_live_maximum_raw_adaptive,
		maximumAbsolute(
			_live_l1_debug.adaptive_command_unclamped));
	_live_maximum_limited_adaptive = std::max(
		_live_maximum_limited_adaptive,
		maximumAbsolute(_live_adaptive_candidate));
}

void L1QuadControl::updateInputConsistentShadow()
{
	l1_quad::Px4MotorWrenchInput input{};
	input.armed = _armed;
	input.valid = _motor_timing_valid;

	for (std::size_t index = 0;
	     index < l1_quad::kX500MotorCount;
	     ++index) {
		input.control[index] =
			_actuator_motors.control[index];
	}

	_input_baseline_command =
		_motor_wrench_bridge.convert(
			input,
			&_input_wrench_debug);
	_input_baseline_valid =
		_input_baseline_command.valid
		&& _input_wrench_debug.valid;

	if (!_input_baseline_valid) {
		_input_l1_valid = false;

		if (_activation_output.update_predictor) {
			++_input_invalid_cycle_count;
		}

		return;
	}

	if (!_activation_output.update_predictor) {
		_input_l1_valid = false;
		return;
	}

	_input_adaptive_candidate =
		_input_l1_adaptive.update(
			_live_vehicle_state,
			_input_baseline_command,
			&_input_l1_debug);
	_input_l1_valid = _input_l1_debug.valid;
	++_input_l1_update_count;

	if (!_input_l1_valid) {
		++_input_invalid_cycle_count;
		return;
	}

	if (_input_l1_debug.command_limited) {
		++_input_l1_limit_count;
	}

	_input_maximum_raw_adaptive = std::max(
		_input_maximum_raw_adaptive,
		maximumAbsolute(
			_input_l1_debug.adaptive_command_unclamped));
	_input_maximum_limited_adaptive = std::max(
		_input_maximum_limited_adaptive,
		maximumAbsolute(_input_adaptive_candidate));
}

void L1QuadControl::updateProspectiveThrustCorrection()
{
	l1_quad::ProspectiveThrustInput input{};
	input.raw_correction_n =
		_input_l1_debug.adaptive_command_unclamped.x;
	input.baseline_thrust_n =
		_input_baseline_command.thrust_n;
	input.requested_thrust_z =
		_thrust_setpoint_fresh
		? _vehicle_thrust_setpoint.xyz[2] : 0.f;
	input.observer_valid = _input_l1_valid;
	input.flight_envelope_enabled =
		_flight_envelope_output.inside;
	input.state_valid = _state_valid;
	input.timing_valid = _timing_valid;
	input.motor_timing_valid = _motor_timing_valid;
	input.setpoint_pair_valid = _setpoint_pair_valid;
	input.actuator_authority_ok =
		_actuator_authority_ok;

	_prospective_thrust_output =
		_prospective_thrust_mapper.update(input);
	++_prospective_thrust_update_count;

	if (_prospective_thrust_output.reset) {
		++_prospective_thrust_reset_count;
	}

	if (_prospective_thrust_output.ready) {
		++_prospective_thrust_ready_count;
	}

	if (_prospective_thrust_output.magnitude_limited) {
		++_prospective_magnitude_limit_count;
	}

	if (_prospective_thrust_output.slew_limited) {
		++_prospective_slew_limit_count;
	}

	if (_prospective_thrust_output.headroom_limited) {
		++_prospective_headroom_limit_count;
	}

	if (_prospective_thrust_output.normalized_limited) {
		++_prospective_normalized_limit_count;
	}
}

void L1QuadControl::publishThrustCorrectionRequest(
	hrt_abstime now,
	const vehicle_angular_velocity_s &angular_velocity)
{
	l1_thrust_correction_s message{};
	message.timestamp = now;
	message.timestamp_sample = angular_velocity.timestamp_sample;
	message.sequence = static_cast<std::uint32_t>(++_handoff_sequence);
	message.schema_version =
		kL1ThrustCorrectionSchemaVersion;
	message.activation_state = static_cast<std::uint8_t>(
		static_cast<unsigned>(_activation_output.state));
	message.ready = _prospective_thrust_output.ready;
	message.thrust_only = true;
	message.apply_requested = message.ready;
	message.flight_envelope_valid =
		_flight_envelope_output.inside;
	message.observer_valid = _input_l1_valid;
	message.timing_valid =
		_timing_valid
		&& _motor_timing_valid
		&& _setpoint_pair_valid;
	message.authority_valid = _actuator_authority_ok;
	message.correction_n =
		_prospective_thrust_output.ready
		? _prospective_thrust_output
			.headroom_limited_correction_n
		: 0.f;
	message.thrust_z_delta =
		_prospective_thrust_output.ready
		? _prospective_thrust_output.proposed_thrust_z_delta
		: 0.f;
	message.source_thrust_z =
		_thrust_setpoint_fresh
		? _vehicle_thrust_setpoint.xyz[2] : 0.f;
	message.proposed_thrust_z =
		_prospective_thrust_output.ready
		? _prospective_thrust_output.proposed_thrust_z
		: message.source_thrust_z;
	message.maximum_correction_n =
		_prospective_thrust_mapper
			.parameters().maximum_correction_n;
	message.maximum_slew_rate_n_per_s =
		_prospective_thrust_mapper
			.parameters().maximum_slew_rate_n_per_s;

	if (_l1_thrust_correction_pub.publish(message)) {
		++_handoff_publish_count;

	} else {
		++_handoff_publish_failure_count;
	}
}

void L1QuadControl::publishMomentCorrectionRequest(
	hrt_abstime now,
	const vehicle_angular_velocity_s &angular_velocity)
{
	l1_moment_correction_s message{};
	message.timestamp = now;
	message.timestamp_sample = angular_velocity.timestamp_sample;
	message.sequence = static_cast<std::uint32_t>(
		++_moment_handoff_sequence);
	message.schema_version = kL1MomentCorrectionSchemaVersion;
	message.activation_state = static_cast<std::uint8_t>(
		static_cast<unsigned>(_activation_output.state));

	const bool candidate_valid =
		_input_baseline_valid
		&& _input_l1_valid
		&& _torque_setpoint_fresh;
	const bool ready =
		candidate_valid
		&& _flight_envelope_output.inside
		&& _state_valid
		&& _timing_valid
		&& _motor_timing_valid
		&& _setpoint_pair_valid
		&& _actuator_authority_ok;

	message.ready = ready;
	message.shadow_only = false;
	message.apply_requested = ready;
	message.flight_envelope_valid =
		_flight_envelope_output.inside;
	message.observer_valid = _input_l1_valid;
	message.timing_valid =
		_timing_valid
		&& _motor_timing_valid
		&& _setpoint_pair_valid;
	message.authority_valid = _actuator_authority_ok;
	message.body_frame_frd = true;
	message.units_n_m = true;
	message.maximum_roll_pitch_correction_n_m =
		kMaximumTransportRollPitchMomentNm;
	message.maximum_yaw_correction_n_m =
		kMaximumTransportYawMomentNm;

	const float raw_moment[3] {
		candidate_valid
		? _input_l1_debug.adaptive_command_unclamped.y : 0.f,
		candidate_valid
		? _input_l1_debug.adaptive_command_unclamped.z : 0.f,
		candidate_valid
		? _input_l1_debug.adaptive_command_unclamped.w : 0.f
	};
	const float baseline_moment[3] {
		candidate_valid
		? _input_baseline_command.moment_n_m.x : 0.f,
		candidate_valid
		? _input_baseline_command.moment_n_m.y : 0.f,
		candidate_valid
		? _input_baseline_command.moment_n_m.z : 0.f
	};

	for (int axis = 0; axis < 3; ++axis) {
		message.raw_correction_moment_n_m[axis] =
			raw_moment[axis];
		message.correction_moment_n_m[axis] =
			axis < 2
			? std::clamp(
				raw_moment[axis],
				-kMaximumTransportRollPitchMomentNm,
				kMaximumTransportRollPitchMomentNm)
			: 0.f;
		message.baseline_moment_n_m[axis] =
			baseline_moment[axis];
		message.proposed_moment_n_m[axis] =
			baseline_moment[axis]
			+ message.correction_moment_n_m[axis];
		message.source_torque_setpoint[axis] =
			_torque_setpoint_fresh
			? _vehicle_torque_setpoint.xyz[axis] : 0.f;
	}

	if (_l1_moment_correction_pub.publish(message)) {
		++_moment_handoff_publish_count;

	} else {
		++_moment_handoff_publish_failure_count;
	}
}

void L1QuadControl::publishShadowDiagnostic(
	hrt_abstime now,
	const vehicle_angular_velocity_s &angular_velocity)
{
	(void)angular_velocity;

	if (_last_diagnostic_publish_time != 0
	    && now - _last_diagnostic_publish_time
	    < kDiagnosticPublishIntervalUs) {
		return;
	}

	debug_array_s message{};
	message.timestamp = now;
	message.id = l1_quad::kProspectiveDebugArrayId;
	std::memcpy(
		message.name,
		l1_quad::kProspectiveDebugArrayName,
		sizeof(l1_quad::kProspectiveDebugArrayName));

	constexpr std::size_t schema_count =
		static_cast<std::size_t>(
			l1_quad::ProspectiveDebugIndex::Count);
	static_assert(
		schema_count <= debug_array_s::ARRAY_SIZE,
		"L1 prospective schema exceeds debug_array capacity");

	auto set = [&message](
		l1_quad::ProspectiveDebugIndex index,
		float value) {
		message.data[static_cast<std::size_t>(index)] = value;
	};

	set(
		l1_quad::ProspectiveDebugIndex::SchemaVersion,
		l1_quad::kProspectiveDebugSchemaVersion);
	set(
		l1_quad::ProspectiveDebugIndex::ActivationState,
		static_cast<float>(
			static_cast<unsigned>(_activation_output.state)));
	set(
		l1_quad::ProspectiveDebugIndex::StateValid,
		_state_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::StateTimingValid,
		_timing_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MotorTimingValid,
		_motor_timing_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::AuthorityOk,
		_actuator_authority_ok ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::Armed,
		_armed ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::Airborne,
		_airborne ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::FlightEnvelopeEnabled,
		_flight_envelope_output.inside ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MotorBaselineValid,
		_input_baseline_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MotorL1Valid,
		_input_l1_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperGatesValid,
		_prospective_thrust_output.gates_valid ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperReady,
		_prospective_thrust_output.ready ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperMagnitudeLimited,
		_prospective_thrust_output.magnitude_limited ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperSlewLimited,
		_prospective_thrust_output.slew_limited ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperHeadroomLimited,
		_prospective_thrust_output.headroom_limited ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MapperNormalizedLimited,
		_prospective_thrust_output.normalized_limited ? 1.f : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::CallbackDtMs,
		_current_dt_s * 1e3f);
	set(
		l1_quad::ProspectiveDebugIndex::MotorAgeMs,
		_motor_age_ms);
	set(
		l1_quad::ProspectiveDebugIndex::AllocatorAgeMs,
		_allocator_age_ms);
	set(
		l1_quad::ProspectiveDebugIndex::
			MaximumUnallocatedNormalized,
		_maximum_unallocated_normalized);
	set(
		l1_quad::ProspectiveDebugIndex::RequestedThrustZ,
		_thrust_setpoint_fresh
		? _vehicle_thrust_setpoint.xyz[2] : 0.f);
	set(
		l1_quad::ProspectiveDebugIndex::MotorBaselineThrustN,
		_input_baseline_command.thrust_n);
	set(
		l1_quad::ProspectiveDebugIndex::MotorRawThrustN,
		_input_l1_debug.adaptive_command_unclamped.x);
	set(
		l1_quad::ProspectiveDebugIndex::MotorRawRollMomentNm,
		_input_l1_debug.adaptive_command_unclamped.y);
	set(
		l1_quad::ProspectiveDebugIndex::MotorRawPitchMomentNm,
		_input_l1_debug.adaptive_command_unclamped.z);
	set(
		l1_quad::ProspectiveDebugIndex::MotorRawYawMomentNm,
		_input_l1_debug.adaptive_command_unclamped.w);
	set(
		l1_quad::ProspectiveDebugIndex::FilteredCorrectionN,
		_prospective_thrust_output.filtered_correction_n);
	set(
		l1_quad::ProspectiveDebugIndex::
			MagnitudeLimitedCorrectionN,
		_prospective_thrust_output
			.magnitude_limited_correction_n);
	set(
		l1_quad::ProspectiveDebugIndex::SlewLimitedCorrectionN,
		_prospective_thrust_output
			.slew_limited_correction_n);
	set(
		l1_quad::ProspectiveDebugIndex::
			HeadroomLimitedCorrectionN,
		_prospective_thrust_output
			.headroom_limited_correction_n);
	set(
		l1_quad::ProspectiveDebugIndex::CurrentEquivalentControl,
		_prospective_thrust_output
			.current_equivalent_control);
	set(
		l1_quad::ProspectiveDebugIndex::TargetEquivalentControl,
		_prospective_thrust_output
			.target_equivalent_control);
	set(
		l1_quad::ProspectiveDebugIndex::ProposedThrustZDelta,
		_prospective_thrust_output
			.proposed_thrust_z_delta);
	set(
		l1_quad::ProspectiveDebugIndex::ProposedThrustZ,
		_prospective_thrust_output.proposed_thrust_z);
	set(
		l1_quad::ProspectiveDebugIndex::UpwardHeadroomN,
		_prospective_thrust_output.upward_headroom_n);
	set(
		l1_quad::ProspectiveDebugIndex::DownwardHeadroomN,
		_prospective_thrust_output.downward_headroom_n);
	set(
		l1_quad::ProspectiveDebugIndex::AppliedCorrectionN,
		_prospective_thrust_output.applied_correction_n);
	set(
		l1_quad::ProspectiveDebugIndex::AppliedThrustZDelta,
		_prospective_thrust_output
			.applied_thrust_z_delta);
	set(
		l1_quad::ProspectiveDebugIndex::
			MotorMaximumRawAdaptive,
		_input_maximum_raw_adaptive);
	set(
		l1_quad::ProspectiveDebugIndex::MotorUpdates,
		static_cast<float>(_input_l1_update_count));
	set(
		l1_quad::ProspectiveDebugIndex::MotorResets,
		static_cast<float>(_input_l1_reset_count));
	set(
		l1_quad::ProspectiveDebugIndex::MotorInvalidCycles,
		static_cast<float>(_input_invalid_cycle_count));
	set(
		l1_quad::ProspectiveDebugIndex::MapperUpdates,
		static_cast<float>(
			_prospective_thrust_update_count));
	set(
		l1_quad::ProspectiveDebugIndex::MapperResets,
		static_cast<float>(
			_prospective_thrust_reset_count));
	set(
		l1_quad::ProspectiveDebugIndex::MapperReadyCycles,
		static_cast<float>(
			_prospective_thrust_ready_count));
	set(
		l1_quad::ProspectiveDebugIndex::
			MapperMagnitudeLimitedCycles,
		static_cast<float>(
			_prospective_magnitude_limit_count));
	set(
		l1_quad::ProspectiveDebugIndex::
			MapperSlewLimitedCycles,
		static_cast<float>(
			_prospective_slew_limit_count));
	set(
		l1_quad::ProspectiveDebugIndex::
			MapperHeadroomLimitedCycles,
		static_cast<float>(
			_prospective_headroom_limit_count));
	set(
		l1_quad::ProspectiveDebugIndex::
			MapperNormalizedLimitedCycles,
		static_cast<float>(
			_prospective_normalized_limit_count));
	set(
		l1_quad::ProspectiveDebugIndex::TimestampRegressions,
		static_cast<float>(_timestamp_regression_count));
	set(
		l1_quad::ProspectiveDebugIndex::ControlPublications,
		0.f);
	set(
		l1_quad::ProspectiveDebugIndex::DiagnosticPublications,
		static_cast<float>(_diagnostic_publish_count + 1));

	for (std::size_t index = 0;
	     index < l1_quad::kX500MotorCount;
	     ++index) {
		const auto debug_index =
			static_cast<l1_quad::ProspectiveDebugIndex>(
				static_cast<std::size_t>(
					l1_quad::ProspectiveDebugIndex::
						MotorControl0)
				+ index);
		set(debug_index, _input_wrench_debug.control[index]);
	}

	set(
		l1_quad::ProspectiveDebugIndex::SetpointPairValid,
		_setpoint_pair_valid ? 1.f : 0.f);

	if (_debug_array_pub.publish(message)) {
		++_diagnostic_publish_count;

	} else {
		++_diagnostic_publish_failure_count;
	}

	_last_diagnostic_publish_time = now;
}

void L1QuadControl::report() const
{
	const float elapsed_s = (_first_sample_time > 0)
				? static_cast<float>(
					hrt_absolute_time()
					- _first_sample_time) * 1e-6f
				: 0.f;

	const float average_rate_hz =
		(elapsed_s > 0.f && _sample_count > 1)
		? static_cast<float>(_sample_count - 1) / elapsed_s
		: 0.f;

	const float mean_dt_ms =
		(_dt_sample_count > 0)
		? static_cast<float>(
			_sum_dt_s
			/ static_cast<double>(_dt_sample_count)) * 1e3f
		: 0.f;

	PX4_INFO("state=%s rate=%.1fHz dt_ms[mean/min/max]=%.3f/%.3f/%.3f valid[state/timing/motor/authority]=%d/%d/%d/%d",
		 l1_quad::ActivationStateMachine::stateName(
			 _activation_output.state),
		 (double)average_rate_hz,
		 (double)mean_dt_ms,
		 (double)(_minimum_dt_s * 1e3f),
		 (double)(_maximum_dt_s * 1e3f),
		 _state_valid,
		 _timing_valid,
		 _motor_timing_valid,
		 _actuator_authority_ok);

	PX4_INFO("age_ms[w/R/p/land/alloc]=%.2f/%.2f/%.2f/%.2f/%.2f skew_ms[R-w/p-w]=%.2f/%.2f armed=%d basic_airborne=%d shadow_cycles=%llu",
		 (double)_angular_velocity_age_ms,
		 (double)_attitude_age_ms,
		 (double)_local_position_age_ms,
		 (double)_land_detector_age_ms,
		 (double)_allocator_age_ms,
		 (double)_attitude_rate_skew_ms,
		 (double)_position_rate_skew_ms,
		 _armed,
		 _airborne,
		 static_cast<unsigned long long>(_shadow_cycle_count));

	PX4_INFO("flight_envelope ground_valid=%d ground_z=%.3f height=%.3f inside=%d home_valid=%d home_z=%.3f entries/exits=%llu/%llu qualification=%.3fs",
		 _flight_envelope_output.ground_reference_valid,
		 (double)_flight_envelope_output.ground_z_ned,
		 (double)_flight_envelope_output.height_above_takeoff_m,
		 _flight_envelope_output.inside,
		 homePositionValid(_home_position),
		 (double)_home_position.z,
		 static_cast<unsigned long long>(
			 _flight_envelope_entry_count),
		 static_cast<unsigned long long>(
			 _flight_envelope_exit_count),
		 (double)_activation_output.airborne_qualified_s);

	PX4_INFO("input_age_ms[motor/thrust_sp/torque_sp]=%.2f/%.2f/%.2f input_skew_ms[motor-w/thrust-torque]=%.2f/%.2f valid[pair/allocator]=%d/%d diagnostics=%llu control_publications=0",
		 (double)_motor_age_ms,
		 (double)_thrust_setpoint_age_ms,
		 (double)_torque_setpoint_age_ms,
		 (double)_motor_rate_skew_ms,
		 (double)_thrust_torque_skew_ms,
		 _setpoint_pair_valid,
		 _allocator_fresh && _allocator_achieved,
		 static_cast<unsigned long long>(
			 _diagnostic_publish_count));
	PX4_INFO("prospective_thrust ready=%d correction[raw/filtered/slew]=%.4f/%.4f/%.4fN proposed_delta_z=%.6f applied_delta_z=%.6f",
		 _prospective_thrust_output.ready,
		 (double)_prospective_thrust_output.raw_correction_n,
		 (double)_prospective_thrust_output.filtered_correction_n,
		 (double)_prospective_thrust_output
			.slew_limited_correction_n,
		 (double)_prospective_thrust_output
			.proposed_thrust_z_delta,
		 (double)_prospective_thrust_output
			.applied_thrust_z_delta);

	PX4_INFO("typed_handoff schema=%u sequence=%llu publications/failures=%llu/%llu apply_requested=%d source_direct_control_publications=0",
		 (unsigned)kL1ThrustCorrectionSchemaVersion,
		 static_cast<unsigned long long>(_handoff_sequence),
		 static_cast<unsigned long long>(_handoff_publish_count),
		 static_cast<unsigned long long>(
			 _handoff_publish_failure_count),
		 _prospective_thrust_output.ready);
}

int L1QuadControl::print_status()
{
	PX4_INFO("native L1 milestone 12B source: active thrust retained; tiny roll/pitch moment requests; yaw request=0");
	PX4_INFO("l1_test pass=%d checks=%u failures=%u max_error=%.6g",
		 _l1_self_test.passed,
		 (unsigned)_l1_self_test.checks,
		 (unsigned)_l1_self_test.failures,
		 (double)_l1_self_test.maximum_error);
	PX4_INFO("geometric_test pass=%d checks=%u failures=%u max_error=%.6g",
		 _geometric_self_test.passed,
		 (unsigned)_geometric_self_test.checks,
		 (unsigned)_geometric_self_test.failures,
		 (double)_geometric_self_test.maximum_error);
	PX4_INFO("live_bridge_test pass=%d checks=%u failures=%u max_error=%.6g",
		 _live_shadow_self_test.passed,
		 (unsigned)_live_shadow_self_test.checks,
		 (unsigned)_live_shadow_self_test.failures,
		 (double)_live_shadow_self_test.maximum_error);
	PX4_INFO("motor_wrench_test pass=%d checks=%u failures=%u max_error=%.6g",
		 _motor_wrench_self_test.passed,
		 (unsigned)_motor_wrench_self_test.checks,
		 (unsigned)_motor_wrench_self_test.failures,
		 (double)_motor_wrench_self_test.maximum_error);
	PX4_INFO("motor_wrench_test idle=%.6f hover_control=%.6f hover_thrust=%.6f rotor0_moments=[%.6f %.6f %.6f]",
		 (double)_motor_wrench_self_test.idle_thrust_n,
		 (double)_motor_wrench_self_test.hover_control,
		 (double)_motor_wrench_self_test.hover_thrust_n,
		 (double)_motor_wrench_self_test
			.rotor_zero_roll_moment_n_m,
		 (double)_motor_wrench_self_test
			.rotor_zero_pitch_moment_n_m,
		 (double)_motor_wrench_self_test
			.rotor_zero_yaw_moment_n_m);
	PX4_INFO("flight_envelope_test pass=%d checks=%u failures=%u max_error=%.6g",
		 _flight_envelope_self_test.passed,
		 (unsigned)_flight_envelope_self_test.checks,
		 (unsigned)_flight_envelope_self_test.failures,
		 (double)_flight_envelope_self_test.maximum_error);
	PX4_INFO("prospective_thrust_test pass=%d checks=%u failures=%u max_error=%.6g positive_delta_z=%.6f negative_delta_z=%.6f",
		 _prospective_thrust_self_test.passed,
		 (unsigned)_prospective_thrust_self_test.checks,
		 (unsigned)_prospective_thrust_self_test.failures,
		 (double)_prospective_thrust_self_test.maximum_error,
		 (double)_prospective_thrust_self_test
			.positive_payload_delta_z,
		 (double)_prospective_thrust_self_test
			.negative_payload_delta_z);
	PX4_INFO("flight_envelope enter=%.2fm exit=%.2fm health_qualification=1.00s ground_valid=%d ground_z=%.3f height=%.3f inside=%d home_valid=%d home_z=%.3f entries/exits=%llu/%llu",
		 (double)_flight_envelope.parameters().enter_height_m,
		 (double)_flight_envelope.parameters().exit_height_m,
		 _flight_envelope_output.ground_reference_valid,
		 (double)_flight_envelope_output.ground_z_ned,
		 (double)_flight_envelope_output.height_above_takeoff_m,
		 _flight_envelope_output.inside,
		 homePositionValid(_home_position),
		 (double)_home_position.z,
		 static_cast<unsigned long long>(
			 _flight_envelope_entry_count),
		 static_cast<unsigned long long>(
			 _flight_envelope_exit_count));

	PX4_INFO("prospective_path thrust_only=1 cap=%.2fN slew=%.2fN/s internal_applied=0 external_control_publications=0",
		 (double)_prospective_thrust_mapper.parameters().maximum_correction_n,
		 (double)_prospective_thrust_mapper.parameters().maximum_slew_rate_n_per_s);

	report();

	PX4_INFO("geometric_input reference_valid=%d frozen=%d captures=%llu baseline_valid=%d baseline_cycles=%llu",
		 _live_reference_valid,
		 _live_reference_frozen,
		 static_cast<unsigned long long>(
			 _live_reference_capture_count),
		 _live_baseline_valid,
		 static_cast<unsigned long long>(
			 _live_baseline_cycle_count));
	PX4_INFO("geometric_input baseline=[%.6f %.6f %.6f %.6f]",
		 (double)_live_baseline_command.thrust_n,
		 (double)_live_baseline_command.moment_n_m.x,
		 (double)_live_baseline_command.moment_n_m.y,
		 (double)_live_baseline_command.moment_n_m.z);
	PX4_INFO("geometric_input l1 valid=%d updates=%llu resets=%llu limited=%llu invalid=%llu max_abs[raw/limited]=%.6f/%.6f",
		 _live_l1_valid,
		 static_cast<unsigned long long>(
			 _live_l1_update_count),
		 static_cast<unsigned long long>(
			 _live_l1_reset_count),
		 static_cast<unsigned long long>(
			 _live_l1_limit_count),
		 static_cast<unsigned long long>(
			 _live_invalid_cycle_count),
		 (double)_live_maximum_raw_adaptive,
		 (double)_live_maximum_limited_adaptive);
	PX4_INFO("geometric_input candidate=[%.6f %.6f %.6f %.6f] raw=[%.6f %.6f %.6f %.6f]",
		 (double)_live_adaptive_candidate.x,
		 (double)_live_adaptive_candidate.y,
		 (double)_live_adaptive_candidate.z,
		 (double)_live_adaptive_candidate.w,
		 (double)_live_l1_debug
			.adaptive_command_unclamped.x,
		 (double)_live_l1_debug
			.adaptive_command_unclamped.y,
		 (double)_live_l1_debug
			.adaptive_command_unclamped.z,
		 (double)_live_l1_debug
			.adaptive_command_unclamped.w);

	PX4_INFO("motor_input baseline_valid=%d motor[fresh/timing]=%d/%d setpoint_pair=%d allocator[fresh/achieved]=%d/%d",
		 _input_baseline_valid,
		 _motor_fresh,
		 _motor_timing_valid,
		 _setpoint_pair_valid,
		 _allocator_fresh,
		 _allocator_achieved);
	PX4_INFO("motor_input controls=[%.6f %.6f %.6f %.6f] speeds=[%.2f %.2f %.2f %.2f]",
		 (double)_input_wrench_debug.control[0],
		 (double)_input_wrench_debug.control[1],
		 (double)_input_wrench_debug.control[2],
		 (double)_input_wrench_debug.control[3],
		 (double)_input_wrench_debug.motor_speed_rad_s[0],
		 (double)_input_wrench_debug.motor_speed_rad_s[1],
		 (double)_input_wrench_debug.motor_speed_rad_s[2],
		 (double)_input_wrench_debug.motor_speed_rad_s[3]);
	PX4_INFO("motor_input baseline=[%.6f %.6f %.6f %.6f]",
		 (double)_input_baseline_command.thrust_n,
		 (double)_input_baseline_command.moment_n_m.x,
		 (double)_input_baseline_command.moment_n_m.y,
		 (double)_input_baseline_command.moment_n_m.z);
	PX4_INFO("motor_input l1 valid=%d updates=%llu resets=%llu limited=%llu invalid=%llu max_abs[raw/limited]=%.6f/%.6f",
		 _input_l1_valid,
		 static_cast<unsigned long long>(
			 _input_l1_update_count),
		 static_cast<unsigned long long>(
			 _input_l1_reset_count),
		 static_cast<unsigned long long>(
			 _input_l1_limit_count),
		 static_cast<unsigned long long>(
			 _input_invalid_cycle_count),
		 (double)_input_maximum_raw_adaptive,
		 (double)_input_maximum_limited_adaptive);
	PX4_INFO("motor_input candidate=[%.6f %.6f %.6f %.6f] raw=[%.6f %.6f %.6f %.6f]",
		 (double)_input_adaptive_candidate.x,
		 (double)_input_adaptive_candidate.y,
		 (double)_input_adaptive_candidate.z,
		 (double)_input_adaptive_candidate.w,
		 (double)_input_l1_debug
			.adaptive_command_unclamped.x,
		 (double)_input_l1_debug
			.adaptive_command_unclamped.y,
		 (double)_input_l1_debug
			.adaptive_command_unclamped.z,
		 (double)_input_l1_debug
			.adaptive_command_unclamped.w);
	PX4_INFO("motor_input requested_normalized thrust_z=%.6f torque=[%.6f %.6f %.6f] max_unallocated=%.6f",
		 (double)(
			 _thrust_setpoint_fresh
			 ? _vehicle_thrust_setpoint.xyz[2] : 0.f),
		 (double)(
			 _torque_setpoint_fresh
			 ? _vehicle_torque_setpoint.xyz[0] : 0.f),
		 (double)(
			 _torque_setpoint_fresh
			 ? _vehicle_torque_setpoint.xyz[1] : 0.f),
		 (double)(
			 _torque_setpoint_fresh
			 ? _vehicle_torque_setpoint.xyz[2] : 0.f),
		 (double)_maximum_unallocated_normalized);

	PX4_INFO("prospective_thrust gates=%d ready=%d raw/filtered/limited/slew/headroom=[%.6f %.6f %.6f %.6f %.6f]N",
		 _prospective_thrust_output.gates_valid,
		 _prospective_thrust_output.ready,
		 (double)_prospective_thrust_output.raw_correction_n,
		 (double)_prospective_thrust_output.filtered_correction_n,
		 (double)_prospective_thrust_output
			.magnitude_limited_correction_n,
		 (double)_prospective_thrust_output
			.slew_limited_correction_n,
		 (double)_prospective_thrust_output
			.headroom_limited_correction_n);
	PX4_INFO("prospective_thrust equivalent_control[current/target]=%.6f/%.6f proposed[delta_z/z]=%.6f/%.6f headroom[up/down]=%.3f/%.3fN applied[N/delta_z]=%.6f/%.6f",
		 (double)_prospective_thrust_output
			.current_equivalent_control,
		 (double)_prospective_thrust_output
			.target_equivalent_control,
		 (double)_prospective_thrust_output
			.proposed_thrust_z_delta,
		 (double)_prospective_thrust_output.proposed_thrust_z,
		 (double)_prospective_thrust_output.upward_headroom_n,
		 (double)_prospective_thrust_output.downward_headroom_n,
		 (double)_prospective_thrust_output.applied_correction_n,
		 (double)_prospective_thrust_output
			.applied_thrust_z_delta);
	PX4_INFO("prospective_thrust limits[mag/slew/headroom/normalized]=%d/%d/%d/%d counters[updates/resets/ready/mag/slew/headroom/norm]=%llu/%llu/%llu/%llu/%llu/%llu/%llu",
		 _prospective_thrust_output.magnitude_limited,
		 _prospective_thrust_output.slew_limited,
		 _prospective_thrust_output.headroom_limited,
		 _prospective_thrust_output.normalized_limited,
		 static_cast<unsigned long long>(
			 _prospective_thrust_update_count),
		 static_cast<unsigned long long>(
			 _prospective_thrust_reset_count),
		 static_cast<unsigned long long>(
			 _prospective_thrust_ready_count),
		 static_cast<unsigned long long>(
			 _prospective_magnitude_limit_count),
		 static_cast<unsigned long long>(
			 _prospective_slew_limit_count),
		 static_cast<unsigned long long>(
			 _prospective_headroom_limit_count),
		 static_cast<unsigned long long>(
			 _prospective_normalized_limit_count));

	PX4_INFO("moment_active_request frame=body_frd units=N_m ready=%d raw=[%.6f %.6f %.6f] transport=[%.6f %.6f %.6f] caps[rp/yaw]=%.3f/%.3fNm yaw_transport=0",
		 _input_baseline_valid
		 && _input_l1_valid
		 && _flight_envelope_output.inside
		 && _state_valid
		 && _timing_valid
		 && _motor_timing_valid
		 && _setpoint_pair_valid
		 && _actuator_authority_ok,
		 (double)_input_l1_debug.adaptive_command_unclamped.y,
		 (double)_input_l1_debug.adaptive_command_unclamped.z,
		 (double)_input_l1_debug.adaptive_command_unclamped.w,
		 (double)std::clamp(
			 _input_l1_debug.adaptive_command_unclamped.y,
			 -kMaximumTransportRollPitchMomentNm,
			 kMaximumTransportRollPitchMomentNm),
		 (double)std::clamp(
			 _input_l1_debug.adaptive_command_unclamped.z,
			 -kMaximumTransportRollPitchMomentNm,
			 kMaximumTransportRollPitchMomentNm),
		 0.0,
		 (double)kMaximumTransportRollPitchMomentNm,
		 (double)kMaximumTransportYawMomentNm);
	PX4_INFO("moment_active_request typed_handoff schema=%u sequence=%llu publications/failures=%llu/%llu shadow_only=0 apply_requested=%d",
		 (unsigned)kL1MomentCorrectionSchemaVersion,
		 static_cast<unsigned long long>(
			 _moment_handoff_sequence),
		 static_cast<unsigned long long>(
			 _moment_handoff_publish_count),
		 static_cast<unsigned long long>(
			 _moment_handoff_publish_failure_count),
		 _input_baseline_valid
		 && _input_l1_valid
		 && _flight_envelope_output.inside
		 && _state_valid
		 && _timing_valid
		 && _motor_timing_valid
		 && _setpoint_pair_valid
		 && _actuator_authority_ok);

	PX4_INFO("diagnostic_topic=debug_array publisher=multi id=%u name=%s schema=%.0f rate=50Hz publications=%llu failures=%llu",
		 (unsigned)l1_quad::kProspectiveDebugArrayId,
		 l1_quad::kProspectiveDebugArrayName,
		 (double)l1_quad::kProspectiveDebugSchemaVersion,
		 static_cast<unsigned long long>(
			 _diagnostic_publish_count),
		 static_cast<unsigned long long>(
			 _diagnostic_publish_failure_count));
	PX4_INFO("samples=%llu dt_samples=%llu timestamp_regressions=%llu transitions=%llu control_publications=0",
		 static_cast<unsigned long long>(_sample_count),
		 static_cast<unsigned long long>(_dt_sample_count),
		 static_cast<unsigned long long>(
			 _timestamp_regression_count),
		 static_cast<unsigned long long>(
			 _activation_transition_count));

	perf_print_counter(_loop_perf);
	perf_print_counter(_loop_interval_perf);
	return 0;
}

float L1QuadControl::maximumAbsolute(
	const l1_quad::Vector4f &value)
{
	return std::max({
		std::fabs(value.x),
		std::fabs(value.y),
		std::fabs(value.z),
		std::fabs(value.w)
	});
}


float L1QuadControl::maximumAbsolute3(const float value[3])
{
	if (!finite3(value)) {
		return std::numeric_limits<float>::infinity();
	}

	return std::max({
		std::fabs(value[0]),
		std::fabs(value[1]),
		std::fabs(value[2])
	});
}

float L1QuadControl::ageMs(hrt_abstime now, uint64_t timestamp)
{
	if (timestamp == 0 || now < timestamp) {
		return std::numeric_limits<float>::infinity();
	}

	return static_cast<float>(now - timestamp) * 1e-3f;
}

float L1QuadControl::skewMs(uint64_t first_timestamp, uint64_t second_timestamp)
{
	if (first_timestamp == 0 || second_timestamp == 0) {
		return std::numeric_limits<float>::infinity();
	}

	const uint64_t difference = (first_timestamp >= second_timestamp)
				    ? first_timestamp - second_timestamp
				    : second_timestamp - first_timestamp;

	return static_cast<float>(difference) * 1e-3f;
}

bool L1QuadControl::finite3(const float value[3])
{
	return PX4_ISFINITE(value[0]) && PX4_ISFINITE(value[1]) && PX4_ISFINITE(value[2]);
}

bool L1QuadControl::attitudeValid(const vehicle_attitude_s &attitude)
{
	if (attitude.timestamp_sample == 0) {
		return false;
	}

	float norm_squared = 0.f;

	for (float component : attitude.q) {
		if (!PX4_ISFINITE(component)) {
			return false;
		}

		norm_squared += component * component;
	}

	return PX4_ISFINITE(norm_squared) && std::fabs(norm_squared - 1.f) <= 0.1f;
}

bool L1QuadControl::localPositionValid(const vehicle_local_position_s &local_position)
{
	return local_position.timestamp_sample != 0
	       && local_position.xy_valid
	       && local_position.z_valid
	       && local_position.v_xy_valid
	       && local_position.v_z_valid
	       && PX4_ISFINITE(local_position.x)
	       && PX4_ISFINITE(local_position.y)
	       && PX4_ISFINITE(local_position.z)
	       && PX4_ISFINITE(local_position.vx)
	       && PX4_ISFINITE(local_position.vy)
	       && PX4_ISFINITE(local_position.vz);
}

bool L1QuadControl::homePositionValid(
	const home_position_s &home_position)
{
	return home_position.timestamp != 0
	       && home_position.valid_lpos
	       && PX4_ISFINITE(home_position.z);
}

int L1QuadControl::task_spawn(int argc, char *argv[])
{
	L1QuadControl *instance = new L1QuadControl();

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

int L1QuadControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int L1QuadControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

Milestone-7 PX4-native altitude-gated shadow harness for the L1 quadrotor project.

It preserves the A/B shadow predictors and adds a takeoff-relative altitude
envelope. Predictor qualification cannot begin below 0.75 m, requires one
continuous second of healthy state, timing, motor input, and allocator
authority, and resets below 0.50 m or on any landed / maybe-landed /
ground-contact indication. It publishes diagnostics only and cannot command
thrust, torque, actuators, arming, or vehicle modes.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("l1_quad_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int l1_quad_control_main(int argc, char *argv[])
{
	return ModuleBase::main(L1QuadControl::desc, argc, argv);
}
