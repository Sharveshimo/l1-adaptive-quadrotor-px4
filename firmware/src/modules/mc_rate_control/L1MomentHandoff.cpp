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

#include "L1MomentHandoff.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace l1_quad
{
namespace
{

constexpr float kFloatTolerance = 1e-6f;

float maximumAbsolute3(const float value[3])
{
	return std::max({
		std::fabs(value[0]),
		std::fabs(value[1]),
		std::fabs(value[2])
	});
}

float maximumAbsoluteDifference3(
	const float first[3],
	const float second[3])
{
	return std::max({
		std::fabs(first[0] - second[0]),
		std::fabs(first[1] - second[1]),
		std::fabs(first[2] - second[2])
	});
}

bool finite3(const float value[3])
{
	return std::isfinite(value[0])
	       && std::isfinite(value[1])
	       && std::isfinite(value[2]);
}

bool anyNonzero3(const float value[3])
{
	return maximumAbsolute3(value) > 1e-9f;
}

void check(
	bool condition,
	float error,
	L1MomentHandoffSelfTestResult &result)
{
	++result.checks;
	result.maximum_error =
		std::max(result.maximum_error, std::fabs(error));

	if (!condition) {
		++result.failures;
	}
}

L1MomentHandoffInput validInput()
{
	L1MomentHandoffInput input{};
	input.now = 1000000;
	input.local_timestamp_sample = 996000;
	input.local_torque_setpoint[0] = 0.10f;
	input.local_torque_setpoint[1] = -0.08f;
	input.local_torque_setpoint[2] = 0.02f;
	input.dt_s = 0.004f;
	input.tilt_rad = 0.02f;
	input.body_rate_norm_rad_s = 0.05f;
	input.request_updated = true;
	input.armed = true;
	input.rates_control_enabled = true;
	input.rotary_wing = true;
	input.landed = false;
	input.maybe_landed = false;
	input.attitude_valid = true;
	input.request.timestamp = 996000;
	input.request.timestamp_sample = 996000;
	input.request.sequence = 1;
	input.request.schema_version = 2;
	input.request.activation_state = 4;
	input.request.ready = true;
	input.request.shadow_only = false;
	input.request.apply_requested = true;
	input.request.flight_envelope_valid = true;
	input.request.observer_valid = true;
	input.request.timing_valid = true;
	input.request.authority_valid = true;
	input.request.body_frame_frd = true;
	input.request.units_n_m = true;

	input.request.raw_correction_moment_n_m[0] = 0.030f;
	input.request.raw_correction_moment_n_m[1] = -0.040f;
	input.request.raw_correction_moment_n_m[2] = 0.010f;
	input.request.correction_moment_n_m[0] = 0.020f;
	input.request.correction_moment_n_m[1] = -0.020f;
	input.request.correction_moment_n_m[2] = 0.f;
	input.request.baseline_moment_n_m[0] = 0.010f;
	input.request.baseline_moment_n_m[1] = -0.015f;
	input.request.baseline_moment_n_m[2] = 0.002f;
	input.request.proposed_moment_n_m[0] = 0.030f;
	input.request.proposed_moment_n_m[1] = -0.035f;
	input.request.proposed_moment_n_m[2] = 0.002f;
	input.request.source_torque_setpoint[0] = 0.10f;
	input.request.source_torque_setpoint[1] = -0.08f;
	input.request.source_torque_setpoint[2] = 0.02f;
	input.request.maximum_roll_pitch_correction_n_m = 0.020f;
	input.request.maximum_yaw_correction_n_m = 0.005f;
	return input;
}

L1MomentHandoffInput nextInput(
	const L1MomentHandoffInput &previous,
	std::uint32_t sequence)
{
	L1MomentHandoffInput input = previous;
	input.now += 4000;
	input.local_timestamp_sample += 4000;
	input.request.timestamp += 4000;
	input.request.timestamp_sample += 4000;
	input.request.sequence = sequence;
	input.request_updated = true;
	return input;
}

} // namespace

L1MomentHandoff::L1MomentHandoff(
	const L1MomentHandoffParameters &parameters) :
	_parameters(parameters)
{
}

void L1MomentHandoff::reset()
{
	_local_eligible = false;
	_have_sequence = false;
	_application_active = false;
	_last_sequence = 0;
	_last_request_timestamp = 0;
	_last_accepted_sequence = 0;

	for (float &value : _applied_moment_n_m) {
		value = 0.f;
	}

	_request_cycles = 0;
	_accepted_cycles = 0;
	_rejected_cycles = 0;
	_stale_cycles = 0;
	_sequence_reject_cycles = 0;
	_sample_reject_cycles = 0;
	_base_mismatch_cycles = 0;
	_validation_reject_cycles = 0;
	_direct_application_cycles = 0;
	_receiver_reset_events = 0;
	_margin_reject_cycles = 0;
	_slew_limited_cycles = 0;
}

bool L1MomentHandoff::parametersValid() const
{
	const float determinant =
		_parameters.normalized_roll_from_roll_n_m
		* _parameters.normalized_pitch_from_pitch_n_m
		- _parameters.normalized_roll_from_pitch_n_m
		* _parameters.normalized_pitch_from_roll_n_m;

	return _parameters.schema_version > 0
	       && _parameters.maximum_age_us > 0
	       && _parameters.maximum_sample_skew_us > 0
	       && std::isfinite(_parameters.maximum_base_error)
	       && _parameters.maximum_base_error > 0.f
	       && std::isfinite(
		       _parameters.maximum_raw_roll_pitch_moment_n_m)
	       && _parameters.maximum_raw_roll_pitch_moment_n_m > 0.f
	       && std::isfinite(
		       _parameters.maximum_raw_yaw_moment_n_m)
	       && _parameters.maximum_raw_yaw_moment_n_m > 0.f
	       && std::isfinite(
		       _parameters.maximum_transport_roll_pitch_correction_n_m)
	       && _parameters.maximum_transport_roll_pitch_correction_n_m > 0.f
	       && _parameters.maximum_transport_roll_pitch_correction_n_m
	       <= _parameters.maximum_raw_roll_pitch_moment_n_m
	       && std::isfinite(
		       _parameters.maximum_transport_yaw_correction_n_m)
	       && _parameters.maximum_transport_yaw_correction_n_m > 0.f
	       && _parameters.maximum_transport_yaw_correction_n_m
	       <= _parameters.maximum_raw_yaw_moment_n_m
	       && std::isfinite(
		       _parameters.maximum_baseline_moment_n_m)
	       && _parameters.maximum_baseline_moment_n_m > 0.f
	       && std::isfinite(
		       _parameters.maximum_candidate_moment_n_m)
	       && _parameters.maximum_candidate_moment_n_m
	       > _parameters.maximum_baseline_moment_n_m
	       && std::isfinite(
		       _parameters.maximum_absolute_input_torque_setpoint)
	       && _parameters.maximum_absolute_input_torque_setpoint > 0.f
	       && std::isfinite(
		       _parameters.maximum_absolute_output_torque_setpoint)
	       && _parameters.maximum_absolute_output_torque_setpoint > 0.f
	       && _parameters.maximum_absolute_output_torque_setpoint
	       <= _parameters.maximum_absolute_input_torque_setpoint
	       && std::isfinite(_parameters.maximum_tilt_rad)
	       && _parameters.maximum_tilt_rad > 0.f
	       && _parameters.maximum_tilt_rad < 1.570796327f
	       && std::isfinite(
		       _parameters.maximum_body_rate_rad_s)
	       && _parameters.maximum_body_rate_rad_s > 0.f
	       && std::isfinite(_parameters.maximum_dt_s)
	       && _parameters.maximum_dt_s > 0.f
	       && std::isfinite(
		       _parameters.maximum_applied_roll_pitch_moment_n_m)
	       && _parameters.maximum_applied_roll_pitch_moment_n_m > 0.f
	       && _parameters.maximum_applied_roll_pitch_moment_n_m
	       <= _parameters.maximum_transport_roll_pitch_correction_n_m
	       && std::isfinite(
		       _parameters.maximum_applied_slew_rate_n_m_per_s)
	       && _parameters.maximum_applied_slew_rate_n_m_per_s > 0.f
	       && std::isfinite(
		       _parameters.maximum_applied_normalized_torque)
	       && _parameters.maximum_applied_normalized_torque > 0.f
	       && std::isfinite(
		       _parameters.normalized_roll_from_roll_n_m)
	       && std::isfinite(
		       _parameters.normalized_roll_from_pitch_n_m)
	       && std::isfinite(
		       _parameters.normalized_pitch_from_roll_n_m)
	       && std::isfinite(
		       _parameters.normalized_pitch_from_pitch_n_m)
	       && std::isfinite(determinant)
	       && std::fabs(determinant) > 1e-6f;
}

std::uint64_t L1MomentHandoff::absoluteDifference(
	std::uint64_t first,
	std::uint64_t second)
{
	return first >= second ? first - second : second - first;
}

void L1MomentHandoff::resetApplication(
	L1MomentResetReason reason,
	L1MomentHandoffOutput &output)
{
	const bool had_application =
		_application_active
		|| anyNonzero3(_applied_moment_n_m);

	for (float &value : _applied_moment_n_m) {
		value = 0.f;
	}

	_application_active = false;

	if (had_application) {
		output.receiver_reset = true;
		output.reset_reason = reason;
		++_receiver_reset_events;
	}
}

L1MomentHandoffOutput L1MomentHandoff::update(
	const L1MomentHandoffInput &input)
{
	L1MomentHandoffOutput output{};
	output.request_updated = input.request_updated;
	output.application_enabled = _parameters.application_enabled;
	output.apply_requested = input.request.apply_requested;
	output.correction_applied = false;
	output.tilt_rad = input.tilt_rad;
	output.body_rate_norm_rad_s = input.body_rate_norm_rad_s;

	for (int axis = 0; axis < 3; ++axis) {
		output.output_torque_setpoint[axis] =
			input.local_torque_setpoint[axis];
	}

	output.attitude_valid =
		input.attitude_valid
		&& std::isfinite(input.tilt_rad);
	output.tilt_valid =
		output.attitude_valid
		&& input.tilt_rad >= 0.f
		&& input.tilt_rad <= _parameters.maximum_tilt_rad;
	output.body_rate_valid =
		std::isfinite(input.body_rate_norm_rad_s)
		&& input.body_rate_norm_rad_s >= 0.f
		&& input.body_rate_norm_rad_s
		<= _parameters.maximum_body_rate_rad_s;
	output.dt_valid =
		std::isfinite(input.dt_s)
		&& input.dt_s > 0.f
		&& input.dt_s <= _parameters.maximum_dt_s;
	output.local_eligible =
		input.armed
		&& input.rates_control_enabled
		&& input.rotary_wing
		&& !input.landed
		&& !input.maybe_landed
		&& output.attitude_valid
		&& output.tilt_valid
		&& output.body_rate_valid
		&& output.dt_valid;

	const bool local_gate_lost =
		!output.local_eligible
		&& _local_eligible;

	if (local_gate_lost) {
		_have_sequence = false;
		_last_sequence = 0;
		_last_request_timestamp = 0;
		_last_accepted_sequence = 0;
		resetApplication(
			L1MomentResetReason::LocalGateLost,
			output);
	}

	_local_eligible = output.local_eligible;

	const bool parameters_valid = parametersValid();
	output.request_received =
		input.request.timestamp != 0
		&& input.request.timestamp_sample != 0
		&& input.request.sequence != 0;

	if (output.request_received) {
		++_request_cycles;
	}

	const std::uint64_t request_age_us =
		input.now >= input.request.timestamp
		? input.now - input.request.timestamp
		: std::numeric_limits<std::uint64_t>::max();
	output.request_age_ms =
		request_age_us
		== std::numeric_limits<std::uint64_t>::max()
		? std::numeric_limits<float>::infinity()
		: static_cast<float>(request_age_us) * 1e-3f;
	output.fresh =
		output.request_received
		&& request_age_us <= _parameters.maximum_age_us;

	const std::uint64_t sample_skew_us = absoluteDifference(
		input.local_timestamp_sample,
		input.request.timestamp_sample);
	output.sample_skew_ms =
		static_cast<float>(sample_skew_us) * 1e-3f;
	output.sample_valid =
		output.request_received
		&& input.local_timestamp_sample != 0
		&& sample_skew_us
		<= _parameters.maximum_sample_skew_us;

	if (!output.request_received || !output.local_eligible) {
		output.sequence_valid = false;

	} else if (input.request_updated) {
		output.sequence_valid =
			!_have_sequence
			|| (
				input.request.sequence > _last_sequence
				&& input.request.timestamp
				>= _last_request_timestamp
			);

		if (output.sequence_valid) {
			_have_sequence = true;
			_last_sequence = input.request.sequence;
			_last_request_timestamp =
				input.request.timestamp;
		}

	} else {
		output.sequence_valid =
			_have_sequence
			&& input.request.sequence == _last_sequence
			&& input.request.timestamp
			== _last_request_timestamp;
	}

	output.finite =
		finite3(input.local_torque_setpoint)
		&& finite3(input.request.raw_correction_moment_n_m)
		&& finite3(input.request.correction_moment_n_m)
		&& finite3(input.request.baseline_moment_n_m)
		&& finite3(input.request.proposed_moment_n_m)
		&& finite3(input.request.source_torque_setpoint)
		&& std::isfinite(
			input.request.maximum_roll_pitch_correction_n_m)
		&& std::isfinite(
			input.request.maximum_yaw_correction_n_m);

	output.source_flags_valid =
		input.request.schema_version
		== _parameters.schema_version
		&& input.request.ready
		&& !input.request.shadow_only
		&& input.request.apply_requested
		&& input.request.flight_envelope_valid
		&& input.request.observer_valid
		&& input.request.timing_valid
		&& input.request.authority_valid
		&& input.request.body_frame_frd
		&& input.request.units_n_m;

	if (output.local_eligible
	    && _have_sequence
	    && (!output.fresh || !output.source_flags_valid)) {
		_have_sequence = false;
		_last_sequence = 0;
		_last_request_timestamp = 0;
		_last_accepted_sequence = 0;
		output.sequence_valid = false;
	}

	output.bounds_valid =
		output.finite
		&& input.request.maximum_roll_pitch_correction_n_m
		> 0.f
		&& input.request.maximum_roll_pitch_correction_n_m
		<= _parameters
			.maximum_transport_roll_pitch_correction_n_m
		&& input.request.maximum_yaw_correction_n_m > 0.f
		&& input.request.maximum_yaw_correction_n_m
		<= _parameters.maximum_transport_yaw_correction_n_m
		&& std::fabs(
			input.request.raw_correction_moment_n_m[0])
		<= _parameters.maximum_raw_roll_pitch_moment_n_m
		&& std::fabs(
			input.request.raw_correction_moment_n_m[1])
		<= _parameters.maximum_raw_roll_pitch_moment_n_m
		&& std::fabs(
			input.request.raw_correction_moment_n_m[2])
		<= _parameters.maximum_raw_yaw_moment_n_m
		&& std::fabs(input.request.correction_moment_n_m[0])
		<= input.request.maximum_roll_pitch_correction_n_m
		+ kFloatTolerance
		&& std::fabs(input.request.correction_moment_n_m[1])
		<= input.request.maximum_roll_pitch_correction_n_m
		+ kFloatTolerance
		&& std::fabs(input.request.correction_moment_n_m[2])
		<= kFloatTolerance
		&& maximumAbsolute3(input.request.baseline_moment_n_m)
		<= _parameters.maximum_baseline_moment_n_m
		&& maximumAbsolute3(input.request.proposed_moment_n_m)
		<= _parameters.maximum_candidate_moment_n_m
		&& maximumAbsolute3(input.request.source_torque_setpoint)
		<= _parameters.maximum_absolute_input_torque_setpoint
		&& maximumAbsolute3(input.local_torque_setpoint)
		<= _parameters.maximum_absolute_input_torque_setpoint;

	output.clamp_identity_valid = output.finite;

	for (int axis = 0; axis < 2; ++axis) {
		const float expected = std::clamp(
			input.request.raw_correction_moment_n_m[axis],
			-input.request.maximum_roll_pitch_correction_n_m,
			input.request.maximum_roll_pitch_correction_n_m);
		output.clamp_identity_valid =
			output.clamp_identity_valid
			&& std::fabs(
				input.request.correction_moment_n_m[axis]
				- expected) <= kFloatTolerance;
	}

	output.clamp_identity_valid =
		output.clamp_identity_valid
		&& std::fabs(
			input.request.correction_moment_n_m[2])
		<= kFloatTolerance;

	output.proposal_identity_valid = output.finite;

	for (int axis = 0; axis < 3; ++axis) {
		const float expected =
			input.request.baseline_moment_n_m[axis]
			+ input.request.correction_moment_n_m[axis];
		output.proposal_identity_valid =
			output.proposal_identity_valid
			&& std::fabs(
				input.request.proposed_moment_n_m[axis]
				- expected) <= kFloatTolerance;
	}

	output.base_error = maximumAbsoluteDifference3(
		input.request.source_torque_setpoint,
		input.local_torque_setpoint);
	output.base_match =
		output.finite
		&& output.base_error <= _parameters.maximum_base_error;

	output.accepted =
		parameters_valid
		&& output.request_received
		&& output.request_updated
		&& output.fresh
		&& output.sequence_valid
		&& output.sample_valid
		&& output.finite
		&& output.source_flags_valid
		&& output.bounds_valid
		&& output.clamp_identity_valid
		&& output.proposal_identity_valid
		&& output.base_match
		&& output.local_eligible;

	if (output.accepted) {
		++_accepted_cycles;
		_last_accepted_sequence = input.request.sequence;

	} else if (output.request_received) {
		++_rejected_cycles;

		if (!output.fresh) {
			++_stale_cycles;
		}

		if (!output.sequence_valid) {
			++_sequence_reject_cycles;
		}

		if (!output.sample_valid) {
			++_sample_reject_cycles;
		}

		if (!output.base_match) {
			++_base_mismatch_cycles;
		}

		if (!output.finite
		    || !output.source_flags_valid
		    || !output.bounds_valid
		    || !output.clamp_identity_valid
		    || !output.proposal_identity_valid) {
			++_validation_reject_cycles;
		}
	}

	if (!output.accepted
	    || !output.application_enabled
	    || !output.apply_requested) {
		resetApplication(
			L1MomentResetReason::RequestRejected,
			output);

		for (int axis = 0; axis < 3; ++axis) {
			output.receiver_applied_moment_n_m[axis] =
				_applied_moment_n_m[axis];
		}

		output.output_error = maximumAbsoluteDifference3(
			output.output_torque_setpoint,
			input.local_torque_setpoint);
		return output;
	}

	output.receiver_target_moment_n_m[0] = std::clamp(
		input.request.correction_moment_n_m[0],
		-_parameters.maximum_applied_roll_pitch_moment_n_m,
		_parameters.maximum_applied_roll_pitch_moment_n_m);
	output.receiver_target_moment_n_m[1] = std::clamp(
		input.request.correction_moment_n_m[1],
		-_parameters.maximum_applied_roll_pitch_moment_n_m,
		_parameters.maximum_applied_roll_pitch_moment_n_m);
	output.receiver_target_moment_n_m[2] = 0.f;

	const float maximum_step =
		_parameters.maximum_applied_slew_rate_n_m_per_s
		* input.dt_s;

	for (int axis = 0; axis < 2; ++axis) {
		const float error =
			output.receiver_target_moment_n_m[axis]
			- _applied_moment_n_m[axis];
		const float step = std::clamp(
			error,
			-maximum_step,
			maximum_step);

		if (std::fabs(error - step) > kFloatTolerance) {
			output.application_slew_limited = true;
		}

		_applied_moment_n_m[axis] += step;
		output.receiver_applied_moment_n_m[axis] =
			_applied_moment_n_m[axis];
	}

	_applied_moment_n_m[2] = 0.f;
	output.receiver_applied_moment_n_m[2] = 0.f;

	if (output.application_slew_limited) {
		++_slew_limited_cycles;
	}

	const float normalized_roll =
		_parameters.normalized_roll_from_roll_n_m
		* output.receiver_applied_moment_n_m[0]
		+ _parameters.normalized_roll_from_pitch_n_m
		* output.receiver_applied_moment_n_m[1];
	const float normalized_pitch =
		_parameters.normalized_pitch_from_roll_n_m
		* output.receiver_applied_moment_n_m[0]
		+ _parameters.normalized_pitch_from_pitch_n_m
		* output.receiver_applied_moment_n_m[1];

	output.normalized_torque_correction[0] = std::clamp(
		normalized_roll,
		-_parameters.maximum_applied_normalized_torque,
		_parameters.maximum_applied_normalized_torque);
	output.normalized_torque_correction[1] = std::clamp(
		normalized_pitch,
		-_parameters.maximum_applied_normalized_torque,
		_parameters.maximum_applied_normalized_torque);
	output.normalized_torque_correction[2] = 0.f;

	float candidate[3] {
		input.local_torque_setpoint[0]
		+ output.normalized_torque_correction[0],
		input.local_torque_setpoint[1]
		+ output.normalized_torque_correction[1],
		input.local_torque_setpoint[2]
	};

	output.candidate_in_margin =
		finite3(candidate)
		&& maximumAbsolute3(candidate)
		<= _parameters.maximum_absolute_output_torque_setpoint;

	if (!output.candidate_in_margin) {
		++_margin_reject_cycles;
		resetApplication(
			L1MomentResetReason::CandidateOutOfMargin,
			output);

		for (int axis = 0; axis < 3; ++axis) {
			output.receiver_applied_moment_n_m[axis] = 0.f;
			output.normalized_torque_correction[axis] = 0.f;
			output.output_torque_setpoint[axis] =
				input.local_torque_setpoint[axis];
		}

		output.output_error = maximumAbsoluteDifference3(
			output.output_torque_setpoint,
			input.local_torque_setpoint);
		return output;
	}

	float expected_output[3]{};

	for (int axis = 0; axis < 3; ++axis) {
		output.output_torque_setpoint[axis] = candidate[axis];
		expected_output[axis] =
			input.local_torque_setpoint[axis]
			+ output.normalized_torque_correction[axis];
	}

	output.output_error = maximumAbsoluteDifference3(
		output.output_torque_setpoint,
		expected_output);
	output.correction_applied =
		anyNonzero3(output.normalized_torque_correction);
	_application_active = output.correction_applied;

	if (output.correction_applied) {
		++_direct_application_cycles;
	}

	return output;
}

L1MomentHandoffSelfTestResult
L1MomentHandoff::runSelfTest()
{
	L1MomentHandoffSelfTestResult result{};
	L1MomentHandoff monitor{};
	L1MomentHandoffInput input = validInput();
	L1MomentHandoffOutput output = monitor.update(input);

	check(output.request_received, 0.f, result);
	check(output.request_updated, 0.f, result);
	check(output.fresh, 0.f, result);
	check(output.sequence_valid, 0.f, result);
	check(output.sample_valid, 0.f, result);
	check(output.finite, 0.f, result);
	check(output.source_flags_valid, 0.f, result);
	check(output.bounds_valid, 0.f, result);
	check(output.clamp_identity_valid, 0.f, result);
	check(output.proposal_identity_valid, 0.f, result);
	check(output.base_match, output.base_error, result);
	check(output.attitude_valid, 0.f, result);
	check(output.tilt_valid, 0.f, result);
	check(output.body_rate_valid, 0.f, result);
	check(output.dt_valid, 0.f, result);
	check(output.local_eligible, 0.f, result);
	check(output.accepted, 0.f, result);
	check(output.application_enabled, 0.f, result);
	check(output.apply_requested, 0.f, result);
	check(output.candidate_in_margin, 0.f, result);
	check(output.application_slew_limited, 0.f, result);
	check(output.correction_applied, 0.f, result);
	check(std::fabs(
		      output.receiver_target_moment_n_m[0]
		      - 0.00025f) <= kFloatTolerance,
	      output.receiver_target_moment_n_m[0] - 0.00025f,
	      result);
	check(std::fabs(
		      output.receiver_target_moment_n_m[1]
		      + 0.00025f) <= kFloatTolerance,
	      output.receiver_target_moment_n_m[1] + 0.00025f,
	      result);
	check(std::fabs(
		      output.receiver_applied_moment_n_m[0]
		      - 0.000001f) <= kFloatTolerance,
	      output.receiver_applied_moment_n_m[0] - 0.000001f,
	      result);
	check(std::fabs(
		      output.receiver_applied_moment_n_m[1]
		      + 0.000001f) <= kFloatTolerance,
	      output.receiver_applied_moment_n_m[1] + 0.000001f,
	      result);
	check(std::fabs(
		      output.receiver_applied_moment_n_m[2])
	      <= kFloatTolerance,
	      output.receiver_applied_moment_n_m[2],
	      result);
	check(std::fabs(
		      output.normalized_torque_correction[2])
	      <= kFloatTolerance,
	      output.normalized_torque_correction[2],
	      result);
	check(output.output_error <= kFloatTolerance,
	      output.output_error, result);
	check(monitor.acceptedCycles() == 1, 0.f, result);
	check(monitor.directApplicationCycles() == 1, 0.f, result);
	check(monitor.lastAcceptedSequence() == 1, 0.f, result);

	for (std::uint32_t sequence = 2;
	     sequence <= 260;
	     ++sequence) {
		input = nextInput(input, sequence);
		output = monitor.update(input);
	}

	check(output.accepted, 0.f, result);
	check(output.correction_applied, 0.f, result);
	check(std::fabs(
		      output.receiver_applied_moment_n_m[0]
		      - 0.00025f) <= 2.f * kFloatTolerance,
	      output.receiver_applied_moment_n_m[0] - 0.00025f,
	      result);
	check(std::fabs(
		      output.receiver_applied_moment_n_m[1]
		      + 0.00025f) <= 2.f * kFloatTolerance,
	      output.receiver_applied_moment_n_m[1] + 0.00025f,
	      result);
	check(std::fabs(
		      output.normalized_torque_correction[0]
		      - 0.0000718714355f)
	      <= 2.f * kFloatTolerance,
	      output.normalized_torque_correction[0]
	      - 0.0000718714355f,
	      result);
	check(std::fabs(
		      output.normalized_torque_correction[1]
		      + 0.000043850335f)
	      <= 2.f * kFloatTolerance,
	      output.normalized_torque_correction[1]
	      + 0.000043850335f,
	      result);
	check(maximumAbsolute3(
		      output.normalized_torque_correction)
	      <= 0.00008f + kFloatTolerance,
	      maximumAbsolute3(
		      output.normalized_torque_correction)
	      - 0.00008f,
	      result);

	L1MomentHandoffInput stale = nextInput(input, 261);
	stale.now += 25000;
	output = monitor.update(stale);
	check(!output.fresh, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(output.receiver_reset, 0.f, result);
	check(output.reset_reason
	      == L1MomentResetReason::RequestRejected,
	      0.f, result);
	check(maximumAbsoluteDifference3(
		      output.output_torque_setpoint,
		      stale.local_torque_setpoint)
	      <= kFloatTolerance,
	      output.output_error,
	      result);

	L1MomentHandoff sequence_monitor{};
	L1MomentHandoffInput sequence = validInput();
	output = sequence_monitor.update(sequence);
	check(output.accepted, 0.f, result);
	sequence = nextInput(sequence, 1);
	output = sequence_monitor.update(sequence);
	check(!output.sequence_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1MomentHandoff restart_monitor{};
	L1MomentHandoffInput restart = validInput();
	restart.request.sequence = 100;
	output = restart_monitor.update(restart);
	check(output.accepted, 0.f, result);
	restart = nextInput(restart, 101);
	restart.landed = true;
	output = restart_monitor.update(restart);
	check(!output.local_eligible, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(output.receiver_reset, 0.f, result);
	check(output.reset_reason
	      == L1MomentResetReason::LocalGateLost,
	      0.f, result);
	restart = nextInput(restart, 1);
	restart.landed = false;
	output = restart_monitor.update(restart);
	check(output.sequence_valid, 0.f, result);
	check(output.accepted, 0.f, result);

	L1MomentHandoff sample_monitor{};
	L1MomentHandoffInput sample = validInput();
	sample.request.timestamp_sample -= 20000;
	output = sample_monitor.update(sample);
	check(!output.sample_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff shadow_monitor{};
	L1MomentHandoffInput shadow = validInput();
	shadow.request.shadow_only = true;
	shadow.request.apply_requested = false;
	output = shadow_monitor.update(shadow);
	check(!output.source_flags_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1MomentHandoff yaw_monitor{};
	L1MomentHandoffInput yaw_bad = validInput();
	yaw_bad.request.correction_moment_n_m[2] = 0.001f;
	yaw_bad.request.proposed_moment_n_m[2] = 0.003f;
	output = yaw_monitor.update(yaw_bad);
	check(!output.bounds_valid, 0.f, result);
	check(!output.clamp_identity_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1MomentHandoff axis_monitor{};
	L1MomentHandoffInput axis_bad = validInput();
	std::swap(
		axis_bad.request.correction_moment_n_m[0],
		axis_bad.request.correction_moment_n_m[1]);
	output = axis_monitor.update(axis_bad);
	check(!output.clamp_identity_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff proposal_monitor{};
	L1MomentHandoffInput proposal_bad = validInput();
	proposal_bad.request.proposed_moment_n_m[2] += 0.001f;
	output = proposal_monitor.update(proposal_bad);
	check(!output.proposal_identity_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff base_monitor{};
	L1MomentHandoffInput base_bad = validInput();
	base_bad.local_torque_setpoint[0] = 0.30f;
	output = base_monitor.update(base_bad);
	check(!output.base_match, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff tilt_monitor{};
	L1MomentHandoffInput tilt_bad = validInput();
	tilt_bad.tilt_rad = 0.3f;
	output = tilt_monitor.update(tilt_bad);
	check(!output.tilt_valid, 0.f, result);
	check(!output.local_eligible, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff rate_monitor{};
	L1MomentHandoffInput rate_bad = validInput();
	rate_bad.body_rate_norm_rad_s = 1.5f;
	output = rate_monitor.update(rate_bad);
	check(!output.body_rate_valid, 0.f, result);
	check(!output.local_eligible, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff dt_monitor{};
	L1MomentHandoffInput dt_bad = validInput();
	dt_bad.dt_s = 0.f;
	output = dt_monitor.update(dt_bad);
	check(!output.dt_valid, 0.f, result);
	check(!output.local_eligible, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff bound_monitor{};
	L1MomentHandoffInput bound_bad = validInput();
	bound_bad.request.raw_correction_moment_n_m[0] = 2.f;
	bound_bad.request.correction_moment_n_m[0] = 0.020f;
	output = bound_monitor.update(bound_bad);
	check(!output.bounds_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff finite_monitor{};
	L1MomentHandoffInput finite_bad = validInput();
	finite_bad.request.raw_correction_moment_n_m[1] =
		std::numeric_limits<float>::quiet_NaN();
	output = finite_monitor.update(finite_bad);
	check(!output.finite, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1MomentHandoff margin_monitor{};
	L1MomentHandoffInput margin = validInput();
	margin.local_torque_setpoint[0] = 1.f;
	margin.request.source_torque_setpoint[0] = 1.f;
	margin.request.correction_moment_n_m[1] = 0.f;
	margin.request.raw_correction_moment_n_m[1] = 0.f;
	margin.request.proposed_moment_n_m[1] =
		margin.request.baseline_moment_n_m[1];
	output = margin_monitor.update(margin);
	check(output.accepted, 0.f, result);
	check(!output.candidate_in_margin, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(maximumAbsoluteDifference3(
		      output.output_torque_setpoint,
		      margin.local_torque_setpoint)
	      <= kFloatTolerance,
	      output.output_error,
	      result);

	L1MomentHandoffParameters disabled_parameters{};
	disabled_parameters.application_enabled = false;
	L1MomentHandoff disabled_monitor{disabled_parameters};
	output = disabled_monitor.update(validInput());
	check(output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(maximumAbsoluteDifference3(
		      output.output_torque_setpoint,
		      validInput().local_torque_setpoint)
	      <= kFloatTolerance,
	      output.output_error,
	      result);

	L1MomentHandoffParameters invalid_parameters{};
	invalid_parameters.maximum_candidate_moment_n_m = 0.5f;
	L1MomentHandoff invalid_monitor{invalid_parameters};
	output = invalid_monitor.update(validInput());
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
