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

#include "L1ThrustHandoff.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace l1_quad
{
namespace
{

constexpr float kFloatTolerance = 1e-5f;
constexpr float kNearZeroCorrectionN = 1e-3f;
constexpr float kNearZeroDeltaZ = 5e-5f;

void check(
	bool condition,
	float error,
	L1ThrustHandoffSelfTestResult &result)
{
	++result.checks;
	result.maximum_error =
		std::max(result.maximum_error, std::fabs(error));

	if (!condition) {
		++result.failures;
	}
}

L1ThrustHandoffInput validInput()
{
	L1ThrustHandoffInput input{};
	input.now = 1000000;
	input.local_timestamp_sample = 996000;
	input.local_thrust_z = -0.73f;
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
	input.request.schema_version = 1;
	input.request.activation_state = 4;
	input.request.ready = true;
	input.request.thrust_only = true;
	input.request.apply_requested = false;
	input.request.flight_envelope_valid = true;
	input.request.observer_valid = true;
	input.request.timing_valid = true;
	input.request.authority_valid = true;
	input.request.correction_n = 0.5f;
	input.request.thrust_z_delta = -0.0106f;
	input.request.source_thrust_z = -0.73f;
	input.request.proposed_thrust_z = -0.7406f;
	input.request.maximum_correction_n = 0.5f;
	input.request.maximum_slew_rate_n_per_s = 0.5f;
	return input;
}

L1ThrustHandoffParameters activeParameters()
{
	L1ThrustHandoffParameters parameters{};
	parameters.application_enabled = true;
	return parameters;
}

L1ThrustHandoffInput nextInput(
	const L1ThrustHandoffInput &previous,
	std::uint32_t sequence)
{
	L1ThrustHandoffInput input = previous;
	input.now += 4000;
	input.local_timestamp_sample += 4000;
	input.request.timestamp += 4000;
	input.request.timestamp_sample += 4000;
	input.request.sequence = sequence;
	input.request_updated = true;
	return input;
}

} // namespace

L1ThrustHandoff::L1ThrustHandoff(
	const L1ThrustHandoffParameters &parameters) :
	_parameters(parameters)
{
}

void L1ThrustHandoff::resetAcceptanceState()
{
	_have_sequence = false;
	_last_sequence = 0;
	_last_request_timestamp = 0;
	_last_accepted_sequence = 0;
}

void L1ThrustHandoff::resetApplicationState()
{
	_application_engaged = false;
	_applied_correction_n = 0.f;
	_delta_per_newton = 0.f;
}

void L1ThrustHandoff::recordReceiverReset(
	L1ThrustHandoffResetReason reason,
	L1ThrustHandoffOutput &output)
{
	resetAcceptanceState();
	resetApplicationState();
	++_receiver_reset_events;
	_last_reset_reason = reason;
	output.receiver_reset = true;
	output.reset_reason = reason;
	output.sequence_valid = false;
	output.accepted = false;
	output.correction_applied = false;
	output.receiver_applied_correction_n = 0.f;
	output.applied_delta_z = 0.f;
}

void L1ThrustHandoff::reset()
{
	resetAcceptanceState();
	resetApplicationState();
	_local_eligible = false;

	_request_cycles = 0;
	_accepted_cycles = 0;
	_rejected_cycles = 0;
	_stale_cycles = 0;
	_sequence_reject_cycles = 0;
	_sample_reject_cycles = 0;
	_base_mismatch_cycles = 0;
	_finite_reject_cycles = 0;
	_source_flag_reject_cycles = 0;
	_bounds_reject_cycles = 0;
	_identity_reject_cycles = 0;
	_local_eligibility_reject_cycles = 0;
	_candidate_margin_reject_cycles = 0;
	_local_gate_entry_events = 0;
	_local_gate_exit_events = 0;
	_local_gate_reset_events = 0;
	_receiver_reset_events = 0;
	_last_reset_reason = L1ThrustHandoffResetReason::None;
	_direct_application_cycles = 0;
}

bool L1ThrustHandoff::parametersValid() const
{
	return _parameters.schema_version > 0
	       && _parameters.maximum_age_us > 0
	       && _parameters.maximum_sample_skew_us > 0
	       && std::isfinite(_parameters.maximum_base_error)
	       && _parameters.maximum_base_error > 0.f
	       && std::isfinite(_parameters.maximum_correction_n)
	       && _parameters.maximum_correction_n > 0.f
	       && std::isfinite(_parameters.maximum_absolute_delta_z)
	       && _parameters.maximum_absolute_delta_z > 0.f
	       && std::isfinite(_parameters.minimum_candidate_thrust_z)
	       && std::isfinite(_parameters.maximum_candidate_thrust_z)
	       && _parameters.minimum_candidate_thrust_z
	       < _parameters.maximum_candidate_thrust_z
	       && std::isfinite(_parameters.maximum_tilt_rad)
	       && _parameters.maximum_tilt_rad > 0.f
	       && _parameters.maximum_tilt_rad < 1.570796327f
	       && std::isfinite(_parameters.maximum_body_rate_rad_s)
	       && _parameters.maximum_body_rate_rad_s > 0.f
	       && std::isfinite(
		       _parameters.maximum_applied_correction_n)
	       && _parameters.maximum_applied_correction_n > 0.f
	       && _parameters.maximum_applied_correction_n
	       <= _parameters.maximum_correction_n
	       && std::isfinite(
		       _parameters.maximum_applied_slew_rate_n_per_s)
	       && _parameters.maximum_applied_slew_rate_n_per_s > 0.f
	       && std::isfinite(
		       _parameters.maximum_applied_absolute_delta_z)
	       && _parameters.maximum_applied_absolute_delta_z > 0.f
	       && _parameters.maximum_applied_absolute_delta_z
	       <= _parameters.maximum_absolute_delta_z;
}

std::uint64_t L1ThrustHandoff::absoluteDifference(
	std::uint64_t first,
	std::uint64_t second)
{
	return first >= second ? first - second : second - first;
}

L1ThrustHandoffOutput L1ThrustHandoff::update(
	const L1ThrustHandoffInput &input)
{
	L1ThrustHandoffOutput output{};
	output.request_updated = input.request_updated;
	output.application_enabled = _parameters.application_enabled;
	output.apply_requested = input.request.apply_requested;
	output.output_thrust_z = input.local_thrust_z;
	output.tilt_rad = input.tilt_rad;
	output.body_rate_norm_rad_s =
		input.body_rate_norm_rad_s;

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

	output.local_eligible =
		input.armed
		&& input.rates_control_enabled
		&& input.rotary_wing
		&& !input.landed
		&& !input.maybe_landed
		&& output.attitude_valid
		&& output.tilt_valid
		&& output.body_rate_valid;
	output.local_gate_entered =
		output.local_eligible && !_local_eligible;
	output.local_gate_lost =
		!output.local_eligible && _local_eligible;

	if (output.local_gate_entered) {
		++_local_gate_entry_events;
	}

	if (output.local_gate_lost) {
		++_local_gate_exit_events;
		++_local_gate_reset_events;
		recordReceiverReset(
			L1ThrustHandoffResetReason::LocalEligibilityLost,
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
		(input.now >= input.request.timestamp)
		? input.now - input.request.timestamp
		: std::numeric_limits<std::uint64_t>::max();

	output.request_age_ms =
		request_age_us == std::numeric_limits<std::uint64_t>::max()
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
			_last_request_timestamp = input.request.timestamp;
		}

	} else {
		output.sequence_valid =
			_have_sequence
			&& input.request.sequence == _last_sequence
			&& input.request.timestamp == _last_request_timestamp;
	}

	output.finite =
		std::isfinite(input.local_thrust_z)
		&& std::isfinite(input.dt_s)
		&& input.dt_s > 0.f
		&& input.dt_s <= 0.02f
		&& std::isfinite(input.request.correction_n)
		&& std::isfinite(input.request.thrust_z_delta)
		&& std::isfinite(input.request.source_thrust_z)
		&& std::isfinite(input.request.proposed_thrust_z)
		&& std::isfinite(input.request.maximum_correction_n)
		&& std::isfinite(
			input.request.maximum_slew_rate_n_per_s);

	const bool apply_intent_valid =
		_parameters.application_enabled
		? input.request.apply_requested
		: !input.request.apply_requested;

	output.source_flags_valid =
		input.request.schema_version
		== _parameters.schema_version
		&& input.request.ready
		&& input.request.thrust_only
		&& apply_intent_valid
		&& input.request.flight_envelope_valid
		&& input.request.observer_valid
		&& input.request.timing_valid
		&& input.request.authority_valid;

	output.bounds_valid =
		output.finite
		&& input.request.maximum_correction_n > 0.f
		&& input.request.maximum_correction_n
		<= _parameters.maximum_correction_n
		&& input.request.maximum_slew_rate_n_per_s > 0.f
		&& input.request.maximum_slew_rate_n_per_s <= 1.f
		&& std::fabs(input.request.correction_n)
		<= input.request.maximum_correction_n + kFloatTolerance
		&& std::fabs(input.request.thrust_z_delta)
		<= _parameters.maximum_absolute_delta_z
		+ kFloatTolerance;

	const float correction_magnitude_n =
		std::fabs(input.request.correction_n);
	const float delta_magnitude =
		std::fabs(input.request.thrust_z_delta);
	const bool correction_zero =
		correction_magnitude_n <= kFloatTolerance;
	const bool delta_zero =
		delta_magnitude <= kFloatTolerance;
	const bool near_zero_pair =
		correction_magnitude_n <= kNearZeroCorrectionN
		&& delta_magnitude <= kNearZeroDeltaZ;
	const bool strict_opposite_sign =
		!correction_zero
		&& !delta_zero
		&& input.request.correction_n
		* input.request.thrust_z_delta < 0.f;
	output.sign_valid =
		near_zero_pair || strict_opposite_sign;

	const float source_identity_error =
		input.request.proposed_thrust_z
		- (
			input.request.source_thrust_z
			+ input.request.thrust_z_delta
		);
	output.identity_valid =
		output.finite
		&& std::fabs(source_identity_error) <= kFloatTolerance;

	output.base_error =
		input.request.source_thrust_z - input.local_thrust_z;
	output.base_match =
		output.finite
		&& std::fabs(output.base_error)
		<= _parameters.maximum_base_error;

	float requested_delta_per_newton = 0.f;
	bool requested_ratio_valid = false;

	if (!near_zero_pair) {
		output.receiver_limited_correction_n =
			std::clamp(
				input.request.correction_n,
				-_parameters.maximum_applied_correction_n,
				_parameters.maximum_applied_correction_n);

		const float correction_ratio =
			output.receiver_limited_correction_n
			/ input.request.correction_n;
		output.receiver_target_delta_z =
			input.request.thrust_z_delta
			* correction_ratio;

		requested_delta_per_newton =
			input.request.thrust_z_delta
			/ input.request.correction_n;
		requested_ratio_valid =
			std::isfinite(requested_delta_per_newton)
			&& requested_delta_per_newton < 0.f;
	}

	output.receiver_target_delta_z =
		std::clamp(
			output.receiver_target_delta_z,
			-_parameters.maximum_applied_absolute_delta_z,
			_parameters.maximum_applied_absolute_delta_z);
	output.candidate_thrust_z =
		input.local_thrust_z
		+ output.receiver_target_delta_z;

	const bool source_candidate_in_margin =
		std::isfinite(input.request.proposed_thrust_z)
		&& input.request.proposed_thrust_z
		>= _parameters.minimum_candidate_thrust_z
		&& input.request.proposed_thrust_z
		<= _parameters.maximum_candidate_thrust_z;
	const bool receiver_candidate_in_margin =
		std::isfinite(output.candidate_thrust_z)
		&& output.candidate_thrust_z
		>= _parameters.minimum_candidate_thrust_z
		&& output.candidate_thrust_z
		<= _parameters.maximum_candidate_thrust_z;
	output.candidate_in_margin =
		source_candidate_in_margin
		&& receiver_candidate_in_margin;

	output.accepted =
		parameters_valid
		&& output.request_received
		&& output.fresh
		&& output.sequence_valid
		&& output.sample_valid
		&& output.finite
		&& output.source_flags_valid
		&& output.bounds_valid
		&& output.sign_valid
		&& output.identity_valid
		&& output.base_match
		&& output.local_eligible
		&& output.candidate_in_margin;

	const bool application_gate =
		output.accepted
		&& _parameters.application_enabled
		&& input.request.apply_requested;

	if (application_gate) {
		_application_engaged = true;

		if (requested_ratio_valid) {
			_delta_per_newton =
				requested_delta_per_newton;
		}

		const float maximum_step =
			_parameters.maximum_applied_slew_rate_n_per_s
			* input.dt_s;
		const float correction_error =
			output.receiver_limited_correction_n
			- _applied_correction_n;
		const float correction_step =
			std::clamp(
				correction_error,
				-maximum_step,
				maximum_step);
		output.application_slew_limited =
			std::fabs(correction_error)
			> maximum_step + kFloatTolerance;
		_applied_correction_n += correction_step;

		output.receiver_applied_correction_n =
			_applied_correction_n;
		output.applied_delta_z =
			std::clamp(
				_applied_correction_n * _delta_per_newton,
				-_parameters
					.maximum_applied_absolute_delta_z,
				_parameters
					.maximum_applied_absolute_delta_z);
		output.output_thrust_z =
			input.local_thrust_z
			+ output.applied_delta_z;
		output.correction_applied =
			std::fabs(
				output.receiver_applied_correction_n)
			> 1e-7f;

	} else {
		const bool application_state_present =
			_application_engaged
			|| std::fabs(_applied_correction_n)
			> kFloatTolerance;

		if (application_state_present
		    && !output.receiver_reset) {
			recordReceiverReset(
				L1ThrustHandoffResetReason::ApplicationGateLost,
				output);
		}

		output.receiver_applied_correction_n = 0.f;
		output.applied_delta_z = 0.f;
		output.output_thrust_z = input.local_thrust_z;
		output.correction_applied = false;
	}

	if (output.accepted) {
		++_accepted_cycles;
		_last_accepted_sequence = input.request.sequence;

	} else if (output.request_received) {
		++_rejected_cycles;
	}

	if (output.request_received && !output.fresh) {
		++_stale_cycles;
	}

	if (output.request_received && !output.sequence_valid) {
		++_sequence_reject_cycles;
	}

	if (output.request_received && !output.sample_valid) {
		++_sample_reject_cycles;
	}

	if (output.request_received && !output.base_match) {
		++_base_mismatch_cycles;
	}

	if (output.request_received && !output.finite) {
		++_finite_reject_cycles;
	}

	if (output.request_received && !output.source_flags_valid) {
		++_source_flag_reject_cycles;
	}

	if (output.request_received && !output.bounds_valid) {
		++_bounds_reject_cycles;
	}

	if (output.request_received
	    && (!output.sign_valid || !output.identity_valid)) {
		++_identity_reject_cycles;
	}

	if (output.request_received && !output.local_eligible) {
		++_local_eligibility_reject_cycles;
	}

	if (output.request_received && !output.candidate_in_margin) {
		++_candidate_margin_reject_cycles;
	}

	if (output.correction_applied) {
		++_direct_application_cycles;
	}

	return output;
}

L1ThrustHandoffSelfTestResult
L1ThrustHandoff::runSelfTest()
{
	L1ThrustHandoffSelfTestResult result{};

	L1ThrustHandoff disabled_monitor{};
	L1ThrustHandoffInput disabled_input = validInput();
	L1ThrustHandoffOutput output =
		disabled_monitor.update(disabled_input);

	check(disabled_monitor.parametersValid(), 0.f, result);
	check(output.request_received, 0.f, result);
	check(output.fresh, 0.f, result);
	check(output.sequence_valid, 0.f, result);
	check(output.sample_valid, 0.f, result);
	check(output.finite, 0.f, result);
	check(output.source_flags_valid, 0.f, result);
	check(output.bounds_valid, 0.f, result);
	check(output.sign_valid, 0.f, result);
	check(output.identity_valid, 0.f, result);
	check(output.base_match, 0.f, result);
	check(output.attitude_valid, 0.f, result);
	check(output.tilt_valid, 0.f, result);
	check(output.body_rate_valid, 0.f, result);
	check(output.local_eligible, 0.f, result);
	check(output.candidate_in_margin, 0.f, result);
	check(output.accepted, 0.f, result);
	check(!output.application_enabled, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(
		std::fabs(output.applied_delta_z) <= kFloatTolerance,
		output.applied_delta_z,
		result);
	check(
		std::fabs(
			output.output_thrust_z
			- disabled_input.local_thrust_z
		) <= kFloatTolerance,
		output.output_thrust_z
		- disabled_input.local_thrust_z,
		result);

	L1ThrustHandoffInput disabled_apply = validInput();
	disabled_apply.request.apply_requested = true;
	L1ThrustHandoff disabled_apply_monitor{};
	output = disabled_apply_monitor.update(disabled_apply);
	check(!output.source_flags_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1ThrustHandoff active_monitor{activeParameters()};
	L1ThrustHandoffInput active_input = validInput();
	active_input.request.apply_requested = true;
	output = active_monitor.update(active_input);

	check(active_monitor.parametersValid(), 0.f, result);
	check(output.application_enabled, 0.f, result);
	check(output.apply_requested, 0.f, result);
	check(output.accepted, 0.f, result);
	check(output.correction_applied, 0.f, result);
	check(output.application_slew_limited, 0.f, result);
	check(
		std::fabs(
			output.receiver_limited_correction_n - 0.05f
		) <= kFloatTolerance,
		output.receiver_limited_correction_n - 0.05f,
		result);
	check(
		std::fabs(
			output.receiver_target_delta_z + 0.00106f
		) <= kFloatTolerance,
		output.receiver_target_delta_z + 0.00106f,
		result);
	check(
		std::fabs(
			output.receiver_applied_correction_n - 0.0002f
		) <= kFloatTolerance,
		output.receiver_applied_correction_n - 0.0002f,
		result);
	check(output.applied_delta_z < 0.f, 0.f, result);
	check(
		output.output_thrust_z < active_input.local_thrust_z,
		0.f,
		result);

	L1ThrustHandoffInput active_cycle = active_input;

	for (std::uint32_t sequence = 2; sequence <= 260; ++sequence) {
		active_cycle = nextInput(active_cycle, sequence);
		output = active_monitor.update(active_cycle);
	}

	check(output.accepted, 0.f, result);
	check(output.correction_applied, 0.f, result);
	check(!output.application_slew_limited, 0.f, result);
	check(
		std::fabs(
			output.receiver_applied_correction_n - 0.05f
		) <= kFloatTolerance,
		output.receiver_applied_correction_n - 0.05f,
		result);
	check(
		std::fabs(
			output.applied_delta_z - output.receiver_target_delta_z
		) <= kFloatTolerance,
		output.applied_delta_z
		- output.receiver_target_delta_z,
		result);
	check(
		active_monitor.directApplicationCycles() > 0,
		0.f,
		result);

	/*
	 * A physically negligible request pair may quantize one component
	 * to zero near a sign crossing. Treat the pair as a zero target
	 * instead of dropping the application gate.
	 */
	L1ThrustHandoff near_zero_monitor{activeParameters()};
	L1ThrustHandoffInput near_zero = validInput();
	near_zero.request.apply_requested = true;
	near_zero.request.correction_n = 0.0005f;
	near_zero.request.thrust_z_delta = 0.f;
	near_zero.request.proposed_thrust_z =
		near_zero.request.source_thrust_z;
	output = near_zero_monitor.update(near_zero);
	check(output.sign_valid, 0.f, result);
	check(output.accepted, 0.f, result);
	check(!output.receiver_reset, 0.f, result);
	check(
		std::fabs(output.receiver_limited_correction_n)
		<= kFloatTolerance,
		output.receiver_limited_correction_n,
		result);
	check(
		std::fabs(output.receiver_target_delta_z)
		<= kFloatTolerance,
		output.receiver_target_delta_z,
		result);
	check(!output.correction_applied, 0.f, result);
	check(
		std::fabs(
			output.output_thrust_z - near_zero.local_thrust_z
		) <= kFloatTolerance,
		output.output_thrust_z - near_zero.local_thrust_z,
		result);

	/*
	 * Preserve the last valid N-to-normalized conversion while the
	 * requested target passes through the near-zero deadband. This
	 * keeps the already-applied correction on the receiver slew ramp.
	 */
	L1ThrustHandoff crossing_monitor{activeParameters()};
	L1ThrustHandoffInput crossing = validInput();
	crossing.request.apply_requested = true;
	output = crossing_monitor.update(crossing);

	for (std::uint32_t sequence = 2; sequence <= 51; ++sequence) {
		crossing = nextInput(crossing, sequence);
		output = crossing_monitor.update(crossing);
	}

	const float correction_before_zero =
		output.receiver_applied_correction_n;
	const float delta_before_zero = output.applied_delta_z;
	crossing = nextInput(crossing, 52);
	crossing.request.correction_n = 0.0005f;
	crossing.request.thrust_z_delta = 0.f;
	crossing.request.proposed_thrust_z =
		crossing.request.source_thrust_z;
	output = crossing_monitor.update(crossing);
	check(output.sign_valid, 0.f, result);
	check(output.accepted, 0.f, result);
	check(!output.receiver_reset, 0.f, result);
	check(output.application_slew_limited, 0.f, result);
	check(
		std::fabs(
			output.receiver_applied_correction_n
			- (correction_before_zero - 0.0002f)
		) <= kFloatTolerance,
		output.receiver_applied_correction_n
		- (correction_before_zero - 0.0002f),
		result);
	check(output.applied_delta_z < 0.f, 0.f, result);
	check(
		std::fabs(output.applied_delta_z)
		< std::fabs(delta_before_zero),
		0.f,
		result);

	crossing = nextInput(crossing, 53);
	crossing.request.correction_n = -0.5f;
	crossing.request.thrust_z_delta = 0.0106f;
	crossing.request.proposed_thrust_z = -0.7194f;
	output = crossing_monitor.update(crossing);
	check(output.sign_valid, 0.f, result);
	check(output.accepted, 0.f, result);
	check(!output.receiver_reset, 0.f, result);
	check(output.applied_delta_z < 0.f, 0.f, result);

	L1ThrustHandoffInput stale = active_cycle;
	stale.request_updated = false;
	stale.now += 25000;
	output = active_monitor.update(stale);
	check(!output.fresh, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(output.receiver_reset, 0.f, result);
	check(
		output.reset_reason
		== L1ThrustHandoffResetReason::ApplicationGateLost,
		0.f,
		result);
	check(!output.sequence_valid, 0.f, result);
	check(!output.correction_applied, 0.f, result);
	check(
		std::fabs(output.applied_delta_z) <= kFloatTolerance,
		output.applied_delta_z,
		result);
	check(
		std::fabs(
			output.output_thrust_z - stale.local_thrust_z
		) <= kFloatTolerance,
		output.output_thrust_z - stale.local_thrust_z,
		result);
	check(
		active_monitor.lastAcceptedSequence() == 0,
		static_cast<float>(
			active_monitor.lastAcceptedSequence()),
		result);

	L1ThrustHandoffInput stale_reuse = stale;
	stale_reuse.now += 4000;
	stale_reuse.local_timestamp_sample += 29000;
	stale_reuse.request.timestamp += 29000;
	stale_reuse.request.timestamp_sample += 29000;
	stale_reuse.request_updated = false;
	output = active_monitor.update(stale_reuse);
	check(!output.sequence_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1ThrustHandoffInput fresh_after_reset = stale_reuse;
	fresh_after_reset.now += 4000;
	fresh_after_reset.local_timestamp_sample += 4000;
	fresh_after_reset.request.timestamp += 4000;
	fresh_after_reset.request.timestamp_sample += 4000;
	fresh_after_reset.request.sequence = 261;
	fresh_after_reset.request_updated = true;
	output = active_monitor.update(fresh_after_reset);
	check(output.sequence_valid, 0.f, result);
	check(output.accepted, 0.f, result);
	check(output.correction_applied, 0.f, result);

	L1ThrustHandoff tilt_monitor{activeParameters()};
	L1ThrustHandoffInput tilt_input = validInput();
	tilt_input.request.apply_requested = true;
	output = tilt_monitor.update(tilt_input);
	check(output.local_gate_entered, 0.f, result);
	check(output.accepted, 0.f, result);
	tilt_input = nextInput(tilt_input, 2);
	tilt_input.tilt_rad = 0.20f;
	output = tilt_monitor.update(tilt_input);
	check(!output.tilt_valid, 0.f, result);
	check(!output.local_eligible, 0.f, result);
	check(output.local_gate_lost, 0.f, result);
	check(output.receiver_reset, 0.f, result);
	check(
		output.reset_reason
		== L1ThrustHandoffResetReason::LocalEligibilityLost,
		0.f,
		result);
	check(!output.correction_applied, 0.f, result);

	L1ThrustHandoff rate_monitor{activeParameters()};
	L1ThrustHandoffInput rate_input = validInput();
	rate_input.request.apply_requested = true;
	rate_monitor.update(rate_input);
	rate_input = nextInput(rate_input, 2);
	rate_input.body_rate_norm_rad_s = 1.2f;
	output = rate_monitor.update(rate_input);
	check(!output.body_rate_valid, 0.f, result);
	check(!output.local_eligible, 0.f, result);
	check(output.receiver_reset, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1ThrustHandoff active_intent_monitor{activeParameters()};
	L1ThrustHandoffInput missing_intent = validInput();
	output = active_intent_monitor.update(missing_intent);
	check(!output.source_flags_valid, 0.f, result);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	L1ThrustHandoff sign_monitor{activeParameters()};
	L1ThrustHandoffInput sign_bad = validInput();
	sign_bad.request.apply_requested = true;
	sign_bad.request.thrust_z_delta = 0.0106f;
	sign_bad.request.proposed_thrust_z = -0.7194f;
	output = sign_monitor.update(sign_bad);
	check(!output.sign_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff zero_mismatch_monitor{activeParameters()};
	L1ThrustHandoffInput zero_mismatch = validInput();
	zero_mismatch.request.apply_requested = true;
	zero_mismatch.request.correction_n = 0.f;
	output = zero_mismatch_monitor.update(zero_mismatch);
	check(!output.sign_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff identity_monitor{activeParameters()};
	L1ThrustHandoffInput identity_bad = validInput();
	identity_bad.request.apply_requested = true;
	identity_bad.request.proposed_thrust_z = -0.75f;
	output = identity_monitor.update(identity_bad);
	check(!output.identity_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff bounds_monitor{activeParameters()};
	L1ThrustHandoffInput bounds_bad = validInput();
	bounds_bad.request.apply_requested = true;
	bounds_bad.request.correction_n = 0.6f;
	output = bounds_monitor.update(bounds_bad);
	check(!output.bounds_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff base_monitor{activeParameters()};
	L1ThrustHandoffInput base_bad = validInput();
	base_bad.request.apply_requested = true;
	base_bad.local_thrust_z = -0.68f;
	output = base_monitor.update(base_bad);
	check(!output.base_match, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff sample_monitor{activeParameters()};
	L1ThrustHandoffInput sample_bad = validInput();
	sample_bad.request.apply_requested = true;
	sample_bad.local_timestamp_sample += 20000;
	output = sample_monitor.update(sample_bad);
	check(!output.sample_valid, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff finite_monitor{activeParameters()};
	L1ThrustHandoffInput finite_bad = validInput();
	finite_bad.request.apply_requested = true;
	finite_bad.request.correction_n =
		std::numeric_limits<float>::quiet_NaN();
	output = finite_monitor.update(finite_bad);
	check(!output.finite, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoff margin_monitor{activeParameters()};
	L1ThrustHandoffInput margin_bad = validInput();
	margin_bad.request.apply_requested = true;
	margin_bad.local_thrust_z = -0.975f;
	margin_bad.request.source_thrust_z = -0.975f;
	margin_bad.request.proposed_thrust_z = -0.9856f;
	output = margin_monitor.update(margin_bad);
	check(!output.candidate_in_margin, 0.f, result);
	check(!output.accepted, 0.f, result);

	L1ThrustHandoffParameters invalid_parameters =
		activeParameters();
	invalid_parameters.maximum_applied_correction_n = 0.6f;
	L1ThrustHandoff invalid_monitor{invalid_parameters};
	L1ThrustHandoffInput invalid_input = validInput();
	invalid_input.request.apply_requested = true;
	output = invalid_monitor.update(invalid_input);
	check(!output.accepted, 0.f, result);
	check(!output.correction_applied, 0.f, result);

	check(
		active_monitor.receiverResetEvents() >= 1,
		0.f,
		result);
	check(
		tilt_monitor.localGateResetEvents() == 1,
		static_cast<float>(
			tilt_monitor.localGateResetEvents()) - 1.f,
		result);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
