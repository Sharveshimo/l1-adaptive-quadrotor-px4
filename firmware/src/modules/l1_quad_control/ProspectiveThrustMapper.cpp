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

#include "ProspectiveThrustMapper.hpp"

#include <algorithm>
#include <cmath>

namespace l1_quad
{
namespace
{

void recordCheck(
	ProspectiveThrustSelfTestResult &result,
	bool passed,
	float error = 0.f)
{
	++result.checks;
	result.maximum_error = std::max(
		result.maximum_error,
		std::fabs(error));

	if (!passed) {
		++result.failures;
	}
}

bool nearlyEqual(
	float first,
	float second,
	float tolerance)
{
	return std::fabs(first - second) <= tolerance;
}

ProspectiveThrustInput validHoverInput(
	float raw_correction_n)
{
	ProspectiveThrustInput input{};
	input.raw_correction_n = raw_correction_n;
	input.baseline_thrust_n = 20.230213f;
	input.requested_thrust_z = -0.728437f;
	input.observer_valid = true;
	input.flight_envelope_enabled = true;
	input.state_valid = true;
	input.timing_valid = true;
	input.motor_timing_valid = true;
	input.setpoint_pair_valid = true;
	input.actuator_authority_ok = true;
	return input;
}

} // namespace

ProspectiveThrustMapper::ProspectiveThrustMapper(
	const Px4MotorWrenchParameters &motor_parameters,
	const ProspectiveThrustParameters &parameters) :
	_motor_parameters(motor_parameters),
	_parameters(parameters)
{
	reset();
}

void ProspectiveThrustMapper::reset()
{
	_filter_initialized = false;
	_filtered_correction_n = 0.f;
	_slew_limited_correction_n = 0.f;
}

bool ProspectiveThrustMapper::parametersValid() const
{
	const float speed_range =
		_motor_parameters.maximum_motor_speed_rad_s
		- _motor_parameters.minimum_motor_speed_rad_s;

	return std::isfinite(_parameters.dt_s)
	       && _parameters.dt_s > 0.f
	       && std::isfinite(_parameters.filter_cutoff_rad_s)
	       && _parameters.filter_cutoff_rad_s >= 0.f
	       && std::isfinite(_parameters.maximum_correction_n)
	       && _parameters.maximum_correction_n > 0.f
	       && std::isfinite(_parameters.maximum_slew_rate_n_per_s)
	       && _parameters.maximum_slew_rate_n_per_s > 0.f
	       && std::isfinite(_parameters.minimum_requested_thrust_z)
	       && std::isfinite(_parameters.maximum_requested_thrust_z)
	       && _parameters.minimum_requested_thrust_z < 0.f
	       && _parameters.maximum_requested_thrust_z >= 0.f
	       && _parameters.minimum_requested_thrust_z
	       < _parameters.maximum_requested_thrust_z
	       && std::isfinite(_parameters.normalized_thrust_margin)
	       && _parameters.normalized_thrust_margin >= 0.f
	       && 2.f * _parameters.normalized_thrust_margin
	       < (_parameters.maximum_requested_thrust_z
		  - _parameters.minimum_requested_thrust_z)
	       && std::isfinite(
		       _motor_parameters.minimum_motor_speed_rad_s)
	       && std::isfinite(
		       _motor_parameters.maximum_motor_speed_rad_s)
	       && _motor_parameters.minimum_motor_speed_rad_s >= 0.f
	       && speed_range > 0.f
	       && std::isfinite(
		       _motor_parameters.motor_constant_n_per_rad_s_squared)
	       && _motor_parameters
		       .motor_constant_n_per_rad_s_squared > 0.f;
}

float ProspectiveThrustMapper::totalThrustFromControl(
	float control) const
{
	const float bounded_control = std::clamp(control, 0.f, 1.f);
	const float speed_range =
		_motor_parameters.maximum_motor_speed_rad_s
		- _motor_parameters.minimum_motor_speed_rad_s;
	const float motor_speed =
		_motor_parameters.minimum_motor_speed_rad_s
		+ speed_range * bounded_control;

	return static_cast<float>(kX500MotorCount)
	       * _motor_parameters.motor_constant_n_per_rad_s_squared
	       * motor_speed * motor_speed;
}

float ProspectiveThrustMapper::controlFromTotalThrust(
	float total_thrust_n) const
{
	const float speed_range =
		_motor_parameters.maximum_motor_speed_rad_s
		- _motor_parameters.minimum_motor_speed_rad_s;
	const float denominator =
		static_cast<float>(kX500MotorCount)
		* _motor_parameters.motor_constant_n_per_rad_s_squared;
	const float motor_speed = std::sqrt(
		std::max(total_thrust_n, 0.f) / denominator);

	return (
		motor_speed
		- _motor_parameters.minimum_motor_speed_rad_s)
	       / speed_range;
}

ProspectiveThrustOutput ProspectiveThrustMapper::update(
	const ProspectiveThrustInput &input)
{
	ProspectiveThrustOutput output{};
	output.raw_correction_n = input.raw_correction_n;
	output.proposed_thrust_z = input.requested_thrust_z;
	output.parameters_valid = parametersValid();

	const bool finite_input =
		std::isfinite(input.raw_correction_n)
		&& std::isfinite(input.baseline_thrust_n)
		&& std::isfinite(input.requested_thrust_z);

	output.gates_valid =
		output.parameters_valid
		&& finite_input
		&& input.observer_valid
		&& input.flight_envelope_enabled
		&& input.state_valid
		&& input.timing_valid
		&& input.motor_timing_valid
		&& input.setpoint_pair_valid
		&& input.actuator_authority_ok;

	const float minimum_total_thrust_n =
		totalThrustFromControl(0.f);
	const float maximum_total_thrust_n =
		totalThrustFromControl(1.f);

	if (!output.gates_valid
	    || input.baseline_thrust_n < minimum_total_thrust_n
	    || input.baseline_thrust_n > maximum_total_thrust_n
	    || input.requested_thrust_z
	    < _parameters.minimum_requested_thrust_z
	    || input.requested_thrust_z
	    > _parameters.maximum_requested_thrust_z) {
		output.reset =
			_filter_initialized
			|| std::fabs(_slew_limited_correction_n) > 0.f;
		reset();
		return output;
	}

	if (!_filter_initialized) {
		_filtered_correction_n = input.raw_correction_n;
		_filter_initialized = true;

	} else {
		const float filter_alpha = std::exp(
			-_parameters.filter_cutoff_rad_s
			* _parameters.dt_s);
		_filtered_correction_n =
			filter_alpha * _filtered_correction_n
			+ (1.f - filter_alpha)
			* input.raw_correction_n;
	}

	output.filter_initialized = _filter_initialized;
	output.filtered_correction_n = _filtered_correction_n;
	output.magnitude_limited_correction_n = std::clamp(
		_filtered_correction_n,
		-_parameters.maximum_correction_n,
		_parameters.maximum_correction_n);
	output.magnitude_limited =
		std::fabs(
			output.magnitude_limited_correction_n
			- output.filtered_correction_n) > 1.e-6f;

	const float maximum_step_n =
		_parameters.maximum_slew_rate_n_per_s
		* _parameters.dt_s;
	const float requested_step_n =
		output.magnitude_limited_correction_n
		- _slew_limited_correction_n;
	const float bounded_step_n = std::clamp(
		requested_step_n,
		-maximum_step_n,
		maximum_step_n);
	_slew_limited_correction_n += bounded_step_n;
	output.slew_limited_correction_n =
		_slew_limited_correction_n;
	output.slew_limited =
		std::fabs(
			requested_step_n
			- bounded_step_n) > 1.e-6f;

	output.upward_headroom_n =
		maximum_total_thrust_n
		- input.baseline_thrust_n;
	output.downward_headroom_n =
		input.baseline_thrust_n
		- minimum_total_thrust_n;
	output.headroom_limited_correction_n = std::clamp(
		output.slew_limited_correction_n,
		-output.downward_headroom_n,
		output.upward_headroom_n);
	output.headroom_limited =
		std::fabs(
			output.headroom_limited_correction_n
			- output.slew_limited_correction_n) > 1.e-6f;

	output.current_equivalent_control =
		controlFromTotalThrust(
			input.baseline_thrust_n);
	output.target_equivalent_control =
		controlFromTotalThrust(
			input.baseline_thrust_n
			+ output.headroom_limited_correction_n);
	const float proposed_delta_unbounded =
		-(output.target_equivalent_control
		  - output.current_equivalent_control);
	const float proposed_thrust_z_unbounded =
		input.requested_thrust_z
		+ proposed_delta_unbounded;
	const float minimum_bounded_thrust_z =
		_parameters.minimum_requested_thrust_z
		+ _parameters.normalized_thrust_margin;
	const float maximum_bounded_thrust_z =
		_parameters.maximum_requested_thrust_z
		- _parameters.normalized_thrust_margin;

	output.proposed_thrust_z = std::clamp(
		proposed_thrust_z_unbounded,
		minimum_bounded_thrust_z,
		maximum_bounded_thrust_z);
	output.proposed_thrust_z_delta =
		output.proposed_thrust_z
		- input.requested_thrust_z;
	output.normalized_limited =
		std::fabs(
			output.proposed_thrust_z
			- proposed_thrust_z_unbounded) > 1.e-6f;
	output.ready = true;

	// Milestone 9 is prospective only. The mapped correction is never
	// applied internally and no control topic is published.
	output.applied_correction_n = 0.f;
	output.applied_thrust_z_delta = 0.f;
	return output;
}

ProspectiveThrustSelfTestResult
ProspectiveThrustMapper::runSelfTest()
{
	ProspectiveThrustSelfTestResult result{};
	ProspectiveThrustMapper mapper{};

	ProspectiveThrustInput invalid{};
	const ProspectiveThrustOutput invalid_output =
		mapper.update(invalid);
	recordCheck(result, !invalid_output.ready);
	recordCheck(result, !invalid_output.gates_valid);
	recordCheck(
		result,
		nearlyEqual(
			invalid_output.applied_correction_n,
			0.f,
			1.e-7f),
		invalid_output.applied_correction_n);

	ProspectiveThrustOutput positive{};
	const ProspectiveThrustInput positive_input =
		validHoverInput(2.f);

	for (int cycle = 0; cycle < 400; ++cycle) {
		positive = mapper.update(positive_input);
	}

	recordCheck(result, positive.parameters_valid);
	recordCheck(result, positive.gates_valid);
	recordCheck(result, positive.ready);
	recordCheck(result, positive.filter_initialized);
	recordCheck(result, positive.magnitude_limited);
	recordCheck(
		result,
		nearlyEqual(
			positive.magnitude_limited_correction_n,
			0.5f,
			1.e-4f),
		positive.magnitude_limited_correction_n - 0.5f);
	recordCheck(
		result,
		nearlyEqual(
			positive.slew_limited_correction_n,
			0.5f,
			1.e-4f),
		positive.slew_limited_correction_n - 0.5f);
	recordCheck(
		result,
		positive.proposed_thrust_z_delta < 0.f);
	recordCheck(
		result,
		positive.proposed_thrust_z
		< positive_input.requested_thrust_z);
	recordCheck(
		result,
		positive.upward_headroom_n > 1.f);
	recordCheck(
		result,
		positive.downward_headroom_n > 1.f);
	recordCheck(
		result,
		nearlyEqual(
			positive.applied_correction_n,
			0.f,
			1.e-7f),
		positive.applied_correction_n);
	recordCheck(
		result,
		nearlyEqual(
			positive.applied_thrust_z_delta,
			0.f,
			1.e-7f),
		positive.applied_thrust_z_delta);

	result.positive_payload_delta_z =
		positive.proposed_thrust_z_delta;
	result.final_positive_correction_n =
		positive.headroom_limited_correction_n;

	mapper.reset();
	ProspectiveThrustOutput negative{};
	const ProspectiveThrustInput negative_input =
		validHoverInput(-2.f);

	for (int cycle = 0; cycle < 400; ++cycle) {
		negative = mapper.update(negative_input);
	}

	recordCheck(result, negative.ready);
	recordCheck(
		result,
		nearlyEqual(
			negative.slew_limited_correction_n,
			-0.5f,
			1.e-4f),
		negative.slew_limited_correction_n + 0.5f);
	recordCheck(
		result,
		negative.proposed_thrust_z_delta > 0.f);
	recordCheck(
		result,
		negative.proposed_thrust_z
		> negative_input.requested_thrust_z);
	result.negative_payload_delta_z =
		negative.proposed_thrust_z_delta;

	ProspectiveThrustInput gate_loss = negative_input;
	gate_loss.timing_valid = false;
	const ProspectiveThrustOutput reset_output =
		mapper.update(gate_loss);
	recordCheck(result, !reset_output.ready);
	recordCheck(result, reset_output.reset);
	recordCheck(
		result,
		nearlyEqual(
			reset_output.applied_correction_n,
			0.f,
			1.e-7f),
		reset_output.applied_correction_n);

	ProspectiveThrustMapper near_limit_mapper{};
	ProspectiveThrustInput near_limit =
		validHoverInput(2.f);
	near_limit.baseline_thrust_n =
		near_limit_mapper.totalThrustFromControl(0.999f);
	near_limit.requested_thrust_z = -0.999f;
	ProspectiveThrustOutput near_limit_output{};

	for (int cycle = 0; cycle < 400; ++cycle) {
		near_limit_output =
			near_limit_mapper.update(near_limit);
	}

	recordCheck(result, near_limit_output.ready);
	recordCheck(
		result,
		near_limit_output.headroom_limited
		|| near_limit_output.normalized_limited);
	recordCheck(
		result,
		near_limit_output.proposed_thrust_z
		>= -0.980001f);
	recordCheck(
		result,
		nearlyEqual(
			near_limit_output.applied_correction_n,
			0.f,
			1.e-7f),
		near_limit_output.applied_correction_n);

	ProspectiveThrustParameters bad_parameters{};
	bad_parameters.dt_s = 0.f;
	ProspectiveThrustMapper bad_mapper(
		Px4MotorWrenchParameters{},
		bad_parameters);
	const ProspectiveThrustOutput bad_output =
		bad_mapper.update(positive_input);
	recordCheck(result, !bad_output.parameters_valid);
	recordCheck(result, !bad_output.ready);

	recordCheck(
		result,
		positive.proposed_thrust_z_delta
		< -0.005f
		&& positive.proposed_thrust_z_delta
		> -0.020f);
	recordCheck(
		result,
		negative.proposed_thrust_z_delta
		> 0.005f
		&& negative.proposed_thrust_z_delta
		< 0.020f);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
