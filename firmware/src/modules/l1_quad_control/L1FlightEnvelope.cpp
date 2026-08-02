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

#include "L1FlightEnvelope.hpp"

#include <algorithm>
#include <cmath>

namespace l1_quad
{

namespace
{

void recordCheck(
	FlightEnvelopeSelfTestResult &result,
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

bool close(float first, float second, float tolerance = 1.e-6f)
{
	return std::fabs(first - second) <= tolerance;
}

} // namespace

FlightEnvelope::FlightEnvelope(
	const FlightEnvelopeParameters &parameters) :
	_parameters(parameters)
{
	_parameters.enter_height_m =
		std::max(_parameters.enter_height_m, 0.f);
	_parameters.exit_height_m =
		std::clamp(
			_parameters.exit_height_m,
			0.f,
			_parameters.enter_height_m);
}

void FlightEnvelope::reset()
{
	_ground_reference_valid = false;
	_inside = false;
	_ground_z_ned = 0.f;
}

FlightEnvelopeOutput FlightEnvelope::update(
	const FlightEnvelopeInput &input)
{
	const bool was_inside = _inside;
	const bool position_valid =
		input.local_position_valid
		&& std::isfinite(input.position_z_ned);

	if (!position_valid) {
		_inside = false;
		return output(
			false,
			was_inside,
			false,
			0.f);
	}

	if (!input.armed || input.ground_contact) {
		_ground_z_ned = input.position_z_ned;
		_ground_reference_valid = true;
		_inside = false;
		return output(
			false,
			was_inside,
			true,
			0.f);
	}

	const bool takeoff_reference_valid =
		input.takeoff_reference_valid
		&& std::isfinite(input.takeoff_z_ned);

	if (!_ground_reference_valid
	    && takeoff_reference_valid) {
		_ground_z_ned = input.takeoff_z_ned;
		_ground_reference_valid = true;
	}

	if (!_ground_reference_valid || !input.basic_airborne) {
		_inside = false;
		return output(
			false,
			was_inside,
			_ground_reference_valid,
			_ground_reference_valid
			? _ground_z_ned - input.position_z_ned
			: 0.f);
	}

	const float height_above_takeoff_m =
		_ground_z_ned - input.position_z_ned;

	if (!std::isfinite(height_above_takeoff_m)) {
		_inside = false;
		return output(
			false,
			was_inside,
			false,
			0.f);
	}

	if (_inside) {
		if (height_above_takeoff_m
		    <= _parameters.exit_height_m) {
			_inside = false;
		}

	} else if (height_above_takeoff_m
		   >= _parameters.enter_height_m) {
		_inside = true;
	}

	return output(
		!was_inside && _inside,
		was_inside && !_inside,
		true,
		height_above_takeoff_m);
}

FlightEnvelopeOutput FlightEnvelope::output(
	bool entered,
	bool exited,
	bool height_valid,
	float height_above_takeoff_m) const
{
	FlightEnvelopeOutput result{};
	result.ground_reference_valid =
		_ground_reference_valid;
	result.height_valid = height_valid;
	result.inside = _inside;
	result.entered = entered;
	result.exited = exited;
	result.ground_z_ned = _ground_z_ned;
	result.height_above_takeoff_m =
		height_above_takeoff_m;
	return result;
}

FlightEnvelopeSelfTestResult FlightEnvelope::runSelfTest()
{
	FlightEnvelopeSelfTestResult result{};
	FlightEnvelope envelope{};

	FlightEnvelopeInput input{};
	FlightEnvelopeOutput output = envelope.update(input);
	recordCheck(result, !output.ground_reference_valid);
	recordCheck(result, !output.inside);

	input.local_position_valid = true;
	input.position_z_ned = 0.10f;
	output = envelope.update(input);
	recordCheck(result, output.ground_reference_valid);
	recordCheck(
		result,
		close(output.ground_z_ned, 0.10f),
		output.ground_z_ned - 0.10f);
	recordCheck(result, !output.inside);

	input.armed = true;
	input.ground_contact = true;
	input.position_z_ned = 0.11f;
	output = envelope.update(input);
	recordCheck(
		result,
		close(output.ground_z_ned, 0.11f),
		output.ground_z_ned - 0.11f);
	recordCheck(result, !output.inside);

	input.ground_contact = false;
	input.basic_airborne = true;
	input.position_z_ned = -0.50f;
	output = envelope.update(input);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 0.61f),
		output.height_above_takeoff_m - 0.61f);
	recordCheck(result, !output.inside);

	input.position_z_ned = -0.65f;
	output = envelope.update(input);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 0.76f),
		output.height_above_takeoff_m - 0.76f);
	recordCheck(result, output.inside);
	recordCheck(result, output.entered);

	input.position_z_ned = -0.40f;
	output = envelope.update(input);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 0.51f),
		output.height_above_takeoff_m - 0.51f);
	recordCheck(result, output.inside);

	input.position_z_ned = -0.39f;
	output = envelope.update(input);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 0.50f),
		output.height_above_takeoff_m - 0.50f);
	recordCheck(result, !output.inside);
	recordCheck(result, output.exited);

	input.position_z_ned = -0.70f;
	output = envelope.update(input);
	recordCheck(result, output.inside);
	recordCheck(result, output.entered);

	input.local_position_valid = false;
	output = envelope.update(input);
	recordCheck(result, !output.inside);
	recordCheck(result, output.exited);

	FlightEnvelope missing_reference{};
	input = {};
	input.armed = true;
	input.basic_airborne = true;
	input.local_position_valid = true;
	input.position_z_ned = -2.f;
	output = missing_reference.update(input);
	recordCheck(result, !output.ground_reference_valid);
	recordCheck(result, !output.inside);

	input.armed = false;
	input.position_z_ned = 0.25f;
	output = missing_reference.update(input);
	recordCheck(result, output.ground_reference_valid);
	recordCheck(
		result,
		close(output.ground_z_ned, 0.25f),
		output.ground_z_ned - 0.25f);

	FlightEnvelope airborne_restart{};
	input = {};
	input.armed = true;
	input.basic_airborne = true;
	input.local_position_valid = true;
	input.takeoff_reference_valid = true;
	input.position_z_ned = -2.f;
	input.takeoff_z_ned = 0.12f;
	output = airborne_restart.update(input);
	recordCheck(result, output.ground_reference_valid);
	recordCheck(
		result,
		close(output.ground_z_ned, 0.12f),
		output.ground_z_ned - 0.12f);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 2.12f),
		output.height_above_takeoff_m - 2.12f);
	recordCheck(result, output.inside);
	recordCheck(result, output.entered);

	input.takeoff_z_ned = 10.f;
	input.position_z_ned = -2.10f;
	output = airborne_restart.update(input);
	recordCheck(
		result,
		close(output.ground_z_ned, 0.12f),
		output.ground_z_ned - 0.12f);
	recordCheck(
		result,
		close(output.height_above_takeoff_m, 2.22f),
		output.height_above_takeoff_m - 2.22f);
	recordCheck(result, output.inside);

	airborne_restart.reset();
	input.takeoff_reference_valid = false;
	output = airborne_restart.update(input);
	recordCheck(result, !output.ground_reference_valid);
	recordCheck(result, !output.inside);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
