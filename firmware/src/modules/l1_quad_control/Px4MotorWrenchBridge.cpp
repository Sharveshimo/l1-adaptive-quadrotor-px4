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

#include "Px4MotorWrenchBridge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace l1_quad
{
namespace
{

bool finiteParameters(const Px4MotorWrenchParameters &parameters)
{
	if (!std::isfinite(parameters.minimum_motor_speed_rad_s)
	    || !std::isfinite(parameters.maximum_motor_speed_rad_s)
	    || !std::isfinite(parameters.motor_constant_n_per_rad_s_squared)
	    || !std::isfinite(parameters.moment_constant_m)
	    || !std::isfinite(parameters.minimum_control)
	    || !std::isfinite(parameters.maximum_control)
	    || parameters.minimum_motor_speed_rad_s < 0.f
	    || parameters.maximum_motor_speed_rad_s
	    <= parameters.minimum_motor_speed_rad_s
	    || parameters.motor_constant_n_per_rad_s_squared <= 0.f
	    || parameters.moment_constant_m < 0.f
	    || parameters.minimum_control > 0.f
	    || parameters.maximum_control < 1.f) {
		return false;
	}

	for (std::size_t index = 0; index < kX500MotorCount; ++index) {
		if (!std::isfinite(parameters.arm_x_m[index])
		    || !std::isfinite(parameters.arm_y_m[index])
		    || !std::isfinite(parameters.yaw_direction[index])
		    || std::fabs(parameters.yaw_direction[index]) < 0.5f) {
			return false;
		}
	}

	return true;
}

float maximumAbsoluteDifference(float first, float second)
{
	return std::fabs(first - second);
}

void recordCheck(
	Px4MotorWrenchSelfTestResult &result,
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

} // namespace

Px4MotorWrenchBridge::Px4MotorWrenchBridge(
	const Px4MotorWrenchParameters &parameters) :
	_parameters(parameters)
{
}

NativeThrustMomentCommand Px4MotorWrenchBridge::convert(
	const Px4MotorWrenchInput &input,
	Px4MotorWrenchDebug *debug_pointer) const
{
	Px4MotorWrenchDebug local_debug{};
	Px4MotorWrenchDebug &debug = debug_pointer ? *debug_pointer : local_debug;
	debug = {};
	debug.armed = input.armed;
	debug.parameters_valid = finiteParameters(_parameters);

	NativeThrustMomentCommand command{};

	if (!input.valid || !input.armed || !debug.parameters_valid) {
		return command;
	}

	debug.controls_valid = true;

	for (std::size_t index = 0; index < kX500MotorCount; ++index) {
		const float control = input.control[index];
		debug.control[index] = control;

		if (!std::isfinite(control)
		    || control < _parameters.minimum_control
		    || control > _parameters.maximum_control) {
			debug.controls_valid = false;
			return command;
		}
	}

	const float speed_range =
		_parameters.maximum_motor_speed_rad_s
		- _parameters.minimum_motor_speed_rad_s;

	for (std::size_t index = 0; index < kX500MotorCount; ++index) {
		const float control = std::clamp(input.control[index], 0.f, 1.f);
		const float motor_speed =
			_parameters.minimum_motor_speed_rad_s
			+ speed_range * control;
		const float motor_thrust =
			_parameters.motor_constant_n_per_rad_s_squared
			* motor_speed * motor_speed;

		debug.motor_speed_rad_s[index] = motor_speed;
		debug.motor_thrust_n[index] = motor_thrust;

		command.thrust_n += motor_thrust;
		command.moment_n_m.x +=
			-_parameters.arm_y_m[index] * motor_thrust;
		command.moment_n_m.y +=
			_parameters.arm_x_m[index] * motor_thrust;
		command.moment_n_m.z +=
			_parameters.yaw_direction[index]
			* _parameters.moment_constant_m
			* motor_thrust;
	}

	command.valid = std::isfinite(command.thrust_n)
			&& command.thrust_n >= 0.f
			&& std::isfinite(command.moment_n_m.x)
			&& std::isfinite(command.moment_n_m.y)
			&& std::isfinite(command.moment_n_m.z);
	debug.command = command;
	debug.valid = command.valid;
	return command;
}

Px4MotorWrenchSelfTestResult Px4MotorWrenchBridge::runSelfTest()
{
	Px4MotorWrenchSelfTestResult result{};
	Px4MotorWrenchBridge bridge{};
	const Px4MotorWrenchParameters parameters = bridge.parameters();

	recordCheck(result, finiteParameters(parameters));
	recordCheck(
		result,
		maximumAbsoluteDifference(
			parameters.minimum_motor_speed_rad_s,
			150.f) <= 1.e-6f,
		parameters.minimum_motor_speed_rad_s - 150.f);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			parameters.maximum_motor_speed_rad_s,
			1000.f) <= 1.e-6f,
		parameters.maximum_motor_speed_rad_s - 1000.f);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			parameters.motor_constant_n_per_rad_s_squared,
			8.54858e-6f) <= 1.e-11f,
		parameters.motor_constant_n_per_rad_s_squared - 8.54858e-6f);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			parameters.moment_constant_m,
			0.016f) <= 1.e-7f,
		parameters.moment_constant_m - 0.016f);

	Px4MotorWrenchInput idle_input{};
	idle_input.armed = true;
	idle_input.valid = true;
	Px4MotorWrenchDebug idle_debug{};
	const NativeThrustMomentCommand idle_command =
		bridge.convert(idle_input, &idle_debug);
	const float expected_idle_motor_thrust =
		parameters.motor_constant_n_per_rad_s_squared
		* parameters.minimum_motor_speed_rad_s
		* parameters.minimum_motor_speed_rad_s;
	const float expected_idle_thrust =
		static_cast<float>(kX500MotorCount)
		* expected_idle_motor_thrust;
	result.idle_thrust_n = idle_command.thrust_n;
	recordCheck(result, idle_command.valid);
	recordCheck(result, idle_debug.valid);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			idle_command.thrust_n,
			expected_idle_thrust) <= 1.e-5f,
		idle_command.thrust_n - expected_idle_thrust);
	recordCheck(
		result,
		std::fabs(idle_command.moment_n_m.x) <= 1.e-6f,
		idle_command.moment_n_m.x);
	recordCheck(
		result,
		std::fabs(idle_command.moment_n_m.y) <= 1.e-6f,
		idle_command.moment_n_m.y);
	recordCheck(
		result,
		std::fabs(idle_command.moment_n_m.z) <= 1.e-6f,
		idle_command.moment_n_m.z);

	const NativeVehicleParameters vehicle{};
	const float hover_motor_speed = std::sqrt(
		vehicle.mass_kg * vehicle.gravity_m_s2
		/ (static_cast<float>(kX500MotorCount)
		   * parameters.motor_constant_n_per_rad_s_squared));
	const float hover_control =
		(hover_motor_speed - parameters.minimum_motor_speed_rad_s)
		/ (parameters.maximum_motor_speed_rad_s
		   - parameters.minimum_motor_speed_rad_s);
	result.hover_control = hover_control;

	Px4MotorWrenchInput hover_input{};
	hover_input.armed = true;
	hover_input.valid = true;

	for (float &control : hover_input.control) {
		control = hover_control;
	}

	const NativeThrustMomentCommand hover_command = bridge.convert(hover_input);
	const float vehicle_weight = vehicle.mass_kg * vehicle.gravity_m_s2;
	result.hover_thrust_n = hover_command.thrust_n;
	recordCheck(result, hover_control > 0.f && hover_control < 1.f);
	recordCheck(result, hover_command.valid);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			hover_command.thrust_n,
			vehicle_weight) <= 2.e-5f,
		hover_command.thrust_n - vehicle_weight);
	recordCheck(
		result,
		std::fabs(hover_command.moment_n_m.x) <= 1.e-6f,
		hover_command.moment_n_m.x);
	recordCheck(
		result,
		std::fabs(hover_command.moment_n_m.y) <= 1.e-6f,
		hover_command.moment_n_m.y);
	recordCheck(
		result,
		std::fabs(hover_command.moment_n_m.z) <= 1.e-6f,
		hover_command.moment_n_m.z);

	Px4MotorWrenchInput rotor_zero_input{};
	rotor_zero_input.armed = true;
	rotor_zero_input.valid = true;
	rotor_zero_input.control[0] = 1.f;
	const NativeThrustMomentCommand rotor_zero_command =
		bridge.convert(rotor_zero_input);
	const float maximum_motor_thrust =
		parameters.motor_constant_n_per_rad_s_squared
		* parameters.maximum_motor_speed_rad_s
		* parameters.maximum_motor_speed_rad_s;
	const float thrust_increment =
		maximum_motor_thrust - expected_idle_motor_thrust;
	const float expected_rotor_zero_roll =
		-parameters.arm_y_m[0] * thrust_increment;
	const float expected_rotor_zero_pitch =
		parameters.arm_x_m[0] * thrust_increment;
	const float expected_rotor_zero_yaw =
		parameters.yaw_direction[0]
		* parameters.moment_constant_m
		* thrust_increment;
	result.rotor_zero_roll_moment_n_m = rotor_zero_command.moment_n_m.x;
	result.rotor_zero_pitch_moment_n_m = rotor_zero_command.moment_n_m.y;
	result.rotor_zero_yaw_moment_n_m = rotor_zero_command.moment_n_m.z;
	recordCheck(result, rotor_zero_command.valid);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			rotor_zero_command.thrust_n,
			expected_idle_thrust + thrust_increment) <= 2.e-5f,
		rotor_zero_command.thrust_n
		- (expected_idle_thrust + thrust_increment));
	recordCheck(
		result,
		maximumAbsoluteDifference(
			rotor_zero_command.moment_n_m.x,
			expected_rotor_zero_roll) <= 2.e-6f,
		rotor_zero_command.moment_n_m.x
		- expected_rotor_zero_roll);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			rotor_zero_command.moment_n_m.y,
			expected_rotor_zero_pitch) <= 2.e-6f,
		rotor_zero_command.moment_n_m.y
		- expected_rotor_zero_pitch);
	recordCheck(
		result,
		maximumAbsoluteDifference(
			rotor_zero_command.moment_n_m.z,
			expected_rotor_zero_yaw) <= 2.e-6f,
		rotor_zero_command.moment_n_m.z
		- expected_rotor_zero_yaw);

	Px4MotorWrenchInput disarmed_input = hover_input;
	disarmed_input.armed = false;
	recordCheck(result, !bridge.convert(disarmed_input).valid);

	Px4MotorWrenchInput invalid_input = hover_input;
	invalid_input.valid = false;
	recordCheck(result, !bridge.convert(invalid_input).valid);

	Px4MotorWrenchInput nan_input = hover_input;
	nan_input.control[2] = std::numeric_limits<float>::quiet_NaN();
	recordCheck(result, !bridge.convert(nan_input).valid);

	Px4MotorWrenchInput high_input = hover_input;
	high_input.control[1] = 1.1f;
	recordCheck(result, !bridge.convert(high_input).valid);

	Px4MotorWrenchInput low_input = hover_input;
	low_input.control[3] = -0.1f;
	recordCheck(result, !bridge.convert(low_input).valid);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
