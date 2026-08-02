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

#include "L1Adaptive.hpp"

#include <algorithm>
#include <cmath>

namespace l1_quad
{
namespace
{

Vector3f add(const Vector3f &a, const Vector3f &b)
{
	return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vector3f subtract(const Vector3f &a, const Vector3f &b)
{
	return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vector3f multiply(const Vector3f &value, float scalar)
{
	return {value.x * scalar, value.y * scalar, value.z * scalar};
}

Vector3f elementMultiply(const Vector3f &a, const Vector3f &b)
{
	return {a.x * b.x, a.y * b.y, a.z * b.z};
}

Vector3f cross(const Vector3f &a, const Vector3f &b)
{
	return {
		a.y * b.z - a.z * b.y,
		a.z * b.x - a.x * b.z,
		a.x * b.y - a.y * b.x
	};
}

float dot(const Vector3f &a, const Vector3f &b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vector3f column(const Matrix3f &matrix, int index)
{
	return {
		matrix.data[0][index],
		matrix.data[1][index],
		matrix.data[2][index]
	};
}

bool finite(const Vector2f &value)
{
	return std::isfinite(value.x) && std::isfinite(value.y);
}

bool finite(const Vector3f &value)
{
	return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const Vector4f &value)
{
	return std::isfinite(value.x) && std::isfinite(value.y)
	       && std::isfinite(value.z) && std::isfinite(value.w);
}

float maximumAbsolute(const Vector4f &value)
{
	return std::max({std::fabs(value.x), std::fabs(value.y), std::fabs(value.z), std::fabs(value.w)});
}

float maximumAbsoluteDifference(const Vector4f &a, const Vector4f &b)
{
	return maximumAbsolute({a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w});
}

Matrix3f rotationFromYawPitchRoll(float yaw, float pitch, float roll)
{
	const float cy = std::cos(yaw);
	const float sy = std::sin(yaw);
	const float cp = std::cos(pitch);
	const float sp = std::sin(pitch);
	const float cr = std::cos(roll);
	const float sr = std::sin(roll);

	Matrix3f rotation{};
	rotation.data[0][0] = cy * cp;
	rotation.data[0][1] = cy * sp * sr - sy * cr;
	rotation.data[0][2] = cy * sp * cr + sy * sr;
	rotation.data[1][0] = sy * cp;
	rotation.data[1][1] = sy * sp * sr + cy * cr;
	rotation.data[1][2] = sy * sp * cr - cy * sr;
	rotation.data[2][0] = -sp;
	rotation.data[2][1] = cp * sr;
	rotation.data[2][2] = cp * cr;
	return rotation;
}

NativeVehicleState syntheticState(float time_s)
{
	NativeVehicleState state{};
	state.velocity_ned = {
		0.111f * std::cos(0.37f * time_s),
		-0.058f * std::sin(0.29f * time_s),
		0.0115f * std::cos(0.23f * time_s)
	};
	state.angular_velocity_body_frd = {
		0.0426f * std::cos(0.71f * time_s),
		-0.0265f * std::sin(0.53f * time_s),
		0.0340f * std::cos(0.17f * time_s)
	};
	const float roll = 0.06f * std::sin(0.71f * time_s);
	const float pitch = 0.05f * std::cos(0.53f * time_s);
	const float yaw = 0.20f * std::sin(0.17f * time_s);
	state.rotation_body_ned = rotationFromYawPitchRoll(yaw, pitch, roll);
	state.velocity_valid = true;
	state.attitude_valid = true;
	state.angular_velocity_valid = true;
	return state;
}

NativeThrustMomentCommand syntheticBaseline(const NativeVehicleParameters &vehicle, float time_s)
{
	NativeThrustMomentCommand command{};
	command.thrust_n = vehicle.mass_kg * vehicle.gravity_m_s2
			   + 0.75f * std::sin(0.41f * time_s)
			   + 0.18f * std::cos(1.13f * time_s);
	command.moment_n_m = {
		0.012f * std::sin(0.83f * time_s),
		0.010f * std::cos(0.67f * time_s),
		0.002f * std::sin(0.31f * time_s)
	};
	command.valid = true;
	return command;
}

void recordCheck(NativeL1SelfTestResult &result, bool pass, float error = 0.f)
{
	++result.checks;
	result.maximum_error = std::max(result.maximum_error, std::fabs(error));

	if (!pass) {
		++result.failures;
	}
}

} // namespace

NativeL1Adaptive::NativeL1Adaptive(
	const NativeVehicleParameters &vehicle_parameters,
	const NativeL1Parameters &parameters) :
	_vehicle_parameters(vehicle_parameters),
	_parameters(parameters)
{
	reset();
}

void NativeL1Adaptive::reset()
{
	_initialized = false;
	_velocity_hat_prev_ned = {};
	_omega_hat_prev_body = {};
	_velocity_prev_ned = {};
	_omega_prev_body = {};
	_rotation_prev_body_ned = {};
	_baseline_command_prev = {};
	_adaptive_command_prev = {};
	_sigma_matched_hat_prev = {};
	_sigma_unmatched_hat_prev = {};
	_lpf1_prev = {};
	_lpf2_prev = {};
}

Vector4f NativeL1Adaptive::update(
	const NativeVehicleState &state,
	const NativeThrustMomentCommand &baseline_command,
	NativeL1Debug *debug_pointer)
{
	NativeL1Debug local_debug{};
	NativeL1Debug &debug = debug_pointer ? *debug_pointer : local_debug;
	debug = {};
	debug.enabled = _parameters.enabled;
	const Vector4f zero{};

	if (!state.velocity_valid || !state.attitude_valid || !state.angular_velocity_valid
	    || !baseline_command.valid || !finite(state.velocity_ned)
	    || !finite(state.angular_velocity_body_frd)
	    || !std::isfinite(baseline_command.thrust_n) || !finite(baseline_command.moment_n_m)) {
		return zero;
	}

	const float dt = _parameters.dt_s;
	const float mass = _vehicle_parameters.mass_kg;
	const Vector3f inertia = _vehicle_parameters.inertia_diagonal_kg_m2;

	const bool parameters_valid = std::isfinite(dt) && dt > 0.f
				      && std::isfinite(mass) && mass > 0.f
				      && finite(inertia) && inertia.x > 0.f && inertia.y > 0.f && inertia.z > 0.f
				      && std::isfinite(_parameters.as_velocity)
				      && std::isfinite(_parameters.as_omega)
				      && std::isfinite(_parameters.cutoff_q1_thrust_rad_s)
				      && std::isfinite(_parameters.cutoff_q1_moment_rad_s)
				      && std::isfinite(_parameters.cutoff_q2_moment_rad_s)
				      && _parameters.cutoff_q1_thrust_rad_s >= 0.f
				      && _parameters.cutoff_q1_moment_rad_s >= 0.f
				      && _parameters.cutoff_q2_moment_rad_s >= 0.f;

	if (!parameters_valid) {
		return zero;
	}

	const Vector3f velocity_now = state.velocity_ned;
	const Vector3f omega_now = state.angular_velocity_body_frd;
	const Matrix3f rotation_now = state.rotation_body_ned;
	const Vector4f baseline_now {
		baseline_command.thrust_n,
		baseline_command.moment_n_m.x,
		baseline_command.moment_n_m.y,
		baseline_command.moment_n_m.z
	};

	if (!_initialized) {
		_initialized = true;
		_velocity_hat_prev_ned = velocity_now;
		_omega_hat_prev_body = omega_now;
		_velocity_prev_ned = velocity_now;
		_omega_prev_body = omega_now;
		_rotation_prev_body_ned = rotation_now;
		_baseline_command_prev = baseline_now;
		debug.initialized = true;
		debug.valid = true;
		debug.velocity_hat_ned = velocity_now;
		debug.omega_hat_body = omega_now;
		return zero;
	}

	const Vector3f velocity_error_previous = subtract(_velocity_hat_prev_ned, _velocity_prev_ned);
	const Vector3f omega_error_previous = subtract(_omega_hat_prev_body, _omega_prev_body);
	const float mass_inverse = 1.f / mass;
	const float total_previous_thrust = _baseline_command_prev.x + _adaptive_command_prev.x
					  + _sigma_matched_hat_prev.x;

	Vector3f velocity_derivative {0.f, 0.f, _vehicle_parameters.gravity_m_s2};
	velocity_derivative = add(velocity_derivative,
				  multiply(column(_rotation_prev_body_ned, 2), -total_previous_thrust * mass_inverse));
	velocity_derivative = add(velocity_derivative,
				  multiply(column(_rotation_prev_body_ned, 0), _sigma_unmatched_hat_prev.x * mass_inverse));
	velocity_derivative = add(velocity_derivative,
				  multiply(column(_rotation_prev_body_ned, 1), _sigma_unmatched_hat_prev.y * mass_inverse));
	velocity_derivative = add(velocity_derivative, multiply(velocity_error_previous, _parameters.as_velocity));
	const Vector3f velocity_hat = add(_velocity_hat_prev_ned, multiply(velocity_derivative, dt));

	const Vector3f previous_total_moment {
		_baseline_command_prev.y + _adaptive_command_prev.y + _sigma_matched_hat_prev.y,
		_baseline_command_prev.z + _adaptive_command_prev.z + _sigma_matched_hat_prev.z,
		_baseline_command_prev.w + _adaptive_command_prev.w + _sigma_matched_hat_prev.w
	};
	const Vector3f inertia_inverse {1.f / inertia.x, 1.f / inertia.y, 1.f / inertia.z};
	const Vector3f gyroscopic = cross(_omega_prev_body, elementMultiply(inertia, _omega_prev_body));
	Vector3f omega_derivative = multiply(elementMultiply(inertia_inverse, gyroscopic), -1.f);
	omega_derivative = add(omega_derivative, elementMultiply(inertia_inverse, previous_total_moment));
	omega_derivative = add(omega_derivative, multiply(omega_error_previous, _parameters.as_omega));
	const Vector3f omega_hat = add(_omega_hat_prev_body, multiply(omega_derivative, dt));

	const Vector3f velocity_prediction_error = subtract(velocity_hat, velocity_now);
	const Vector3f omega_prediction_error = subtract(omega_hat, omega_now);
	const float exp_velocity = std::exp(_parameters.as_velocity * dt);
	const float exp_omega = std::exp(_parameters.as_omega * dt);
	const float velocity_denominator = exp_velocity - 1.f;
	const float omega_denominator = exp_omega - 1.f;

	if (std::fabs(velocity_denominator) <= 1.e-9f || std::fabs(omega_denominator) <= 1.e-9f) {
		return zero;
	}

	const Vector3f phi_velocity = multiply(velocity_prediction_error,
					      _parameters.as_velocity * exp_velocity / velocity_denominator);
	const Vector3f phi_omega = multiply(omega_prediction_error,
					   _parameters.as_omega * exp_omega / omega_denominator);

	Vector4f sigma_matched{};
	Vector2f sigma_unmatched{};
	sigma_matched.x = mass * dot(column(rotation_now, 2), phi_velocity);
	const Vector3f sigma_moment = multiply(elementMultiply(inertia, phi_omega), -1.f);
	sigma_matched.y = sigma_moment.x;
	sigma_matched.z = sigma_moment.y;
	sigma_matched.w = sigma_moment.z;
	sigma_unmatched.x = -mass * dot(column(rotation_now, 0), phi_velocity);
	sigma_unmatched.y = -mass * dot(column(rotation_now, 1), phi_velocity);

	const float q1_thrust_alpha = std::exp(-_parameters.cutoff_q1_thrust_rad_s * dt);
	const float q1_moment_alpha = std::exp(-_parameters.cutoff_q1_moment_rad_s * dt);
	Vector4f lpf1{};
	lpf1.x = q1_thrust_alpha * _lpf1_prev.x + (1.f - q1_thrust_alpha) * sigma_matched.x;
	lpf1.y = q1_moment_alpha * _lpf1_prev.y + (1.f - q1_moment_alpha) * sigma_matched.y;
	lpf1.z = q1_moment_alpha * _lpf1_prev.z + (1.f - q1_moment_alpha) * sigma_matched.z;
	lpf1.w = q1_moment_alpha * _lpf1_prev.w + (1.f - q1_moment_alpha) * sigma_matched.w;

	const float q2_moment_alpha = std::exp(-_parameters.cutoff_q2_moment_rad_s * dt);
	Vector4f lpf2{};
	lpf2.x = lpf1.x;
	lpf2.y = q2_moment_alpha * _lpf2_prev.y + (1.f - q2_moment_alpha) * lpf1.y;
	lpf2.z = q2_moment_alpha * _lpf2_prev.z + (1.f - q2_moment_alpha) * lpf1.z;
	lpf2.w = q2_moment_alpha * _lpf2_prev.w + (1.f - q2_moment_alpha) * lpf1.w;

	Vector4f adaptive_unclamped {-lpf2.x, -lpf2.y, -lpf2.z, -lpf2.w};
	Vector4f adaptive = adaptive_unclamped;
	adaptive.x = std::clamp(adaptive.x, -_parameters.max_adaptive_thrust_n, _parameters.max_adaptive_thrust_n);
	adaptive.y = std::clamp(adaptive.y, -_parameters.max_adaptive_roll_pitch_moment_n_m,
				_parameters.max_adaptive_roll_pitch_moment_n_m);
	adaptive.z = std::clamp(adaptive.z, -_parameters.max_adaptive_roll_pitch_moment_n_m,
				_parameters.max_adaptive_roll_pitch_moment_n_m);
	adaptive.w = std::clamp(adaptive.w, -_parameters.max_adaptive_yaw_moment_n_m,
				_parameters.max_adaptive_yaw_moment_n_m);

	const bool command_limited = _parameters.enabled
				     && maximumAbsoluteDifference(adaptive, adaptive_unclamped) > 1.e-9f;

	if (!_parameters.enabled) {
		adaptive = {};
	}

	_velocity_hat_prev_ned = velocity_hat;
	_omega_hat_prev_body = omega_hat;
	_velocity_prev_ned = velocity_now;
	_omega_prev_body = omega_now;
	_rotation_prev_body_ned = rotation_now;
	_baseline_command_prev = baseline_now;
	_adaptive_command_prev = adaptive;
	_sigma_matched_hat_prev = sigma_matched;
	_sigma_unmatched_hat_prev = sigma_unmatched;
	_lpf1_prev = lpf1;
	_lpf2_prev = lpf2;

	debug.velocity_hat_ned = velocity_hat;
	debug.velocity_prediction_error_ned = velocity_prediction_error;
	debug.omega_hat_body = omega_hat;
	debug.omega_prediction_error_body = omega_prediction_error;
	debug.sigma_matched_hat = sigma_matched;
	debug.sigma_unmatched_hat = sigma_unmatched;
	debug.lpf1_output = lpf1;
	debug.lpf2_output = lpf2;
	debug.adaptive_command_unclamped = adaptive_unclamped;
	debug.adaptive_command = adaptive;
	debug.initialized = true;
	debug.valid = finite(velocity_hat) && finite(omega_hat) && finite(sigma_matched)
		      && finite(sigma_unmatched) && finite(adaptive_unclamped) && finite(adaptive);
	debug.command_limited = command_limited;
	return adaptive;
}

NativeL1SelfTestResult NativeL1Adaptive::runSelfTest()
{
	NativeL1SelfTestResult result{};
	NativeVehicleParameters vehicle{};
	NativeL1Parameters parameters{};
	parameters.dt_s = 0.0025f;
	parameters.max_adaptive_thrust_n = 1000.f;
	parameters.max_adaptive_roll_pitch_moment_n_m = 1000.f;
	parameters.max_adaptive_yaw_moment_n_m = 1000.f;

	const float coefficient_velocity = std::exp(parameters.as_velocity * parameters.dt_s);
	const float coefficient_omega = std::exp(parameters.as_omega * parameters.dt_s);
	const float coefficient_q2 = std::exp(-parameters.cutoff_q2_moment_rad_s * parameters.dt_s);
	recordCheck(result, std::fabs(coefficient_velocity - 0.9875778005f) <= 2.e-7f,
		    coefficient_velocity - 0.9875778005f);
	recordCheck(result, std::fabs(coefficient_omega - 0.9753099120f) <= 2.e-7f,
		    coefficient_omega - 0.9753099120f);
	recordCheck(result, std::fabs(coefficient_q2 - 0.9950124792f) <= 2.e-7f,
		    coefficient_q2 - 0.9950124792f);

	NativeL1Adaptive controller(vehicle, parameters);
	NativeL1Debug debug{};
	Vector4f command{};

	for (int sample = 0; sample <= 2000; ++sample) {
		const float time_s = static_cast<float>(sample) * parameters.dt_s;
		command = controller.update(syntheticState(time_s), syntheticBaseline(vehicle, time_s), &debug);
	}

	const Vector4f expected_command {20.768377f, 0.034974959f, -0.005995047f, 0.010117169f};
	const Vector4f expected_sigma {-21.321140f, -0.024002733f, 0.015650334f, -0.012004287f};
	const float command_error = maximumAbsoluteDifference(command, expected_command);
	const float sigma_error = maximumAbsoluteDifference(debug.sigma_matched_hat, expected_sigma);
	recordCheck(result, command_error <= 0.050f, command_error);
	recordCheck(result, sigma_error <= 0.050f, sigma_error);
	recordCheck(result, debug.valid);
	recordCheck(result, debug.initialized);

	NativeL1Adaptive direction_controller(vehicle, parameters);
	NativeVehicleState direction_state{};
	direction_state.velocity_valid = true;
	direction_state.attitude_valid = true;
	direction_state.angular_velocity_valid = true;
	NativeThrustMomentCommand hover{};
	hover.thrust_n = vehicle.mass_kg * vehicle.gravity_m_s2;
	hover.valid = true;
	direction_controller.update(direction_state, hover, nullptr);
	direction_state.angular_velocity_body_frd.x = 0.5f;
	Vector4f restoring{};

	for (int cycle = 0; cycle < 10; ++cycle) {
		restoring = direction_controller.update(direction_state, hover, nullptr);
	}

	recordCheck(result, restoring.y < 0.f);
	recordCheck(result, std::fabs(restoring.z) <= 1.e-6f, restoring.z);
	recordCheck(result, std::fabs(restoring.w) <= 1.e-6f, restoring.w);

	NativeL1Adaptive reset_controller(vehicle, parameters);
	Vector4f first_run{};
	Vector4f second_run{};

	for (int sample = 0; sample <= 400; ++sample) {
		const float time_s = static_cast<float>(sample) * parameters.dt_s;
		first_run = reset_controller.update(syntheticState(time_s), syntheticBaseline(vehicle, time_s), nullptr);
	}

	reset_controller.reset();

	for (int sample = 0; sample <= 400; ++sample) {
		const float time_s = static_cast<float>(sample) * parameters.dt_s;
		second_run = reset_controller.update(syntheticState(time_s), syntheticBaseline(vehicle, time_s), nullptr);
	}

	const float reset_error = maximumAbsoluteDifference(first_run, second_run);
	recordCheck(result, reset_error <= 1.e-6f, reset_error);

	NativeL1Parameters shadow_parameters = parameters;
	shadow_parameters.enabled = false;
	NativeL1Adaptive shadow_controller(vehicle, shadow_parameters);
	NativeL1Debug shadow_debug{};
	Vector4f shadow_command{};

	for (int sample = 0; sample <= 2000; ++sample) {
		const float time_s = static_cast<float>(sample) * shadow_parameters.dt_s;
		shadow_command = shadow_controller.update(
			syntheticState(time_s),
			syntheticBaseline(vehicle, time_s),
			&shadow_debug);
	}

	recordCheck(result, maximumAbsolute(shadow_command) <= 1.e-6f,
		maximumAbsolute(shadow_command));
	recordCheck(result, maximumAbsolute(shadow_debug.adaptive_command) <= 1.e-6f,
		maximumAbsolute(shadow_debug.adaptive_command));
	recordCheck(result, maximumAbsolute(shadow_debug.adaptive_command_unclamped) > 0.1f);
	recordCheck(result, shadow_debug.valid);
	recordCheck(result, shadow_debug.initialized);
	recordCheck(result, !shadow_debug.enabled);
	recordCheck(result, !shadow_debug.command_limited);

	result.final_adaptive_thrust_n = command.x;
	result.final_adaptive_roll_moment_n_m = command.y;
	result.restoring_roll_command_n_m = restoring.y;
	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
