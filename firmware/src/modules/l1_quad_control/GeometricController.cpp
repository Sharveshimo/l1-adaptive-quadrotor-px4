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

#include "GeometricController.hpp"

#include <algorithm>
#include <cmath>

namespace l1_quad
{
namespace
{

constexpr float kSmallNorm = 1.e-8f;
constexpr float kPi = 3.14159265358979323846f;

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

float dot(const Vector3f &a, const Vector3f &b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vector3f cross(const Vector3f &a, const Vector3f &b)
{
	return {
		a.y * b.z - a.z * b.y,
		a.z * b.x - a.x * b.z,
		a.x * b.y - a.y * b.x
	};
}

float norm(const Vector3f &value)
{
	return std::sqrt(dot(value, value));
}

bool finite(const Vector3f &value)
{
	return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool finite(const Matrix3f &matrix)
{
	for (int row = 0; row < 3; ++row) {
		for (int column = 0; column < 3; ++column) {
			if (!std::isfinite(matrix.data[row][column])) {
				return false;
			}
		}
	}

	return true;
}

Vector3f column(const Matrix3f &matrix, int index)
{
	return {
		matrix.data[0][index],
		matrix.data[1][index],
		matrix.data[2][index]
	};
}

void setColumn(Matrix3f &matrix, int index, const Vector3f &value)
{
	matrix.data[0][index] = value.x;
	matrix.data[1][index] = value.y;
	matrix.data[2][index] = value.z;
}

Matrix3f zeroMatrix()
{
	Matrix3f matrix{};

	for (auto &row : matrix.data) {
		for (float &value : row) {
			value = 0.f;
		}
	}

	return matrix;
}

Matrix3f identityMatrix()
{
	Matrix3f matrix = zeroMatrix();
	matrix.data[0][0] = 1.f;
	matrix.data[1][1] = 1.f;
	matrix.data[2][2] = 1.f;
	return matrix;
}

Matrix3f transpose(const Matrix3f &matrix)
{
	Matrix3f result = zeroMatrix();

	for (int row = 0; row < 3; ++row) {
		for (int column_index = 0; column_index < 3; ++column_index) {
			result.data[row][column_index] = matrix.data[column_index][row];
		}
	}

	return result;
}

Matrix3f subtract(const Matrix3f &a, const Matrix3f &b)
{
	Matrix3f result = zeroMatrix();

	for (int row = 0; row < 3; ++row) {
		for (int column_index = 0; column_index < 3; ++column_index) {
			result.data[row][column_index] = a.data[row][column_index] - b.data[row][column_index];
		}
	}

	return result;
}

Matrix3f multiply(const Matrix3f &matrix, float scalar)
{
	Matrix3f result = zeroMatrix();

	for (int row = 0; row < 3; ++row) {
		for (int column_index = 0; column_index < 3; ++column_index) {
			result.data[row][column_index] = matrix.data[row][column_index] * scalar;
		}
	}

	return result;
}

Matrix3f multiply(const Matrix3f &a, const Matrix3f &b)
{
	Matrix3f result = zeroMatrix();

	for (int row = 0; row < 3; ++row) {
		for (int column_index = 0; column_index < 3; ++column_index) {
			for (int index = 0; index < 3; ++index) {
				result.data[row][column_index] += a.data[row][index] * b.data[index][column_index];
			}
		}
	}

	return result;
}

Vector3f multiply(const Matrix3f &matrix, const Vector3f &vector)
{
	return {
		matrix.data[0][0] * vector.x + matrix.data[0][1] * vector.y + matrix.data[0][2] * vector.z,
		matrix.data[1][0] * vector.x + matrix.data[1][1] * vector.y + matrix.data[1][2] * vector.z,
		matrix.data[2][0] * vector.x + matrix.data[2][1] * vector.y + matrix.data[2][2] * vector.z
	};
}

Matrix3f hat(const Vector3f &vector)
{
	Matrix3f result = zeroMatrix();
	result.data[0][1] = -vector.z;
	result.data[0][2] = vector.y;
	result.data[1][0] = vector.z;
	result.data[1][2] = -vector.x;
	result.data[2][0] = -vector.y;
	result.data[2][1] = vector.x;
	return result;
}

Vector3f vee(const Matrix3f &matrix)
{
	return {
		matrix.data[2][1],
		matrix.data[0][2],
		matrix.data[1][0]
	};
}

Vector3f normalizedOrFallback(const Vector3f &value, const Vector3f &fallback)
{
	const float value_norm = norm(value);

	if (finite(value) && std::isfinite(value_norm) && value_norm > kSmallNorm) {
		return multiply(value, 1.f / value_norm);
	}

	const float fallback_norm = norm(fallback);

	if (finite(fallback) && std::isfinite(fallback_norm) && fallback_norm > kSmallNorm) {
		return multiply(fallback, 1.f / fallback_norm);
	}

	return {0.f, 0.f, 1.f};
}

Vector3f unitVectorDerivative(const Vector3f &vector, const Vector3f &vector_dot)
{
	const float vector_norm = norm(vector);

	if (!finite(vector) || !finite(vector_dot) || !std::isfinite(vector_norm) || vector_norm <= kSmallNorm) {
		return {};
	}

	const Vector3f unit = multiply(vector, 1.f / vector_norm);
	return multiply(
		subtract(vector_dot, multiply(unit, dot(unit, vector_dot))),
		1.f / vector_norm);
}

Vector3f unitVectorSecondDerivative(
	const Vector3f &vector,
	const Vector3f &vector_dot,
	const Vector3f &vector_ddot)
{
	const float vector_norm = norm(vector);

	if (!finite(vector) || !finite(vector_dot) || !finite(vector_ddot)
	    || !std::isfinite(vector_norm) || vector_norm <= kSmallNorm) {
		return {};
	}

	const float vector_dot_product = dot(vector, vector_dot);
	const float derivative_dot_product = dot(vector_dot, vector_dot) + dot(vector, vector_ddot);
	const float norm_cubed = vector_norm * vector_norm * vector_norm;
	const float norm_fifth = norm_cubed * vector_norm * vector_norm;
	Vector3f result = multiply(vector_ddot, 1.f / vector_norm);
	result = add(result, multiply(vector_dot, -2.f * vector_dot_product / norm_cubed));
	result = add(result, multiply(vector, -derivative_dot_product / norm_cubed));
	result = add(result, multiply(vector, 3.f * vector_dot_product * vector_dot_product / norm_fifth));
	return result;
}

Matrix3f rotationAxisAngle(const Vector3f &axis, float angle_rad)
{
	const Vector3f unit = normalizedOrFallback(axis, {1.f, 0.f, 0.f});
	const float cosine = std::cos(angle_rad);
	const float sine = std::sin(angle_rad);
	const float one_minus_cosine = 1.f - cosine;
	Matrix3f result = zeroMatrix();
	result.data[0][0] = cosine + unit.x * unit.x * one_minus_cosine;
	result.data[0][1] = unit.x * unit.y * one_minus_cosine - unit.z * sine;
	result.data[0][2] = unit.x * unit.z * one_minus_cosine + unit.y * sine;
	result.data[1][0] = unit.y * unit.x * one_minus_cosine + unit.z * sine;
	result.data[1][1] = cosine + unit.y * unit.y * one_minus_cosine;
	result.data[1][2] = unit.y * unit.z * one_minus_cosine - unit.x * sine;
	result.data[2][0] = unit.z * unit.x * one_minus_cosine - unit.y * sine;
	result.data[2][1] = unit.z * unit.y * one_minus_cosine + unit.x * sine;
	result.data[2][2] = cosine + unit.z * unit.z * one_minus_cosine;
	return result;
}

void recordCheck(NativeGeometricSelfTestResult &result, bool pass, float error = 0.f)
{
	++result.checks;
	result.maximum_error = std::max(result.maximum_error, std::fabs(error));

	if (!pass) {
		++result.failures;
	}
}

NativeVehicleState hoverState(const Matrix3f &rotation)
{
	NativeVehicleState state{};
	state.rotation_body_ned = rotation;
	state.velocity_valid = true;
	state.attitude_valid = true;
	state.angular_velocity_valid = true;
	return state;
}

NativeTrajectoryPoint hoverReference(const Vector3f &position)
{
	NativeTrajectoryPoint reference{};
	reference.position_ned = position;
	reference.valid = true;
	return reference;
}

} // namespace

NativeGeometricController::NativeGeometricController(
	const NativeVehicleParameters &vehicle_parameters,
	const NativeGeometricGains &gains) :
	_vehicle_parameters(vehicle_parameters),
	_gains(gains)
{
}

NativeThrustMomentCommand NativeGeometricController::compute(
	const NativeVehicleState &state,
	const NativeTrajectoryPoint &reference,
	NativeGeometricDebug *debug_pointer) const
{
	NativeGeometricDebug local_debug{};
	NativeGeometricDebug &debug = debug_pointer ? *debug_pointer : local_debug;
	debug = {};
	NativeThrustMomentCommand command{};

	if (!state.velocity_valid || !state.attitude_valid || !state.angular_velocity_valid
	    || !reference.valid || !finite(state.position_ned) || !finite(state.velocity_ned)
	    || !finite(state.rotation_body_ned) || !finite(state.angular_velocity_body_frd)
	    || !finite(reference.position_ned) || !finite(reference.velocity_ned)
	    || !finite(reference.acceleration_ned) || !finite(reference.jerk_ned)
	    || !finite(reference.snap_ned) || !std::isfinite(reference.yaw_rad)
	    || !std::isfinite(reference.yaw_rate_rad_s)
	    || !std::isfinite(reference.yaw_acceleration_rad_s2)) {
		return command;
	}

	const float mass = _vehicle_parameters.mass_kg;
	const float gravity = _vehicle_parameters.gravity_m_s2;
	const Vector3f inertia = _vehicle_parameters.inertia_diagonal_kg_m2;

	if (!std::isfinite(mass) || mass <= 0.f || !std::isfinite(gravity) || !finite(inertia)
	    || inertia.x <= 0.f || inertia.y <= 0.f || inertia.z <= 0.f) {
		return command;
	}

	const Matrix3f &rotation = state.rotation_body_ned;
	const Vector3f omega = state.angular_velocity_body_frd;
	const Vector3f body_z_axis = column(rotation, 2);
	const Vector3f position_error = subtract(state.position_ned, reference.position_ned);
	const Vector3f velocity_error = subtract(state.velocity_ned, reference.velocity_ned);
	Vector3f target_force{};
	target_force.x = mass * reference.acceleration_ned.x
			 - _gains.k_position.x * position_error.x
			 - _gains.k_velocity.x * velocity_error.x;
	target_force.y = mass * reference.acceleration_ned.y
			 - _gains.k_position.y * position_error.y
			 - _gains.k_velocity.y * velocity_error.y;
	target_force.z = mass * (reference.acceleration_ned.z - gravity)
			 - _gains.k_position.z * position_error.z
			 - _gains.k_velocity.z * velocity_error.z;

	const float target_thrust = -dot(target_force, body_z_axis);
	const Vector3f desired_body_z = normalizedOrFallback(multiply(target_force, -1.f), body_z_axis);
	const float yaw = reference.yaw_rad;
	const float yaw_dot = reference.yaw_rate_rad_s;
	const float yaw_ddot = reference.yaw_acceleration_rad_s2;
	const Vector3f desired_heading_axis{std::cos(yaw), std::sin(yaw), 0.f};
	const Vector3f desired_heading_axis_dot{-std::sin(yaw) * yaw_dot, std::cos(yaw) * yaw_dot, 0.f};
	const Vector3f desired_heading_axis_ddot{
		-std::cos(yaw) * yaw_dot * yaw_dot - std::sin(yaw) * yaw_ddot,
		-std::sin(yaw) * yaw_dot * yaw_dot + std::cos(yaw) * yaw_ddot,
		0.f
	};

	Vector3f acceleration_error{0.f, 0.f, gravity};
	acceleration_error = add(acceleration_error, multiply(body_z_axis, -target_thrust / mass));
	acceleration_error = subtract(acceleration_error, reference.acceleration_ned);
	Vector3f target_force_dot{};
	target_force_dot.x = -_gains.k_position.x * velocity_error.x
			     - _gains.k_velocity.x * acceleration_error.x
			     + mass * reference.jerk_ned.x;
	target_force_dot.y = -_gains.k_position.y * velocity_error.y
			     - _gains.k_velocity.y * acceleration_error.y
			     + mass * reference.jerk_ned.y;
	target_force_dot.z = -_gains.k_position.z * velocity_error.z
			     - _gains.k_velocity.z * acceleration_error.z
			     + mass * reference.jerk_ned.z;

	const Vector3f body_z_dot = multiply(multiply(rotation, hat(omega)), Vector3f{0.f, 0.f, 1.f});
	const float target_thrust_dot = -dot(target_force_dot, body_z_axis) - dot(target_force, body_z_dot);
	Vector3f jerk_error = multiply(body_z_axis, -target_thrust_dot / mass);
	jerk_error = add(jerk_error, multiply(body_z_dot, -target_thrust / mass));
	jerk_error = subtract(jerk_error, reference.jerk_ned);
	Vector3f target_force_ddot{};
	target_force_ddot.x = -_gains.k_position.x * acceleration_error.x
			       - _gains.k_velocity.x * jerk_error.x
			       + mass * reference.snap_ned.x;
	target_force_ddot.y = -_gains.k_position.y * acceleration_error.y
			       - _gains.k_velocity.y * jerk_error.y
			       + mass * reference.snap_ned.y;
	target_force_ddot.z = -_gains.k_position.z * acceleration_error.z
			       - _gains.k_velocity.z * jerk_error.z
			       + mass * reference.snap_ned.z;

	const Vector3f b3c = desired_body_z;
	const Vector3f b3c_dot = unitVectorDerivative(multiply(target_force, -1.f), multiply(target_force_dot, -1.f));
	const Vector3f b3c_ddot = unitVectorSecondDerivative(
		multiply(target_force, -1.f),
		multiply(target_force_dot, -1.f),
		multiply(target_force_ddot, -1.f));
	const Vector3f a2 = cross(b3c, desired_heading_axis);
	const Vector3f a2_dot = add(cross(b3c_dot, desired_heading_axis), cross(b3c, desired_heading_axis_dot));
	Vector3f a2_ddot = cross(b3c_ddot, desired_heading_axis);
	a2_ddot = add(a2_ddot, multiply(cross(b3c_dot, desired_heading_axis_dot), 2.f));
	a2_ddot = add(a2_ddot, cross(b3c, desired_heading_axis_ddot));
	const Vector3f b2c = normalizedOrFallback(a2, {0.f, 1.f, 0.f});
	const Vector3f b2c_dot = unitVectorDerivative(a2, a2_dot);
	const Vector3f b2c_ddot = unitVectorSecondDerivative(a2, a2_dot, a2_ddot);
	const Vector3f b1c = cross(b2c, b3c);
	const Vector3f b1c_dot = add(cross(b2c_dot, b3c), cross(b2c, b3c_dot));
	Vector3f b1c_ddot = cross(b2c_ddot, b3c);
	b1c_ddot = add(b1c_ddot, multiply(cross(b2c_dot, b3c_dot), 2.f));
	b1c_ddot = add(b1c_ddot, cross(b2c, b3c_ddot));

	Matrix3f desired_rotation = zeroMatrix();
	Matrix3f desired_rotation_dot = zeroMatrix();
	Matrix3f desired_rotation_ddot = zeroMatrix();
	setColumn(desired_rotation, 0, b1c);
	setColumn(desired_rotation, 1, b2c);
	setColumn(desired_rotation, 2, b3c);
	setColumn(desired_rotation_dot, 0, b1c_dot);
	setColumn(desired_rotation_dot, 1, b2c_dot);
	setColumn(desired_rotation_dot, 2, b3c_dot);
	setColumn(desired_rotation_ddot, 0, b1c_ddot);
	setColumn(desired_rotation_ddot, 1, b2c_ddot);
	setColumn(desired_rotation_ddot, 2, b3c_ddot);

	const Matrix3f desired_rotation_transpose = transpose(desired_rotation);
	const Matrix3f rotation_transpose = transpose(rotation);
	const Matrix3f attitude_error_matrix = multiply(
		subtract(multiply(desired_rotation_transpose, rotation), multiply(rotation_transpose, desired_rotation)),
		0.5f);
	const Vector3f attitude_error = vee(attitude_error_matrix);
	const Vector3f desired_omega = vee(multiply(desired_rotation_transpose, desired_rotation_dot));
	const Matrix3f desired_omega_hat = hat(desired_omega);
	const Vector3f desired_omega_dot = vee(subtract(
		multiply(desired_rotation_transpose, desired_rotation_ddot),
		multiply(desired_omega_hat, desired_omega_hat)));
	const Matrix3f rotation_error = multiply(rotation_transpose, desired_rotation);
	const Vector3f angular_velocity_error = subtract(omega, multiply(rotation_error, desired_omega));
	Vector3f feedback_moment = multiply(elementMultiply(_gains.k_rotation, attitude_error), -1.f);
	feedback_moment = add(feedback_moment,
		multiply(elementMultiply(_gains.k_angular_velocity, angular_velocity_error), -1.f));
	const Vector3f gyro_moment = cross(omega, elementMultiply(inertia, omega));
	const Vector3f feedforward_argument = subtract(
		multiply(multiply(hat(omega), rotation_error), desired_omega),
		multiply(rotation_error, desired_omega_dot));
	Vector3f moment = add(feedback_moment, gyro_moment);
	moment = subtract(moment, elementMultiply(inertia, feedforward_argument));

	command.thrust_n = target_thrust;
	command.moment_n_m = moment;
	command.valid = std::isfinite(command.thrust_n) && finite(command.moment_n_m);
	debug.position_error_ned = position_error;
	debug.velocity_error_ned = velocity_error;
	debug.target_force_ned = target_force;
	debug.attitude_error = attitude_error;
	debug.angular_velocity_error_body = angular_velocity_error;
	debug.thrust_n = command.thrust_n;
	debug.moment_n_m = command.moment_n_m;
	debug.valid = command.valid;
	return command;
}

NativeGeometricSelfTestResult NativeGeometricController::runSelfTest()
{
	NativeGeometricSelfTestResult result{};
	NativeVehicleParameters vehicle{};
	NativeGeometricController controller(vehicle, NativeGeometricGains{});
	const Matrix3f identity = identityMatrix();
	NativeVehicleState state = hoverState(identity);
	NativeTrajectoryPoint reference = hoverReference({});
	NativeGeometricDebug debug{};
	NativeThrustMomentCommand command = controller.compute(state, reference, &debug);
	const float expected_hover_thrust = 20.230215384615384f;
	const float hover_error = std::fabs(command.thrust_n - expected_hover_thrust);
	recordCheck(result, command.valid);
	recordCheck(result, hover_error <= 5.e-5f, hover_error);
	recordCheck(result, norm(command.moment_n_m) <= 5.e-5f, norm(command.moment_n_m));
	result.hover_thrust_n = command.thrust_n;

	reference = hoverReference({0.f, 0.f, -0.15f});
	command = controller.compute(state, reference, nullptr);
	const float above_error = std::fabs(command.thrust_n - 24.370215384615384f);
	recordCheck(result, command.valid);
	recordCheck(result, above_error <= 5.e-5f, above_error);

	reference = hoverReference({0.f, 0.f, 0.15f});
	command = controller.compute(state, reference, nullptr);
	const float below_error = std::fabs(command.thrust_n - 16.090215384615384f);
	recordCheck(result, command.valid);
	recordCheck(result, below_error <= 5.e-5f, below_error);

	const float angle_rad = 5.f * kPi / 180.f;
	state = hoverState(rotationAxisAngle({1.f, 0.f, 0.f}, angle_rad));
	reference = hoverReference({});
	command = controller.compute(state, reference, &debug);
	const float positive_roll_expected = -0.588855f;
	const float positive_roll_error = std::fabs(command.moment_n_m.x - positive_roll_expected);
	recordCheck(result, command.valid);
	recordCheck(result, command.moment_n_m.x < 0.f);
	recordCheck(result, positive_roll_error <= 5.e-4f, positive_roll_error);
	recordCheck(result, std::fabs(command.moment_n_m.y) <= 5.e-5f, command.moment_n_m.y);
	recordCheck(result, std::fabs(command.moment_n_m.z) <= 5.e-5f, command.moment_n_m.z);
	result.positive_roll_moment_n_m = command.moment_n_m.x;

	state = hoverState(rotationAxisAngle({1.f, 0.f, 0.f}, -angle_rad));
	command = controller.compute(state, reference, nullptr);
	recordCheck(result, command.valid);
	recordCheck(result, command.moment_n_m.x > 0.f);
	recordCheck(result, std::fabs(command.moment_n_m.x + positive_roll_expected) <= 5.e-4f,
		command.moment_n_m.x + positive_roll_expected);

	state = hoverState(rotationAxisAngle({0.f, 1.f, 0.f}, angle_rad));
	command = controller.compute(state, reference, nullptr);
	const float positive_pitch_expected = -0.588855f;
	const float positive_pitch_error = std::fabs(command.moment_n_m.y - positive_pitch_expected);
	recordCheck(result, command.valid);
	recordCheck(result, command.moment_n_m.y < 0.f);
	recordCheck(result, positive_pitch_error <= 5.e-4f, positive_pitch_error);
	recordCheck(result, std::fabs(command.moment_n_m.x) <= 5.e-5f, command.moment_n_m.x);
	recordCheck(result, std::fabs(command.moment_n_m.z) <= 5.e-5f, command.moment_n_m.z);
	result.positive_pitch_moment_n_m = command.moment_n_m.y;

	state = hoverState(rotationAxisAngle({0.f, 1.f, 0.f}, -angle_rad));
	command = controller.compute(state, reference, nullptr);
	recordCheck(result, command.valid);
	recordCheck(result, command.moment_n_m.y > 0.f);
	recordCheck(result, std::fabs(command.moment_n_m.y + positive_pitch_expected) <= 5.e-4f,
		command.moment_n_m.y + positive_pitch_expected);

	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
