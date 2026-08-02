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

#include "LiveShadow.hpp"

#include <algorithm>
#include <cmath>

namespace l1_quad
{
namespace
{

constexpr float kSmallNorm = 1.e-8f;
constexpr float kPi = 3.14159265358979323846f;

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

float maximumAbsoluteDifference(const Matrix3f &a, const Matrix3f &b)
{
	float maximum_error = 0.f;

	for (int row = 0; row < 3; ++row) {
		for (int column = 0; column < 3; ++column) {
			maximum_error = std::max(
					 maximum_error,
					 std::fabs(a.data[row][column] - b.data[row][column]));
		}
	}

	return maximum_error;
}

void recordCheck(
	NativeLiveShadowSelfTestResult &result,
	bool pass,
	float error = 0.f)
{
	++result.checks;
	result.maximum_error = std::max(
				       result.maximum_error,
				       std::fabs(error));

	if (!pass) {
		++result.failures;
	}
}

Matrix3f identityMatrix()
{
	return {};
}

NativeVehicleState hoverState()
{
	NativeVehicleState state{};
	state.position_ned = {1.2f, -0.7f, -2.5f};
	state.rotation_body_ned = identityMatrix();
	state.velocity_valid = true;
	state.attitude_valid = true;
	state.angular_velocity_valid = true;
	return state;
}

NativeL1Parameters liveParameters()
{
	NativeL1Parameters parameters{};
	parameters.dt_s = 0.004f;
	parameters.max_adaptive_thrust_n = 1000.f;
	parameters.max_adaptive_roll_pitch_moment_n_m = 1000.f;
	parameters.max_adaptive_yaw_moment_n_m = 1000.f;
	return parameters;
}

} // namespace

bool NativeLiveShadowBridge::quaternionToRotationBodyNed(
	const NativeQuaternion &quaternion,
	Matrix3f &rotation_body_ned)
{
	const float norm_squared =
		quaternion.w * quaternion.w
		+ quaternion.x * quaternion.x
		+ quaternion.y * quaternion.y
		+ quaternion.z * quaternion.z;

	if (!std::isfinite(norm_squared)
	    || norm_squared <= kSmallNorm) {
		return false;
	}

	const float inverse_norm = 1.f / std::sqrt(norm_squared);
	const float w = quaternion.w * inverse_norm;
	const float x = quaternion.x * inverse_norm;
	const float y = quaternion.y * inverse_norm;
	const float z = quaternion.z * inverse_norm;

	rotation_body_ned.data[0][0] = 1.f - 2.f * (y * y + z * z);
	rotation_body_ned.data[0][1] = 2.f * (x * y - w * z);
	rotation_body_ned.data[0][2] = 2.f * (x * z + w * y);
	rotation_body_ned.data[1][0] = 2.f * (x * y + w * z);
	rotation_body_ned.data[1][1] = 1.f - 2.f * (x * x + z * z);
	rotation_body_ned.data[1][2] = 2.f * (y * z - w * x);
	rotation_body_ned.data[2][0] = 2.f * (x * z - w * y);
	rotation_body_ned.data[2][1] = 2.f * (y * z + w * x);
	rotation_body_ned.data[2][2] = 1.f - 2.f * (x * x + y * y);

	return finite(rotation_body_ned);
}

float NativeLiveShadowBridge::yawFromRotationBodyNed(
	const Matrix3f &rotation_body_ned)
{
	if (!finite(rotation_body_ned)) {
		return 0.f;
	}

	return std::atan2(
		       rotation_body_ned.data[1][0],
		       rotation_body_ned.data[0][0]);
}

NativeTrajectoryPoint NativeLiveShadowBridge::holdReference(
	const NativeVehicleState &state)
{
	NativeTrajectoryPoint reference{};

	if (!state.attitude_valid
	    || !finite(state.position_ned)
	    || !finite(state.rotation_body_ned)) {
		return reference;
	}

	reference.position_ned = state.position_ned;
	reference.yaw_rad = yawFromRotationBodyNed(
				    state.rotation_body_ned);
	reference.valid = std::isfinite(reference.yaw_rad);
	return reference;
}

NativeLiveShadowSelfTestResult
NativeLiveShadowBridge::runSelfTest()
{
	NativeLiveShadowSelfTestResult result{};

	Matrix3f rotation{};
	const bool identity_valid = quaternionToRotationBodyNed(
					    {1.f, 0.f, 0.f, 0.f},
					    rotation);
	recordCheck(result, identity_valid);
	const float identity_error = maximumAbsoluteDifference(
					     rotation,
					     identityMatrix());
	recordCheck(result, identity_error <= 1.e-6f, identity_error);

	const float half_angle = 0.25f * kPi;
	Matrix3f yaw_rotation{};
	const bool yaw_valid = quaternionToRotationBodyNed(
				       {std::cos(half_angle), 0.f, 0.f,
					std::sin(half_angle)},
				       yaw_rotation);
	recordCheck(result, yaw_valid);

	Matrix3f expected_yaw{};
	expected_yaw.data[0][0] = 0.f;
	expected_yaw.data[0][1] = -1.f;
	expected_yaw.data[0][2] = 0.f;
	expected_yaw.data[1][0] = 1.f;
	expected_yaw.data[1][1] = 0.f;
	expected_yaw.data[1][2] = 0.f;
	expected_yaw.data[2][0] = 0.f;
	expected_yaw.data[2][1] = 0.f;
	expected_yaw.data[2][2] = 1.f;
	const float yaw_matrix_error = maximumAbsoluteDifference(
					       yaw_rotation,
					       expected_yaw);
	recordCheck(result, yaw_matrix_error <= 2.e-6f, yaw_matrix_error);

	const float recovered_yaw = yawFromRotationBodyNed(
					    yaw_rotation);
	recordCheck(
		result,
		std::fabs(recovered_yaw - 0.5f * kPi) <= 2.e-6f,
		recovered_yaw - 0.5f * kPi);

	Matrix3f invalid_rotation{};
	recordCheck(
		result,
		!quaternionToRotationBodyNed(
			{0.f, 0.f, 0.f, 0.f},
			invalid_rotation));

	NativeVehicleState state = hoverState();
	const NativeTrajectoryPoint reference = holdReference(state);
	recordCheck(result, reference.valid);
	recordCheck(
		result,
		std::fabs(reference.position_ned.x
			  - state.position_ned.x) <= 1.e-6f);
	recordCheck(
		result,
		std::fabs(reference.position_ned.y
			  - state.position_ned.y) <= 1.e-6f);
	recordCheck(
		result,
		std::fabs(reference.position_ned.z
			  - state.position_ned.z) <= 1.e-6f);
	recordCheck(result, std::fabs(reference.yaw_rad) <= 1.e-6f);

	const NativeVehicleParameters vehicle{};
	const NativeGeometricController geometric(vehicle);
	const NativeThrustMomentCommand baseline = geometric.compute(
							state,
							reference,
							nullptr);
	const float expected_hover = vehicle.mass_kg
				     * vehicle.gravity_m_s2;
	recordCheck(result, baseline.valid);
	recordCheck(
		result,
		std::fabs(baseline.thrust_n - expected_hover)
		<= 2.e-5f,
		baseline.thrust_n - expected_hover);
	recordCheck(
		result,
		std::fabs(baseline.moment_n_m.x) <= 1.e-6f,
		baseline.moment_n_m.x);
	recordCheck(
		result,
		std::fabs(baseline.moment_n_m.y) <= 1.e-6f,
		baseline.moment_n_m.y);
	recordCheck(
		result,
		std::fabs(baseline.moment_n_m.z) <= 1.e-6f,
		baseline.moment_n_m.z);

	NativeL1Adaptive l1(vehicle, liveParameters());
	NativeL1Debug debug{};
	const Vector4f initialization = l1.update(
					 state,
					 baseline,
					 &debug);
	recordCheck(result, debug.valid && debug.initialized);
	recordCheck(
		result,
		std::fabs(initialization.x) <= 1.e-6f
		&& std::fabs(initialization.y) <= 1.e-6f
		&& std::fabs(initialization.z) <= 1.e-6f
		&& std::fabs(initialization.w) <= 1.e-6f);

	state.angular_velocity_body_frd.x = 0.5f;
	Vector4f restoring{};

	for (int cycle = 0; cycle < 10; ++cycle) {
		restoring = l1.update(state, baseline, &debug);
	}

	recordCheck(result, debug.valid);
	recordCheck(result, restoring.y < 0.f);
	recordCheck(result, std::fabs(restoring.z) <= 1.e-6f,
		    restoring.z);
	recordCheck(result, std::fabs(restoring.w) <= 1.e-6f,
		    restoring.w);

	result.hover_thrust_n = baseline.thrust_n;
	result.restoring_roll_moment_n_m = restoring.y;
	result.passed = result.failures == 0;
	return result;
}

} // namespace l1_quad
