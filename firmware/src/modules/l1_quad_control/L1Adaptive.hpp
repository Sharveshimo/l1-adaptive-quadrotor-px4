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

#pragma once

#include <cstdint>

namespace l1_quad
{

struct Vector2f
{
	float x{0.f};
	float y{0.f};
};

struct Vector3f
{
	float x{0.f};
	float y{0.f};
	float z{0.f};
};

struct Vector4f
{
	float x{0.f};
	float y{0.f};
	float z{0.f};
	float w{0.f};
};

struct Matrix3f
{
	float data[3][3] {
		{1.f, 0.f, 0.f},
		{0.f, 1.f, 0.f},
		{0.f, 0.f, 1.f}
	};
};

struct NativeVehicleParameters
{
	float gravity_m_s2{9.8f};
	float mass_kg{2.064307692307692f};
	Vector3f inertia_diagonal_kg_m2{0.023f, 0.023f, 0.0459f};
};

struct NativeL1Parameters
{
	bool enabled{true};
	float dt_s{0.0025f};
	float as_velocity{-5.f};
	float as_omega{-10.f};
	float cutoff_q1_thrust_rad_s{10.f};
	float cutoff_q1_moment_rad_s{10.f};
	float cutoff_q2_moment_rad_s{2.f};
	float max_adaptive_thrust_n{2.f};
	float max_adaptive_roll_pitch_moment_n_m{0.15f};
	float max_adaptive_yaw_moment_n_m{0.01f};
};

struct NativeVehicleState
{
	Vector3f position_ned{};
	Vector3f velocity_ned{};
	Matrix3f rotation_body_ned{};
	Vector3f angular_velocity_body_frd{};
	bool velocity_valid{false};
	bool attitude_valid{false};
	bool angular_velocity_valid{false};
};

struct NativeThrustMomentCommand
{
	float thrust_n{0.f};
	Vector3f moment_n_m{};
	bool valid{false};
};

struct NativeL1Debug
{
	Vector3f velocity_hat_ned{};
	Vector3f velocity_prediction_error_ned{};
	Vector3f omega_hat_body{};
	Vector3f omega_prediction_error_body{};
	Vector4f sigma_matched_hat{};
	Vector2f sigma_unmatched_hat{};
	Vector4f lpf1_output{};
	Vector4f lpf2_output{};
	Vector4f adaptive_command_unclamped{};
	Vector4f adaptive_command{};
	bool initialized{false};
	bool enabled{false};
	bool command_limited{false};
	bool valid{false};
};

struct NativeL1SelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	float final_adaptive_thrust_n{0.f};
	float final_adaptive_roll_moment_n_m{0.f};
	float restoring_roll_command_n_m{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class NativeL1Adaptive
{
public:
	NativeL1Adaptive(
		const NativeVehicleParameters &vehicle_parameters = NativeVehicleParameters{},
		const NativeL1Parameters &parameters = NativeL1Parameters{});

	void reset();

	Vector4f update(
		const NativeVehicleState &state,
		const NativeThrustMomentCommand &baseline_command,
		NativeL1Debug *debug = nullptr);

	static NativeL1SelfTestResult runSelfTest();

private:
	NativeVehicleParameters _vehicle_parameters{};
	NativeL1Parameters _parameters{};
	bool _initialized{false};
	Vector3f _velocity_hat_prev_ned{};
	Vector3f _omega_hat_prev_body{};
	Vector3f _velocity_prev_ned{};
	Vector3f _omega_prev_body{};
	Matrix3f _rotation_prev_body_ned{};
	Vector4f _baseline_command_prev{};
	Vector4f _adaptive_command_prev{};
	Vector4f _sigma_matched_hat_prev{};
	Vector2f _sigma_unmatched_hat_prev{};
	Vector4f _lpf1_prev{};
	Vector4f _lpf2_prev{};
};

} // namespace l1_quad
