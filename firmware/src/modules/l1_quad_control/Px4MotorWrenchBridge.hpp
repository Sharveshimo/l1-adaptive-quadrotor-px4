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

#include "L1Adaptive.hpp"

#include <cstddef>
#include <cstdint>

namespace l1_quad
{

constexpr std::size_t kX500MotorCount = 4;

struct Px4MotorWrenchParameters
{
	float minimum_motor_speed_rad_s{150.f};
	float maximum_motor_speed_rad_s{1000.f};
	float motor_constant_n_per_rad_s_squared{8.54858e-6f};
	float moment_constant_m{0.016f};
	float arm_x_m[kX500MotorCount]{0.174f, -0.174f, 0.174f, -0.174f};
	float arm_y_m[kX500MotorCount]{0.174f, -0.174f, -0.174f, 0.174f};
	float yaw_direction[kX500MotorCount]{1.f, 1.f, -1.f, -1.f};
	float minimum_control{-1.e-4f};
	float maximum_control{1.0001f};
};

struct Px4MotorWrenchInput
{
	float control[kX500MotorCount]{};
	bool armed{false};
	bool valid{false};
};

struct Px4MotorWrenchDebug
{
	float control[kX500MotorCount]{};
	float motor_speed_rad_s[kX500MotorCount]{};
	float motor_thrust_n[kX500MotorCount]{};
	NativeThrustMomentCommand command{};
	bool parameters_valid{false};
	bool controls_valid{false};
	bool armed{false};
	bool valid{false};
};

struct Px4MotorWrenchSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	float idle_thrust_n{0.f};
	float hover_control{0.f};
	float hover_thrust_n{0.f};
	float rotor_zero_roll_moment_n_m{0.f};
	float rotor_zero_pitch_moment_n_m{0.f};
	float rotor_zero_yaw_moment_n_m{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class Px4MotorWrenchBridge
{
public:
	explicit Px4MotorWrenchBridge(
		const Px4MotorWrenchParameters &parameters =
			Px4MotorWrenchParameters{});

	NativeThrustMomentCommand convert(
		const Px4MotorWrenchInput &input,
		Px4MotorWrenchDebug *debug = nullptr) const;

	const Px4MotorWrenchParameters &parameters() const
	{
		return _parameters;
	}

	static Px4MotorWrenchSelfTestResult runSelfTest();

private:
	Px4MotorWrenchParameters _parameters{};
};

} // namespace l1_quad
