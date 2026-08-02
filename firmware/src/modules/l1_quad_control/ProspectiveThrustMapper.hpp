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

#include "Px4MotorWrenchBridge.hpp"

#include <cstdint>

namespace l1_quad
{

struct ProspectiveThrustParameters
{
	float dt_s{0.004f};
	float filter_cutoff_rad_s{20.f};
	float maximum_correction_n{0.5f};
	float maximum_slew_rate_n_per_s{0.5f};
	float minimum_requested_thrust_z{-1.f};
	float maximum_requested_thrust_z{0.f};
	float normalized_thrust_margin{0.02f};
};

struct ProspectiveThrustInput
{
	float raw_correction_n{0.f};
	float baseline_thrust_n{0.f};
	float requested_thrust_z{0.f};
	bool observer_valid{false};
	bool flight_envelope_enabled{false};
	bool state_valid{false};
	bool timing_valid{false};
	bool motor_timing_valid{false};
	bool setpoint_pair_valid{false};
	bool actuator_authority_ok{false};
};

struct ProspectiveThrustOutput
{
	float raw_correction_n{0.f};
	float filtered_correction_n{0.f};
	float magnitude_limited_correction_n{0.f};
	float slew_limited_correction_n{0.f};
	float headroom_limited_correction_n{0.f};
	float current_equivalent_control{0.f};
	float target_equivalent_control{0.f};
	float proposed_thrust_z_delta{0.f};
	float proposed_thrust_z{0.f};
	float upward_headroom_n{0.f};
	float downward_headroom_n{0.f};
	float applied_correction_n{0.f};
	float applied_thrust_z_delta{0.f};
	bool parameters_valid{false};
	bool gates_valid{false};
	bool filter_initialized{false};
	bool ready{false};
	bool magnitude_limited{false};
	bool slew_limited{false};
	bool headroom_limited{false};
	bool normalized_limited{false};
	bool reset{false};
};

struct ProspectiveThrustSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	float positive_payload_delta_z{0.f};
	float negative_payload_delta_z{0.f};
	float final_positive_correction_n{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class ProspectiveThrustMapper
{
public:
	ProspectiveThrustMapper(
		const Px4MotorWrenchParameters &motor_parameters =
			Px4MotorWrenchParameters{},
		const ProspectiveThrustParameters &parameters =
			ProspectiveThrustParameters{});

	void reset();

	ProspectiveThrustOutput update(
		const ProspectiveThrustInput &input);

	const ProspectiveThrustParameters &parameters() const
	{
		return _parameters;
	}

	static ProspectiveThrustSelfTestResult runSelfTest();

private:
	bool parametersValid() const;
	float totalThrustFromControl(float control) const;
	float controlFromTotalThrust(float total_thrust_n) const;

	Px4MotorWrenchParameters _motor_parameters{};
	ProspectiveThrustParameters _parameters{};
	bool _filter_initialized{false};
	float _filtered_correction_n{0.f};
	float _slew_limited_correction_n{0.f};
};

} // namespace l1_quad
