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

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace l1_quad
{

enum class ActivationState : uint8_t
{
	Disabled = 0,
	ArmedGrounded,
	AirborneQualification,
	PredictorInitialization,
	Shadow,
	Active,
	Frozen
};

struct ActivationParameters
{
	float airborne_qualification_s{0.5f};
	float shadow_qualification_s{0.5f};
};

struct ActivationInput
{
	bool enabled_requested{true};
	bool active_requested{false};
	bool armed{false};
	bool airborne{false};
	bool state_valid{false};
	bool timing_valid{false};
	bool actuator_authority_ok{false};
	float dt_s{0.f};
};

struct ActivationOutput
{
	ActivationState state{ActivationState::Disabled};
	bool state_changed{false};
	bool reset_predictor{false};
	bool update_predictor{false};
	bool apply_adaptive{false};
	bool adaptation_frozen{false};
	float airborne_qualified_s{0.f};
	float shadow_qualified_s{0.f};
};

class ActivationStateMachine
{
public:
	explicit ActivationStateMachine(const ActivationParameters &parameters = ActivationParameters{}) :
		_parameters(parameters)
	{
		_parameters.airborne_qualification_s = std::max(_parameters.airborne_qualification_s, 0.f);
		_parameters.shadow_qualification_s = std::max(_parameters.shadow_qualification_s, 0.f);
	}

	void reset()
	{
		_state = ActivationState::Disabled;
		_airborne_qualified_s = 0.f;
		_shadow_qualified_s = 0.f;
	}

	ActivationOutput update(const ActivationInput &input)
	{
		ActivationOutput output{};

		if (!input.enabled_requested || !input.armed) {
			_airborne_qualified_s = 0.f;
			_shadow_qualified_s = 0.f;
			transitionTo(ActivationState::Disabled, output);
			return finalize(output);
		}

		if (!input.airborne) {
			_airborne_qualified_s = 0.f;
			_shadow_qualified_s = 0.f;
			transitionTo(ActivationState::ArmedGrounded, output);
			return finalize(output);
		}

		const bool data_healthy = input.state_valid && input.timing_valid && validDt(input.dt_s);
		const bool authority_healthy = input.actuator_authority_ok;

		if (!data_healthy || !authority_healthy) {
			_airborne_qualified_s = 0.f;
			_shadow_qualified_s = 0.f;
			transitionTo(ActivationState::Frozen, output);
			output.adaptation_frozen = true;
			return finalize(output);
		}

		switch (_state) {
		case ActivationState::Disabled:
		case ActivationState::ArmedGrounded:
		case ActivationState::Frozen:
			_airborne_qualified_s = input.dt_s;
			_shadow_qualified_s = 0.f;
			transitionTo(ActivationState::AirborneQualification, output);
			break;

		case ActivationState::AirborneQualification:
			_airborne_qualified_s += input.dt_s;

			if (_airborne_qualified_s >= _parameters.airborne_qualification_s) {
				transitionTo(ActivationState::PredictorInitialization, output);
			}

			break;

		case ActivationState::PredictorInitialization:
			transitionTo(ActivationState::Shadow, output);
			_shadow_qualified_s = input.dt_s;
			output.update_predictor = true;
			break;

		case ActivationState::Shadow:
			output.update_predictor = true;
			_shadow_qualified_s += input.dt_s;

			if (input.active_requested && _shadow_qualified_s >= _parameters.shadow_qualification_s) {
				transitionTo(ActivationState::Active, output);
				output.apply_adaptive = true;
			}

			break;

		case ActivationState::Active:
			output.update_predictor = true;

			if (input.active_requested) {
				output.apply_adaptive = true;

			} else {
				transitionTo(ActivationState::Shadow, output);
				output.apply_adaptive = false;
			}

			break;
		}

		if (_state == ActivationState::PredictorInitialization) {
			output.reset_predictor = true;
			output.update_predictor = true;
			output.apply_adaptive = false;
		}

		if (_state == ActivationState::Shadow) {
			output.update_predictor = true;
			output.apply_adaptive = false;
		}

		if (_state == ActivationState::Active) {
			output.update_predictor = true;
			output.apply_adaptive = input.active_requested;
		}

		return finalize(output);
	}

	ActivationState state() const
	{
		return _state;
	}

	static const char *stateName(ActivationState state)
	{
		switch (state) {
		case ActivationState::Disabled:
			return "DISABLED";

		case ActivationState::ArmedGrounded:
			return "ARMED_GROUNDED";

		case ActivationState::AirborneQualification:
			return "AIRBORNE_QUALIFICATION";

		case ActivationState::PredictorInitialization:
			return "PREDICTOR_INITIALIZATION";

		case ActivationState::Shadow:
			return "SHADOW";

		case ActivationState::Active:
			return "ACTIVE";

		case ActivationState::Frozen:
			return "FROZEN";
		}

		return "UNKNOWN";
	}

private:
	static bool validDt(float dt_s)
	{
		return std::isfinite(dt_s) && dt_s > 0.f && dt_s <= 0.1f;
	}

	void transitionTo(ActivationState next_state, ActivationOutput &output)
	{
		if (next_state == _state) {
			return;
		}

		_state = next_state;
		output.state_changed = true;

		switch (_state) {
		case ActivationState::Disabled:
		case ActivationState::ArmedGrounded:
		case ActivationState::PredictorInitialization:
			output.reset_predictor = true;
			break;

		case ActivationState::AirborneQualification:
		case ActivationState::Shadow:
		case ActivationState::Active:
		case ActivationState::Frozen:
			break;
		}
	}

	ActivationOutput finalize(ActivationOutput output) const
	{
		output.state = _state;
		output.airborne_qualified_s = _airborne_qualified_s;
		output.shadow_qualified_s = _shadow_qualified_s;
		return output;
	}

	ActivationParameters _parameters{};
	ActivationState _state{ActivationState::Disabled};
	float _airborne_qualified_s{0.f};
	float _shadow_qualified_s{0.f};
};

} // namespace l1_quad
