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

enum class L1MomentResetReason : std::uint8_t
{
	None = 0,
	LocalGateLost,
	RequestRejected,
	CandidateOutOfMargin
};

struct L1MomentHandoffParameters
{
	std::uint8_t schema_version{2};
	std::uint64_t maximum_age_us{20000};
	std::uint64_t maximum_sample_skew_us{12000};
	float maximum_base_error{0.05f};
	float maximum_raw_roll_pitch_moment_n_m{1.f};
	float maximum_raw_yaw_moment_n_m{0.25f};
	float maximum_transport_roll_pitch_correction_n_m{0.0205f};
	float maximum_transport_yaw_correction_n_m{0.0055f};
	float maximum_baseline_moment_n_m{1.f};
	float maximum_candidate_moment_n_m{1.05f};
	float maximum_absolute_input_torque_setpoint{1.001f};
	float maximum_absolute_output_torque_setpoint{1.f};
	float maximum_tilt_rad{0.174532925f};
	float maximum_body_rate_rad_s{1.f};
	float maximum_dt_s{0.02f};

	bool application_enabled{true};
	float maximum_applied_roll_pitch_moment_n_m{0.00025f};
	float maximum_applied_slew_rate_n_m_per_s{0.00025f};
	float maximum_applied_normalized_torque{0.00008f};

	// Calibrated from the validated four-direction x500 SITL ULog.
	// The intercept is intentionally omitted: zero N*m must map to zero.
	float normalized_roll_from_roll_n_m{0.289309867f};
	float normalized_roll_from_pitch_n_m{0.001824125f};
	float normalized_pitch_from_roll_n_m{-0.001275864f};
	float normalized_pitch_from_pitch_n_m{0.174125476f};
};

struct L1MomentHandoffRequest
{
	std::uint64_t timestamp{0};
	std::uint64_t timestamp_sample{0};
	std::uint32_t sequence{0};
	std::uint8_t schema_version{0};
	std::uint8_t activation_state{0};
	bool ready{false};
	bool shadow_only{true};
	bool apply_requested{false};
	bool flight_envelope_valid{false};
	bool observer_valid{false};
	bool timing_valid{false};
	bool authority_valid{false};
	bool body_frame_frd{false};
	bool units_n_m{false};
	float raw_correction_moment_n_m[3]{};
	float correction_moment_n_m[3]{};
	float baseline_moment_n_m[3]{};
	float proposed_moment_n_m[3]{};
	float source_torque_setpoint[3]{};
	float maximum_roll_pitch_correction_n_m{0.f};
	float maximum_yaw_correction_n_m{0.f};
};

struct L1MomentHandoffInput
{
	std::uint64_t now{0};
	std::uint64_t local_timestamp_sample{0};
	float local_torque_setpoint[3]{};
	float dt_s{0.f};
	float tilt_rad{0.f};
	float body_rate_norm_rad_s{0.f};
	bool request_updated{false};
	bool armed{false};
	bool rates_control_enabled{false};
	bool rotary_wing{false};
	bool landed{true};
	bool maybe_landed{true};
	bool attitude_valid{false};
	L1MomentHandoffRequest request{};
};

struct L1MomentHandoffOutput
{
	bool request_received{false};
	bool request_updated{false};
	bool fresh{false};
	bool sequence_valid{false};
	bool sample_valid{false};
	bool finite{false};
	bool source_flags_valid{false};
	bool bounds_valid{false};
	bool clamp_identity_valid{false};
	bool proposal_identity_valid{false};
	bool base_match{false};
	bool attitude_valid{false};
	bool tilt_valid{false};
	bool body_rate_valid{false};
	bool dt_valid{false};
	bool local_eligible{false};
	bool accepted{false};
	bool candidate_in_margin{false};
	bool application_enabled{false};
	bool apply_requested{false};
	bool correction_applied{false};
	bool application_slew_limited{false};
	bool receiver_reset{false};
	L1MomentResetReason reset_reason{L1MomentResetReason::None};
	float request_age_ms{0.f};
	float sample_skew_ms{0.f};
	float base_error{0.f};
	float tilt_rad{0.f};
	float body_rate_norm_rad_s{0.f};
	float receiver_target_moment_n_m[3]{};
	float receiver_applied_moment_n_m[3]{};
	float normalized_torque_correction[3]{};
	float output_torque_setpoint[3]{};
	float output_error{0.f};
};

struct L1MomentHandoffSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class L1MomentHandoff
{
public:
	explicit L1MomentHandoff(
		const L1MomentHandoffParameters &parameters =
			L1MomentHandoffParameters{});

	void reset();

	L1MomentHandoffOutput update(
		const L1MomentHandoffInput &input);

	const L1MomentHandoffParameters &parameters() const
	{
		return _parameters;
	}

	std::uint32_t lastAcceptedSequence() const
	{
		return _last_accepted_sequence;
	}

	std::uint64_t requestCycles() const
	{
		return _request_cycles;
	}

	std::uint64_t acceptedCycles() const
	{
		return _accepted_cycles;
	}

	std::uint64_t rejectedCycles() const
	{
		return _rejected_cycles;
	}

	std::uint64_t staleCycles() const
	{
		return _stale_cycles;
	}

	std::uint64_t sequenceRejectCycles() const
	{
		return _sequence_reject_cycles;
	}

	std::uint64_t sampleRejectCycles() const
	{
		return _sample_reject_cycles;
	}

	std::uint64_t baseMismatchCycles() const
	{
		return _base_mismatch_cycles;
	}

	std::uint64_t validationRejectCycles() const
	{
		return _validation_reject_cycles;
	}

	std::uint64_t directApplicationCycles() const
	{
		return _direct_application_cycles;
	}

	std::uint64_t receiverResetEvents() const
	{
		return _receiver_reset_events;
	}

	std::uint64_t marginRejectCycles() const
	{
		return _margin_reject_cycles;
	}

	std::uint64_t slewLimitedCycles() const
	{
		return _slew_limited_cycles;
	}

	static L1MomentHandoffSelfTestResult runSelfTest();

private:
	bool parametersValid() const;
	static std::uint64_t absoluteDifference(
		std::uint64_t first,
		std::uint64_t second);
	void resetApplication(
		L1MomentResetReason reason,
		L1MomentHandoffOutput &output);

	L1MomentHandoffParameters _parameters{};
	bool _local_eligible{false};
	bool _have_sequence{false};
	bool _application_active{false};
	std::uint32_t _last_sequence{0};
	std::uint64_t _last_request_timestamp{0};
	std::uint32_t _last_accepted_sequence{0};
	float _applied_moment_n_m[3]{};
	std::uint64_t _request_cycles{0};
	std::uint64_t _accepted_cycles{0};
	std::uint64_t _rejected_cycles{0};
	std::uint64_t _stale_cycles{0};
	std::uint64_t _sequence_reject_cycles{0};
	std::uint64_t _sample_reject_cycles{0};
	std::uint64_t _base_mismatch_cycles{0};
	std::uint64_t _validation_reject_cycles{0};
	std::uint64_t _direct_application_cycles{0};
	std::uint64_t _receiver_reset_events{0};
	std::uint64_t _margin_reject_cycles{0};
	std::uint64_t _slew_limited_cycles{0};
};

} // namespace l1_quad
