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

enum class L1ThrustHandoffResetReason : std::uint8_t
{
	None = 0,
	LocalEligibilityLost = 1,
	ApplicationGateLost = 2,
};

struct L1ThrustHandoffParameters
{
	std::uint8_t schema_version{1};
	std::uint64_t maximum_age_us{20000};
	std::uint64_t maximum_sample_skew_us{12000};
	float maximum_base_error{0.03f};
	float maximum_correction_n{0.5005f};
	float maximum_absolute_delta_z{0.02f};
	float minimum_candidate_thrust_z{-0.98f};
	float maximum_candidate_thrust_z{-0.02f};
	float maximum_tilt_rad{0.174532925f};
	float maximum_body_rate_rad_s{1.f};
	float maximum_applied_correction_n{0.05f};
	float maximum_applied_slew_rate_n_per_s{0.05f};
	float maximum_applied_absolute_delta_z{0.002f};
	bool application_enabled{false};
};

struct L1ThrustHandoffRequest
{
	std::uint64_t timestamp{0};
	std::uint64_t timestamp_sample{0};
	std::uint32_t sequence{0};
	std::uint8_t schema_version{0};
	std::uint8_t activation_state{0};
	bool ready{false};
	bool thrust_only{false};
	bool apply_requested{false};
	bool flight_envelope_valid{false};
	bool observer_valid{false};
	bool timing_valid{false};
	bool authority_valid{false};
	float correction_n{0.f};
	float thrust_z_delta{0.f};
	float source_thrust_z{0.f};
	float proposed_thrust_z{0.f};
	float maximum_correction_n{0.f};
	float maximum_slew_rate_n_per_s{0.f};
};

struct L1ThrustHandoffInput
{
	std::uint64_t now{0};
	std::uint64_t local_timestamp_sample{0};
	float local_thrust_z{0.f};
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
	L1ThrustHandoffRequest request{};
};

struct L1ThrustHandoffOutput
{
	bool request_received{false};
	bool request_updated{false};
	bool fresh{false};
	bool sequence_valid{false};
	bool sample_valid{false};
	bool finite{false};
	bool source_flags_valid{false};
	bool bounds_valid{false};
	bool sign_valid{false};
	bool identity_valid{false};
	bool base_match{false};
	bool attitude_valid{false};
	bool tilt_valid{false};
	bool body_rate_valid{false};
	bool local_eligible{false};
	bool local_gate_entered{false};
	bool local_gate_lost{false};
	bool receiver_reset{false};
	L1ThrustHandoffResetReason reset_reason{
		L1ThrustHandoffResetReason::None};
	bool candidate_in_margin{false};
	bool accepted{false};
	bool application_enabled{false};
	bool apply_requested{false};
	bool correction_applied{false};
	bool application_slew_limited{false};
	float request_age_ms{0.f};
	float sample_skew_ms{0.f};
	float base_error{0.f};
	float tilt_rad{0.f};
	float body_rate_norm_rad_s{0.f};
	float receiver_limited_correction_n{0.f};
	float receiver_target_delta_z{0.f};
	float receiver_applied_correction_n{0.f};
	float candidate_thrust_z{0.f};
	float output_thrust_z{0.f};
	float applied_delta_z{0.f};
};

struct L1ThrustHandoffSelfTestResult
{
	bool passed{false};
	float maximum_error{0.f};
	std::uint32_t checks{0};
	std::uint32_t failures{0};
};

class L1ThrustHandoff
{
public:
	explicit L1ThrustHandoff(
		const L1ThrustHandoffParameters &parameters =
			L1ThrustHandoffParameters{});

	void reset();

	L1ThrustHandoffOutput update(
		const L1ThrustHandoffInput &input);

	const L1ThrustHandoffParameters &parameters() const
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

	std::uint64_t finiteRejectCycles() const
	{
		return _finite_reject_cycles;
	}

	std::uint64_t sourceFlagRejectCycles() const
	{
		return _source_flag_reject_cycles;
	}

	std::uint64_t boundsRejectCycles() const
	{
		return _bounds_reject_cycles;
	}

	std::uint64_t identityRejectCycles() const
	{
		return _identity_reject_cycles;
	}

	std::uint64_t localEligibilityRejectCycles() const
	{
		return _local_eligibility_reject_cycles;
	}

	std::uint64_t candidateMarginRejectCycles() const
	{
		return _candidate_margin_reject_cycles;
	}

	std::uint64_t localGateEntryEvents() const
	{
		return _local_gate_entry_events;
	}

	std::uint64_t localGateExitEvents() const
	{
		return _local_gate_exit_events;
	}

	std::uint64_t localGateResetEvents() const
	{
		return _local_gate_reset_events;
	}

	std::uint64_t receiverResetEvents() const
	{
		return _receiver_reset_events;
	}

	L1ThrustHandoffResetReason lastResetReason() const
	{
		return _last_reset_reason;
	}

	std::uint64_t directApplicationCycles() const
	{
		return _direct_application_cycles;
	}

	static L1ThrustHandoffSelfTestResult runSelfTest();

private:
	void resetAcceptanceState();
	void resetApplicationState();
	void recordReceiverReset(
		L1ThrustHandoffResetReason reason,
		L1ThrustHandoffOutput &output);
	bool parametersValid() const;
	static std::uint64_t absoluteDifference(
		std::uint64_t first,
		std::uint64_t second);

	L1ThrustHandoffParameters _parameters{};
	bool _local_eligible{false};
	bool _have_sequence{false};
	bool _application_engaged{false};
	std::uint32_t _last_sequence{0};
	std::uint64_t _last_request_timestamp{0};
	std::uint32_t _last_accepted_sequence{0};
	float _applied_correction_n{0.f};
	float _delta_per_newton{0.f};

	std::uint64_t _request_cycles{0};
	std::uint64_t _accepted_cycles{0};
	std::uint64_t _rejected_cycles{0};
	std::uint64_t _stale_cycles{0};
	std::uint64_t _sequence_reject_cycles{0};
	std::uint64_t _sample_reject_cycles{0};
	std::uint64_t _base_mismatch_cycles{0};
	std::uint64_t _finite_reject_cycles{0};
	std::uint64_t _source_flag_reject_cycles{0};
	std::uint64_t _bounds_reject_cycles{0};
	std::uint64_t _identity_reject_cycles{0};
	std::uint64_t _local_eligibility_reject_cycles{0};
	std::uint64_t _candidate_margin_reject_cycles{0};
	std::uint64_t _local_gate_entry_events{0};
	std::uint64_t _local_gate_exit_events{0};
	std::uint64_t _local_gate_reset_events{0};
	std::uint64_t _receiver_reset_events{0};
	L1ThrustHandoffResetReason _last_reset_reason{
		L1ThrustHandoffResetReason::None};
	std::uint64_t _direct_application_cycles{0};
};

} // namespace l1_quad
