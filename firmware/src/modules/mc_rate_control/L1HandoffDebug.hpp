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

#include <cstddef>
#include <cstdint>

namespace l1_quad
{

constexpr std::uint16_t kHandoffDebugArrayId = 5104;
constexpr char kHandoffDebugArrayName[] = "l1handoff";
constexpr float kHandoffDebugSchemaVersion = 3.f;

enum class HandoffDebugIndex : std::size_t
{
	SchemaVersion = 0,
	RequestSchemaVersion,
	RequestReceived,
	RequestUpdated,
	Fresh,
	SequenceValid,
	SampleValid,
	Finite,
	SourceFlagsValid,
	BoundsValid,
	SignValid,
	IdentityValid,
	BaseMatch,
	LocalEligible,
	CandidateInMargin,
	Accepted,
	ApplicationEnabled,
	ApplyRequested,
	CorrectionApplied,
	Armed,
	RatesControlEnabled,
	Landed,
	MaybeLanded,
	RequestReady,
	RequestThrustOnly,
	RequestEnvelopeValid,
	RequestObserverValid,
	RequestTimingValid,
	RequestAuthorityValid,
	RequestAgeMs,
	SampleSkewMs,
	BaseError,
	CorrectionN,
	RequestedDeltaZ,
	SourceThrustZ,
	LocalThrustZ,
	SourceProposedThrustZ,
	LocalCandidateThrustZ,
	OutputThrustZ,
	AppliedDeltaZ,
	RequestMaximumCorrectionN,
	RequestMaximumSlewRateNPerS,
	RequestSequence,
	LastAcceptedSequence,
	RequestCycles,
	AcceptedCycles,
	RejectedCycles,
	LocalGateEntryEvents,
	LocalGateExitEvents,
	ReceiverResetEvents,
	ReceiverResetThisCycle,
	ResetReason,
	TiltRad,
	BodyRateNormRadS,
	ReceiverLimitedCorrectionN,
	ReceiverTargetDeltaZ,
	ReceiverAppliedCorrectionN,
	DirectApplicationCycles,
	Count
};

static_assert(
	static_cast<std::size_t>(HandoffDebugIndex::Count) == 58,
	"l1handoff schema must fill the 58-field debug_array payload");

} // namespace l1_quad
