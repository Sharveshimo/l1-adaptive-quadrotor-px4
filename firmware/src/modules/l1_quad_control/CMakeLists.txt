############################################################################
#
#   Copyright (c) 2026 L1 Quadrotor Project Contributors.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
#
############################################################################

px4_add_module(
	MODULE modules__l1_quad_control
	MAIN l1_quad_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		GeometricController.cpp
		GeometricController.hpp
		L1Activation.hpp
		L1Adaptive.cpp
		L1Adaptive.hpp
		L1ComparisonDebug.hpp
		L1ProspectiveDebug.hpp
		L1FlightEnvelope.cpp
		L1FlightEnvelope.hpp
		L1QuadControl.cpp
		L1QuadControl.hpp
		L1ShadowDebug.hpp
		LiveShadow.cpp
		LiveShadow.hpp
		Px4MotorWrenchBridge.cpp
		Px4MotorWrenchBridge.hpp
		ProspectiveThrustMapper.cpp
		ProspectiveThrustMapper.hpp
	DEPENDS
		px4_work_queue
)
