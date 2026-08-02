# Original L1Quad and Current PX4 Implementation

## Current PX4 implementation

- Uses PX4's existing position, attitude, and rate-control stack
- Adds bounded L1 thrust and roll/pitch augmentation
- Includes independent validation and safety gates
- Forces L1 yaw authority to zero
- Has been validated in hover, payload, lifecycle, and manual-axis tests

## Original L1Quad project

- Uses a custom geometric baseline controller
- Includes complete trajectory-reference derivatives
- Includes circle and figure-eight trajectory generation
- Applies adaptive augmentation within its custom control architecture
- Evaluates tracking under multiple modeled uncertainties

## Current gap

The project has validated the low-level PX4-native adaptive integration, but has not yet reproduced the original geometric baseline controller, complete trajectory generator, or research-style trajectory comparisons.
