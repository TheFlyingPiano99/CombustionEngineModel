# Design

## Context

The T4 currently forces the brake on for the entire time the crane is deployed. The two bay actions use narrow absolute buttons. The flatbed is created manually on the approach. Only the crane enumerates its eyes. The delivery loop removes loose bodies without a matching job.

## Goals / Non-Goals

Support loaded travel and free practice in each workshop session. Preserve the existing hitch angle, crane motor limits, recovery cable physics and mission save format. No extra trailer inventory or automatic cargo securing.

## Decisions

- Keep crane control and deployment separate. Z transfers control while parked. Release held inputs before driving, hold the motor brakes, keep the line and suspended mass active and preserve normal breakage. Keep refits, hitch changes and the truck recovery drum subject to the existing stow checks.
- Use two explicit labelled bay views. Seed an outward-facing trailer and three practice bodies at a clear side position when the local workshop is ready. Keep them with the workshop fleet. Reuse the physical cargo solver and distinguish practice IDs from mission IDs during cleanup, checkpointing and workshop swaps.
- Use the same 30 cm range and approximately 15° alignment check for both coupling modes. Automatically latch when the unbraked truck reverses toward a free, supported ring at up to 1 m/s. Take up the initial gap gradually to avoid jolting the load. Keep H for parked coupling and release.
- Share fitting selection and impulse application between truck and launch drums. Use local coordinates for all moving eyes. Resolve them against the current pose and use the same application point for force and moment. Preserve existing source-specific controls and vehicle towing.
- Derive each shipping stamp from the recipient of the job that owns the crate. Use the existing road sign lettering and rigid crate transform. Print the recipient, street, district and city on all four sides. Use the vehicle mesh distance limit for the trailer and crates. Existing saves already contain the address.

## Risks / Trade-offs

- Loading a workshop more than once can duplicate equipment. Keep the existing instance and retry only if placement was blocked.
- A taut line can act on a moving target during an origin change. Preserve the local anchor and test a pull with both winches.
- Unintended braking or immediate throttle on control transfer can interrupt lifting. Check parking and neutral inputs before accepting a new command.
