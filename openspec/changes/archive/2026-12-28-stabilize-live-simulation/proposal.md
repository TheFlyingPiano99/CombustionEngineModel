# Proposal

## Why

Recent driving trials averaged 25–35 FPS. Players also encounter audio dropouts, a smaller window after graphics failure and unexpected exits during startup.

## What Changes

- Prioritize steady 60 FPS and real-time response over maximum simulation accuracy in live play. Adapt simulation fidelity within tested limits and report the trade-off.
- Keep audio buffers supplied throughout startup, driving and recovery. Prevent audible clicks at buffer boundaries and state changes.
- Keep the live window fullscreen at native resolution throughout Vulkan recovery. Diagnose repeated GPU failures and preserve the running session.
- Keep startup errors recoverable so the player can restart without losing the session.
- Test cold starts, restarts, sustained driving, stand operation and repeated graphics failures separately.

## Capabilities

### New Capabilities

- `fullscreen-presentation` covers display continuity, graphics recovery and failure diagnostics.

### Modified Capabilities

- `engine-runtime` covers predictive-only player engines, fault containment, frame pacing, adaptive live simulation and uninterrupted audio playback.

## Impact

Affects the Vulkan view, vehicle scheduling, workshop integration, audio consumers and regression tests. Use predictive physics for all player engines, including the launch. Keep hidden diagnostics and cold predictive restart. Use freshly synthesized exhaust whenever possible and bridge missing audio samples with lightweight replay. The separate [rollout change](../2026-12-28-qualify-predictive-engine-rollout/proposal.md) retains its own qualification criteria.
