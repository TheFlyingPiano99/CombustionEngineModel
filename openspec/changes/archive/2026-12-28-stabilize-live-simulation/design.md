# Design

## Context

See [proposal](proposal.md). All six GPU losses recorded ground and far checkpoints. These locate work in flight without identifying a faulty draw. Diagnose startup errors independently from graphics failures.

## Goals / Non-Goals

Preserve fullscreen and continuous audio. In live play, protect frame pacing and input response before spending spare time on simulation accuracy. Retain the driving controls, predictive solver and physical stability limits. Keep full-fidelity qualification independent.

## Decisions

### Separate graphics resources from the live window

The [Vulkan view](../../../../src/render/vulkan_engine_view.cpp) retains the monitor-bound GLFW window outside device resource ownership. Rebuild device resources in that window. Remove stale callbacks before teardown and rebind before presentation. Keep hidden diagnostics separate and exclude them from visible frame-rate and listening evidence.

Use one bounded automatic rebuild per incident, rearming after a successful present. Stop automatic retries after two losses within 30 seconds and offer explicit retry or exit on further failure. Preserve a diagnostic path independent of Vulkan. Unlimited rebuilding can strand the player in a loop.

Record timestamps around fence waits, uploads and draws. Add finer checkpoints around terrain, near geometry and scenery. Check validation output, descriptor and buffer lifetimes, ranges and synchronization. Compare one pass at a time in diagnostic builds. Require full-detail retests after fixing a reproduced fault. A smaller window hides the symptom and violates the display contract.

Handle engine startup errors at the host boundary. Pause the affected group, fade its sound, retain diagnostics and offer a cold restart. Keep the underlying solver unchanged.

### Keep the coupled vehicle on one simulation clock

Move ownership of chassis and predictive drive advancement from presentation to one simulation worker. Queue ordered, timestamped inputs and world samples. Publish complete bounded snapshots to rendering and separate ordered audio data. Coalesce obsolete visual snapshots only. Synchronize pause, reload, recovery and shutdown at tick boundaries. A separate crank-only worker risks applying loads one tick late. Record queue depth and input-to-visible latency to catch added delay.

Profile CPU scene construction, terrain uploads, GPU passes, waits, gas integration, stand work and scheduling separately. Optimize measured hotspots and compare each change with the same replay. Preserve the existing interactive overload accounting and protected no-skip behavior. Any skipped active time fails the reference test.

### Allocate time for live play

Use the 16.67 ms frame interval at 60 FPS to track deadline misses alongside physics cost, audio queue depth and input lag. Reduce eligible background work first, then adjust interactive physics ticks and mesh resolution within tested limits. Keep coupled exchanges synchronized. Restore accuracy after sustained headroom to avoid oscillation. Record each adjustment and compare fuel, pressure and timing against full integration. Never apply the interactive policy to protected qualification.

### Keep the playback queue supplied

Synthesize the workshop, road and launch exhaust from fresh samples. Keep dynamic gas replay disabled on player engines. If the producer runs short, use lightweight audio replay only for missing samples and crossfade back to fresh data. Count bridged samples separately from starvation and device underruns. For uncontrolled engines use longer recordings and smooth loop boundaries. Audio fallback must never advance the crank, consume fuel or duplicate a simulation event.

Use the existing exhaust pump and output queue telemetry to refill before the low-water mark. Prime before starting playback, keep refill independent of rendering and bound queue growth against a declared latency limit. Preserve resampling phase across blocks. Use short gain ramps or aligned crossfades at discontinuous changes, including fault pauses. Count producer starvation separately from device underruns. Monitor minimum queued duration and output latency from first playback, including entry and recovery. Inspect captured block boundaries with a continuous test signal and listen to engine recordings to distinguish clicks from real combustion transients.

### Measure the visible application

Use the Ryzen 5 6600H and RTX 3050 Ti Laptop reference configuration. Record actual hardware, driver, native mode, power profile, build, drawings, controls and terrain fixture. Keep traffic, audio, airflow, world generation and rendering active. Compare identical T4 entry and driving and loaded stand sequences before and after. Capture starts separately, including stalls and restart latency. Apply the [live targets](specs/engine-runtime/spec.md) to each window using presented frames divided by elapsed time. Carry warm-up debt forward and sample at each boundary before catch-up. Report injected faults separately. A benchmark on different hardware is diagnostic only.

## Risks / Trade-offs

- Fullscreen recovery can encounter the same driver fault again. Test repeated losses independently of normal stability runs.
- Mean FPS can conceal pauses. Publish frame distributions and correlate outliers with CPU, GPU and simulation timings.

## Migration Plan

Land startup error handling and fullscreen recovery independently before changing scheduling. Compare the worker with synchronous replay before enabling it. Revert scheduling independently if parity fails, retaining fullscreen and fault containment. Restart a failed engine from a cold predictive assembly and clear stale audio. A failed refit keeps the previous installation intact. See the [installation design](../2026-12-28-qualify-predictive-engine-rollout/design.md).
