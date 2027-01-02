# clustered-lighting Specification

## Purpose

Illuminate dense traffic and other scenes with many dynamic local lights while preserving the appearance of opaque and transparent surfaces.

## Requirements

### Requirement: Preserve local light contributions

For each shaded sample the renderer SHALL consider every admitted light that can affect it, evaluate each matching source once and preserve its material eligibility, range, beam shape, attenuation and emission. Selection SHALL impose no independent per-cluster light cap.

#### Scenario: Thousands of coincident lights

- **WHEN** 3,072 coincident sources in a 4,503-light frame overlap the same receiver
- **THEN** all contributing sources survive selection and the resulting light agrees with a full evaluation before tone mapping
- **AND** one lantern with six shadow views still contributes once

#### Scenario: Several materials occupy one pixel

- **WHEN** glass or smoke lies in front of opaque geometry and a local light reaches only the nearer layer
- **THEN** the nearer material receives the light even if the opaque surface lies outside its range
- **AND** water continues to receive only its eligible local lights at the resolved surface depth

#### Scenario: Cross a projection boundary

- **WHEN** a light crosses the near plane, an edge tile, a depth interval or the boundary between the two reversed depth ranges
- **THEN** no eligible sample loses the light or receives it twice, including after a camera rebase

### Requirement: Keep sources active through billboard transitions

The scene SHALL submit each powered light for the full draw range of its owner. Changing mesh detail or switching to a billboard SHALL preserve local intensity, position, direction and physical reach. Shadow distance SHALL affect only shadowing.

#### Scenario: A distant reflector lights the road

- **WHEN** a lit car changes to a billboard and moves beyond 192 m
- **THEN** its headlights continue illuminating the road along the vehicle heading and its tail and brake lights follow their current power
- **AND** turning the camera does not rotate the beams or allocate a traffic shadow map

#### Scenario: Draw distance changes

- **WHEN** a lit truck, launch or workshop switches from mesh to billboard
- **THEN** each active light continues to contribute once without an independent camera cutoff
- **AND** removing the owner from draw range or switching the light off removes the source

### Requirement: Scale sparse lighting work

The renderer SHALL support a reproducible 16,384-source scene at 1920 × 1080 on reference devices with sufficient advertised capacity. It SHALL skip empty groups of candidates and expose submitted, admitted and rejected counts, selection memory and work, and separate culling and shading timings where available.

#### Scenario: Add distant groups

- **WHEN** a sparse scene grows from 4,503 to 16,384 admitted sources while additional groups miss a measured receiver
- **THEN** the additional empty groups cause no individual light evaluations there
- **AND** diagnostics distinguish coarse tests from fine candidate work and identify unsupported timings

#### Scenario: Remove all local lights under clouds

- **WHEN** all local sources disappear while clouds still attenuate the active Sun or Moon
- **THEN** local contribution becomes zero and cloud shading continues using current valid data

### Requirement: Handle capacity limits deterministically

The renderer SHALL check input validity and device and memory limits before use. If valid demand exceeds available capacity, it SHALL keep a deterministic prioritized subset, report excluded sources and reasons, and recover when pressure subsides. Shadow capacity SHALL NOT limit direct light admission.

#### Scenario: An allocation cannot grow

- **WHEN** a requested light set exceeds the available buffer or dispatch capacity
- **THEN** the frame uses only complete, in-range records, with stable selection across input permutations at equal priority
- **AND** diagnostics account for every omitted light and the next smaller frame uses its full valid set

#### Scenario: A source is invalid

- **WHEN** a source has a non-finite position, invalid cone or non-positive range
- **THEN** it is rejected before culling and valid neighbours continue to illuminate the scene
