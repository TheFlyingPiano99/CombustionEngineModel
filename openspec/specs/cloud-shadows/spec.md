# cloud-shadows Specification

## Purpose

Keep cloud shadows visible across the landscape while reducing the cost of computing how much light reaches distant surfaces.

## Requirements

### Requirement: Preserve nearby and sky detail
The renderer SHALL preserve the original sampling of visible clouds and of cloud shadow rays originating within 625 m of the camera.

#### Scenario: Approach a shaded surface
- **WHEN** a surface is 625 m or closer to the camera
- **THEN** its shadow ray uses the same sampling as the original cloud layer calculation for the same weather, position and light direction

#### Scenario: View the cloud layer directly
- **WHEN** the camera looks at a cloud layer over distant terrain
- **THEN** the visible clouds retain their original sampling regardless of the terrain's distance

### Requirement: Reduce distant shadow work progressively
The renderer SHALL reduce distant cloud shadow sampling with receiver distance and light angle while retaining cloud attenuation on terrain and billboards. It SHALL use the existing grid and rendering passes without extra shadow samples or GPU buffers.

#### Scenario: Move away from a low cloud shadow
- **GIVEN** a low cloud layer whose original shadow calculation uses eight samples
- **WHEN** the camera recedes from a shaded surface under a light with vertical direction component of at least 0.60
- **THEN** the sampling budget falls progressively to four samples by 1,375 m and two by 3,250 m
- **AND** crossing the near and far depth boundary does not disable cloud shadows

#### Scenario: Light reaches distant scenery at a shallow angle
- **GIVEN** the original cloud layer calculation uses at least four samples
- **WHEN** the vertical light direction component is positive and at most 0.38
- **THEN** camera distance alone does not reduce the shadow sampling budget below four samples

#### Scenario: Compare clear and cloudy frames
- **WHEN** the same road benchmark alternates between clear sky and 1% low cloud with no middle or high cloud
- **THEN** the difference in mean far-pass GPU time between cloudy and clear frames is smaller than with the original sampling under matched conditions

### Requirement: Skip cloud shadows in clear weather
The renderer SHALL skip cloud shadow integration when every cloud layer has zero coverage.

#### Scenario: The final cloud layer clears
- **WHEN** the last active cloud layer reaches zero coverage
- **THEN** surfaces receive full cloud transmission without tracing a cloud shadow ray or refreshing the shadow grid
