# fullscreen-presentation Specification

## Purpose

Keep the live simulator on the player's display at its native resolution while graphics resources are rebuilt.

## Requirements

### Requirement: Preserve fullscreen throughout recovery
The live application SHALL remain fullscreen at native resolution on the same available monitor from launch through engine changes and graphics recovery. It MUST never open a smaller or windowed fallback.

#### Scenario: Recover twice while driving
- **WHEN** a recoverable graphics device loss occurs during cranking and another occurs while driving in the same session
- **THEN** each recovery resumes fullscreen presentation without any intermediate windowed or reduced-size display
- **AND** vehicle state, camera, selected solver and controls persist without repeating a simulation interval

#### Scenario: Start on the workshop stand
- **WHEN** the player loads, starts and stops an engine on the stand
- **THEN** the live display retains its fullscreen mode and native dimensions throughout

#### Scenario: Run hidden diagnostics
- **WHEN** an automated benchmark requests a hidden surface
- **THEN** it remains hidden throughout the run

### Requirement: Contain graphics failures
The application SHALL bound automatic recovery attempts and record the time, device, operation, frame, engine speed and available rendering checkpoints for each loss.

#### Scenario: Graphics remain unavailable
- **WHEN** the graphics device cannot be restored within the retry budget
- **THEN** simulation pauses safely and the player receives a diagnostic with a retry or clean exit option
- **AND** the application avoids an endless restart loop and never switches to a smaller simulation window
