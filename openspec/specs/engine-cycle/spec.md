# engine-cycle Specification

## Purpose

Predict engine output from construction, fuel, operating conditions and external loads rather than reproducing a supplied performance curve.

## Requirements

### Requirement: Performance is an output
The full solver SHALL derive pressure, torque, power, fuel consumption and heat rejection from physical inputs, initial state, controls and boundary conditions. It MUST NOT read reference performance or use engine-specific output correction factors to force agreement.

#### Scenario: Blind prediction
- **WHEN** historical ratings are removed or changed without modifying a running assembly, controller settings or the test conditions
- **THEN** the same replay produces the same predictions within the declared numerical tolerance

### Requirement: Conservative hybrid gas exchange
The system SHALL couple 0D chambers and reservoirs to 1D compressible ducts, transporting mass, species, axial momentum and energy with finite wave travel time. Valves and ports SHALL account for timing, area, choking and permitted flow direction.

#### Scenario: Change a runner length
- **WHEN** a small pulse traverses a uniform stationary gas column and reflects from a closed end
- **THEN** doubling its length doubles the return time within the declared discretization tolerance under the same gas conditions

#### Scenario: Reverse the pressure difference
- **WHEN** pressure reverses across an open bidirectional valve and a separate one-way reed
- **THEN** the valve permits backflow, the reed blocks reverse transfer and neither creates mass or energy

#### Scenario: Choked passage
- **WHEN** downstream pressure falls below the critical ratio at fixed upstream stagnation conditions and effective area
- **THEN** further reductions do not increase the steady mass flow beyond numerical tolerance

### Requirement: Thermodynamic state follows the charge
The system SHALL evolve pressure and temperature using composition- and temperature-dependent gas properties, piston work, gas exchange, fuel phase change, reaction energy and wall heat transfer.

#### Scenario: Motor a sealed cylinder
- **WHEN** a nonreacting, insulated charge is compressed and expanded reversibly back to its original volume
- **THEN** pressure rises on compression and the final internal energy and net cycle work return to their initial and zero values respectively within the numerical error budget

### Requirement: Predict spark ignition
The system SHALL predict burn progression from spark timing and location, chamber geometry, mixture, dilution, gas state and turbulence rather than a universal elapsed burn time. Combustion MUST be limited by available reactants.

#### Scenario: Change the flame path
- **WHEN** a single central plug is moved toward the edge of a symmetric chamber with prescribed uniform flame speed
- **THEN** the calculated travel time to the farthest charge increases without a manual burn-duration adjustment

#### Scenario: Scavenge a two-stroke
- **WHEN** a crankcase-scavenged engine opens its transfer and exhaust ports together
- **THEN** escaped fresh charge is counted in the exhaust inventory and is unavailable for subsequent cylinder combustion

### Requirement: Predict compression ignition
The system SHALL derive diesel heat release from metered injection, evaporation, ignition delay, mixing and oxygen availability, separate from spark ignition.

#### Scenario: Cut fuel on overrun
- **WHEN** injection is cut while the driven wheels turn a diesel engine in gear
- **THEN** no new fuel is injected, residual fuel can finish reacting and the crank continues to resist motion through pumping and friction

### Requirement: Account for shaft work and losses
The system SHALL couple cylinder pressure to piston and crank motion, rotating and reciprocating inertia, bearing and ring losses, accessories, supercharging and external loads. Losses SHALL depend on relevant physical state and be accounted for once.

#### Scenario: Drive a supercharger
- **WHEN** a mechanically driven compressor raises the charge enthalpy in steady forward flow
- **THEN** its required shaft work is charged to the crank and the energy balance distinguishes gas heating from mechanical losses

### Requirement: Thermal feedback
The system SHALL exchange heat between gas, solid surfaces, lubricant, fitted cooling circuits and surroundings using geometry, material properties and operating conditions, feeding temperatures back into heat transfer and lubricant-dependent friction.

#### Scenario: Reduce cooling
- **WHEN** radiator airflow is reduced at fixed hot coolant inlet conditions and ambient temperature
- **THEN** heat rejected by the radiator decreases and the retained energy appears in the thermal state rather than disappearing
