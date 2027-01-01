## Purpose

Turn online station records into usable railway stops and run automatic services against the simulator clock.

## ADDED Requirements

### Requirement: Discover stations during play
The simulator SHALL fetch georeferenced station, halt and platform data for newly relevant districts during play without pausing simulation. It SHALL honor provider limits and attribution, merge duplicates, retain valid cached data on failure and support offline operation.

#### Scenario: An online district arrives
- **WHEN** adjacent requests return overlapping records for one station and its platforms
- **THEN** a single station with stable identity becomes available during the run, with its platform records and source attribution retained

#### Scenario: The provider is unavailable
- **WHEN** a request times out, is throttled or returns invalid data
- **THEN** valid cached stops and current services remain usable, retries are bounded and uncached stops remain pending
- **AND** the packaged demonstration remains runnable offline

### Requirement: Track-aligned station sites
The simulator SHALL match each stop to a compatible rail path at the correct level, fit platforms along its curvature and grade, display the station name legibly and place a period station building clear of trains, turnouts and road traffic. Ambiguous or unsafe matches SHALL remain unresolved.

#### Scenario: A curved station under an overpass
- **WHEN** a named platform lies beside a curved railway below another route
- **THEN** its edge follows the lower track with vehicle clearance throughout and its signs show the same name as the timetable, including accented characters

#### Scenario: A station lies between two incompatible lines
- **WHEN** there is insufficient evidence to select a track or fit a platform safely
- **THEN** the service reports the unresolved stop without inventing a track connection or placing a platform across live rails

### Requirement: Preconfigured automatic timetable
The simulator SHALL supply a runnable service with an ordered train, named stations, scheduled departures, minimum dwell times and an explicit terminal action. Trains SHALL start, brake to designated platform markers, wait and continue autonomously on the simulation clock, honoring dispatch constraints even when late.

#### Scenario: A complete trip
- **WHEN** a configured service runs from origin through an intermediate stop to its terminus
- **THEN** it departs no earlier than scheduled, stops within one metre of each marker under nominal conditions, observes dwell and performs the configured return or termination without player input

#### Scenario: A late train crosses midnight
- **WHEN** a service is delayed by a locked path past midnight or the clock is edited
- **THEN** no departure is duplicated, no required stop or minimum dwell is skipped and the train continues under physical speed and braking limits

#### Scenario: A timetable binds to streamed stations
- **WHEN** all configured stops can be matched to connected, usable tracks and a safe starting berth is available
- **THEN** the service can run using the discovered stations without restarting or editing the world
- **AND** a later station refresh cannot relocate a train already at a stop
