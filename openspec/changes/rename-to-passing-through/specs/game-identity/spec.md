# Spec Delta

## Purpose

Give players and tools a consistent name for Passing Through across gameplay, installation and upgrades.

## ADDED Requirements

### Requirement: Game title
The game SHALL identify itself as `Passing Through` in window titles, application metadata and game dialog captions.

#### Scenario: Change views
- **WHEN** a player launches the game and cycles through the workshop, driving, boat and free camera views
- **THEN** each window title begins with `Passing Through` and retains applicable vehicle names, controls and status text

#### Scenario: Open an editor warning
- **WHEN** the editor prompts the player to retry or cancel
- **THEN** the dialog caption reads `Passing Through`

### Requirement: Build and launch identity
The project and build target SHALL use `PassingThrough` and the game executable SHALL use the base name `Passing Through`.

#### Scenario: Launch a clean build
- **WHEN** a developer builds the game and follows the release or route preview instructions
- **THEN** the corresponding launcher and test scripts locate the renamed executable, including any documented preview version suffix
- **AND** process checks detect a running game

### Requirement: Project references
Project documentation and shipped model creator metadata SHALL use `Passing Through`. HTTP product tokens SHALL use `PassingThrough`.

#### Scenario: Inspect a distribution
- **WHEN** a reviewer checks the README, guides, bundled models and a fresh model export
- **THEN** all identify the project as `Passing Through`

#### Scenario: Contact a radio server
- **WHEN** either supported radio client sends a request
- **THEN** the user agent identifies the game as `PassingThrough/1.0`

### Requirement: Player storage
The game SHALL use `Passing Through` under the platform data and cache roots and preserve existing player data during upgrade.

#### Scenario: Upgrade an existing installation
- **WHEN** a player upgrades with existing bookmarks, downloaded editions and cached terrain
- **THEN** the player can access them offline after the upgrade
- **AND** later launches do not overwrite newer files with earlier copies

#### Scenario: Fresh installation
- **WHEN** a player first saves a bookmark or caches terrain
- **THEN** the game creates only the new project directory under the relevant root
