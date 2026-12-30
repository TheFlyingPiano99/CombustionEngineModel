# Spec Delta

## Purpose

Deliver the simulator as verifiable desktop packages and Steam depots that preserve player data and work independently of the build machine.

## ADDED Requirements

### Requirement: Native release formats

Each release SHALL identify the edition, version, platform and architecture, provide a portable archive with a SHA-256 checksum and produce checksummed native installers when the target's packaging tools are available.

#### Scenario: Build each supported edition
- **WHEN** a maintainer builds the workshop or dashboard with the documented native prerequisites
- **THEN** Windows produces ZIP and NSIS setup packages, macOS produces ZIP, DMG and PKG packages, Debian and Ubuntu produce tar.gz and DEB packages, and Fedora produces tar.gz and RPM packages

### Requirement: Relocatable runtime contents

Each edition SHALL include the executable, required redistributable libraries, stock drawings, runtime resources, notices and installation instructions. Packages SHALL exclude development tools, test fixtures, build intermediates and personal files.

#### Scenario: Move a workshop installation
- **WHEN** the installed workshop runs from an unrelated working directory without the checkout
- **THEN** it can locate the stock engines, tagged FBX catalogue including nested plant variants, shaders, fonts, sky data, sounds and any bundled avatars

#### Scenario: Install the dashboard
- **WHEN** the dashboard is installed on a supported OpenGL system without Vulkan
- **THEN** it can load the stock engines without workshop assets, shaders or the FBX reader

### Requirement: Installation diagnostics

The executable SHALL support a windowless `--check-install` that verifies the installed resources and reports the resource, data, configuration and cache directories.

#### Scenario: Detect a broken package
- **WHEN** a required drawing is missing or a bundled FBX model cannot be decoded
- **THEN** the installation check exits unsuccessfully and identifies the affected file

### Requirement: Persistent player files

The application SHALL keep settings, default saves and cache data in platform-appropriate user directories outside the install tree. Replacing the installation SHALL preserve saved data and settings.

#### Scenario: Configure a separate cache
- **WHEN** the player sets `ENGINE_CACHE_DIR` to an absolute writable directory
- **THEN** the workshop uses that directory for its cache and leaves the settings and save locations unchanged

#### Scenario: Upgrade an installation
- **WHEN** the player replaces the program files with a new release under the same OS account
- **THEN** saved drawings, profiles and persisted settings remain available without write access to the install tree

### Requirement: Hardware compatibility and installation guidance

The release SHALL document supported architectures, graphics APIs, driver requirements, memory guidance, installation steps and known limitations for each edition. The application SHALL use a scalar CPU path when AVX is unavailable.

#### Scenario: Choose a compatible edition
- **WHEN** a player has OpenGL 3.3 support and no Vulkan driver
- **THEN** the guide identifies the dashboard as the compatible edition and describes how to start it

#### Scenario: Run on a CPU without AVX
- **WHEN** the OS or CPU lacks AVX support
- **THEN** the matching architecture build starts and runs the solver without executing AVX instructions

### Requirement: SteamPipe preparation

Release tooling SHALL prepare one loose runtime depot per target OS for a single edition and version, verify its inventory, and generate preview scripts from assigned IDs. Packaging SHALL neither require publishing credentials nor upload or set a live branch.

#### Scenario: Assemble a preview
- **WHEN** matching depots are combined with a valid AppID and distinct depot IDs
- **THEN** the default build script enables preview and maps only the selected runtime files into the Steam installation
- **AND** installers, scripts, checksums and build logs stay outside player content

#### Scenario: Reject an inconsistent build
- **WHEN** depots mix editions or versions, files differ from their inventories, or depot IDs are missing or duplicated during script generation
- **THEN** the tool rejects the build before generating scripts
