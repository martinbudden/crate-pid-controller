# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

Releases of the form `0.1.n` do not adhere to [Semantic Versioning](https://semver.org/spec/v2.0.0.html),
that is each release may contain incompatible API changes.

Once the API has stabilized this project will adopt semantic versioning, the first release to do so will be `0.2.0`.

## [0.1.17] - 2026-12-xx

### Changed

- Updated to `vqm` `0.1.2x`.
- Updated to `signal-filters` `0.1.1x`.

### Removed

- removed `serde` and `storage` features.

## [0.1.16] - 2026-12-01

### Added

- `nalgebra` feature flag so vector PID controllers can use `vqm` or `nalgebra`.
- `GainOne` trait.

### Changed

- Updated to `vqm` `0.1.22`.
- Updated to `signal-filters` `0.1.19`.
- moved `MaxSize` trait out of `serde` into storage.

### Fixed

- fixed `with_ki` functions to set `ki_saved`.

## [0.1.15] - 2026-11-21

### Changed

- Updated to `vqm` `0.1.21`.
- Updated to `signal-filters` `0.1.18`.

## [0.1.14] - 2026-11-12

### Added

- clear integral limits and clear output saturation functions for PID and PIDSK controllers.

### Changed

- Updated to `vqm` `0.1.20`.
- Updated to `signal-filters` `0.1.17`.

## [0.1.13] - 2026-10-28

### Added

- Support for vector PID controllers

### Changed

- Updated to `vqm` `0.1.19`.
- Updated to `signal-filters` `0.1.16`.

### Removed

- Removed dependency on `FloatCore` trait.

## [0.1.12] - 2026-10-23

### Added

- Added back `PidController::setpoint_previous` and `PidController::previous()`.
- functions to set individual gains.

### Changed

- Updated to `signal-filters` `0.1.15`.
- README.md uses svg version of PIDSK equation.
- Changed `.markdownlint.json` to allow more inline HTML.

## [0.1.11] - 2026-10-03

### Added

- `PController`, pure P-controller and corresponding `PErrors` and `PGains`.
- `PdController`,  PD-controller and corresponding `PdErrors` and `PdGains`.
- `PidController`,  PID-controller and corresponding `PidErrors` and `PidGains`.

### Changed

- Renamed old `PidController` to `PidskController`.
- Renamed old `PidGains` to `PidskGains`.
- Renamed old `PidErrors` to `PidskErrors`.

### Removed

- `PidController::setpoint_previous` and `PidController::previous()`.

## [0.1.10] - 2026-10-01

### Added

- support for continuous integration.

### Changed

- split `serde` feature into `serde` and `storage`.
- updated to Rust version 1.89.
- updated to `signal-filters` `0.1.14`.

## [0.1.9] - 2026-09-05

### Added

- example in `examples` directory.

### Changed

- Updated to `signal-filters` `0.1.12`.
- Improved constructors to use `with` forms.
- Updated `README.md`
- Split `PidErrors`, `PidGains`, and `PidLimits` into separate modules.

## [0.1.8] - 2026-08-04

### Changed

- Updated to `signal-filters` `0.1.10`.

## [0.1.7] - 2026-07-04

### Added

- `deny`s to `lib.rs`.

### Changed

- Updated to `signal-filters` `0.1.9`.
- Updated documentation.

## [0.1.6] - 2026-06-08

### Changed

- Updated to `signal-filters` `0.1.8`.
- Use `FloatCore` rather than `Float` trait.
- Improved serialization.
- Default does not use `serde`.
- Main struct is now `PidController`, not `Pid` after removal of `PidController` trait.
- made `serde` an optional feature.
- improved documentation.
- `PidController` `new` function now takes single parameter: `kp`.

### Removed

- `PidController` and `UpdatePidController` traits.
- `katex-header.html`

## [0.1.5] - 2026-05-23

### Added

- `update_gains` for bumpless changing of gains.

### Changed

- Updated to `signal-filters` `0.1.6`.
- Made limits `Option` type.
- Improved anti-windup handling.
- Constructors changed to `new(gains)` and `with_limits(gains, limits)`.

### Removed

- `integral_threshold` from `PidLimits`.
- `update_spi` function.
- `update_skpi` function
- Individual accessor functions from `PidGains`.
- Individual accessor functions from `PidErrors`.

## [0.1.4] - 2026-05-14

### Changed

- Improved documentation.
- Rearranged modules.
- Consolidated numeric traits.

## [0.1.3] - 2026-05-10

### Added

- Added `set_gains` to `Pid`.
- Added serialization to `PidGains`, `PidLimits`, and `PidErrors`.

## [0.1.2] - 2026-05-06

### Changed

- Updated to `signal-filters` `0.1.3`.

## [0.1.1] - 2026-04-26

### Added

- This changelog.
- `CONTRIBUTING.md`

## [0.1.0] - 2026-04-12

Initial release.
