## [v0.11.4] - 2021-10-28
### Added
- M505 created. Does a M500 to save in EEPROM and then sends a message to the embedded for resetting the controller safely.

### Fixed
- Z Left probe offset properly saved, by not being overwritten by embedded.

### Changed
- M301 "conf:positions:probesOffsets:Z0=>" serial message removed.
- Updated Marlin version to v0.11.4.

## [v0.11.3] - 2021-10-07
### Added
- New machine variant for future improvements to be deployed.
- Relability issues fixed.
- Refactored new gCode structure in files.

### Changed
- Updated Marlin version to v0.11.3.

[v0.11.3]: https://github.com/BCN3D/Marlin/releases/tag/v0.11.3
[v0.11.4]: https://github.com/BCN3D/Marlin/releases/tag/v0.11.4
