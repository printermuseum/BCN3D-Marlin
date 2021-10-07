## [v0.11.3] - 2021-10-07
### Added
- Bed leveling process for piezo maschines added
- Z autocalibration process added
- X-Y autocalibration process added
- Automatic mesh bed leveling added
- Endstop/piezo pin logic added to reconfiguration overlay
- X-Y autocalibration uses G401: This gcode will search for the perfect center inside the calibration hole for each extruder, and then computes the offset between them. The process will stop when it finds a variation of less than 0.025mm or when it reaches a maximum of 15 iterations for each tool.

### Changed
- Updated Marlin version to v0.11.3.

[v0.11.3]: https://github.com/BCN3D/Marlin/releases/tag/v0.11.3
