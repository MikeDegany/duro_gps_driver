# Changelog

All notable changes to the driver will be documented in this file.

## `[Unreleased]`

### Changed

- Messages are stamped with the time of measurement instead of the time of arrival (`use_device_time`)
- Fixed `time_diff`, which was wrong by about 0.3 s or more when its nanosecond difference was negative
- Fixed IMU accelerations (m/s^2) and rotational velocity (rad/sec) bug

### Added

- More details to the documentation

## `[v.1.0.0-beta]` - 2020-12-09

### Added

- The driver can publish the most important topics.

# Releases
Visit [github.com/szenergy/duro_gps_driver/releases](https://github.com/szenergy/duro_gps_driver/releases).