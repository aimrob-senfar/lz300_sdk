# AMC LZ300 SDK 1.0

The source release includes the Linux C++17 serial library, a serial diagnostics
utility, automated tests, and a CMake package configuration.

## Verification on 2026-12-03

- The Release build and all three tests passed on Ubuntu 20.04 (ARM64).
  The tests cover protocol handling, a mock chassis, and serial I/O through a
  Linux pseudoterminal.
- A separate CMake project built and ran against the installed SDK.
- The serial diagnostics utility read firmware `0x060F`, control mode, software
  enable status, wheel speeds, and battery voltage from a connected LZ300.
  Hardware validation of motor enable and disable, parking release, motion, and
  stopping after command loss remains pending.
