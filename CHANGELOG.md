# MAXSwerve Java Template Changelog

## [2027.0] - Unreleased

- Updates project for 2027 WPILib alpha (GradleRIO 2027.0.0-alpha-8, REVLib 2027.0.0-alpha-9, Java 25)
- Updates to the 2027 `org.wpilib` packages, SystemCore deploy target, `NiDsXboxController` and `Utility` mode (formerly `Test`)
- Moves `RobotContainer` creation from `robotInit()`, which no longer exists, to the `Robot` constructor
- Uses `CANPort` for the SPARK MAX CAN bus instead of an integer bus ID
- Replaces the ADIS16470 IMU with the SystemCore `OnboardIMU`
- Renames swerve module "states" and "speeds" to "velocities" to match WPILib 2027 (`SwerveModuleVelocity`, `ChassisVelocities`, `kMaxVelocityMetersPerSecond`)
- Removes encoder position and velocity conversion factors, which no longer exist in REVLib 2027; SPARK encoders now report native units (rotations and RPM), and `MAXSwerveModule` converts readings and setpoints using new constants in `ModuleConstants`
- Updates kV for the drive motor to volts per motor RPM and the turning PID wrap range to 0-1 rotation to match native units
- Drive velocity PID now operates in RPM instead of m/s, so drive P may need retuning
- Uses `apply(EncoderPreset.kREV_ThroughBoreEncoderV2)` for the absolute encoder preset
- Discretizes chassis velocities using the robot loop period and cosine-scales module velocities for smoother driving
- Removes the example trajectory-following autonomous, since `SwerveControllerCommand` and `TrajectoryGenerator` are not available in WPILib 2027; autonomous now stops the robot

## [2026.0] - 2026-01-10

- Updates project for 2026 FRC season
- Uses REV Through Bore Encoder V2 preset for the absolute encoder config
- Adds button binding to zero heading
- Updates kV (previously velocity feed forward) value for drive motor to adjust for feedforward changes from REVLib 2026
- Updates `PersistMode` and `ResetMode` imports
- Updates deprecated `setReference()` to `setSetpoint()`

## [2025.1] - 2025-01-04

- Updates project for kickoff releases
- Adds usage reporting

## [2025.0] - 2024-11-07

- Updates project for 2025 FRC season
- Uses new SPARK configuration mechanism introduced in REVLib 2025
- Removes slew rate limiter since it is no longer needed with MAXSwerve 2.0 wheels

## [2024.0] - 2024-01-08

- Updates project for 2024 FRC season

## [2023.1] - 2023-02-03

- Adds a configurable rate limiting system to prevent excessive loads from causing premature wheel failure

## [2023.0] - 2023-01-18

Initial release of MAXSwerve robot project
