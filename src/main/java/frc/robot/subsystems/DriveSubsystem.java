// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  // Create MAXSwerveModules
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftBusId,
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightBusId,
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftBusId,
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      DriveConstants.kRearRightBusId,
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kBackRightChassisAngularOffset);

  // The gyro sensor
  private final OnboardIMU m_gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

  // Odometry class for tracking robot pose
  SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      m_gyro.getRotation2d(),
      new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
      });

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {
    m_gyro.resetYaw();

    // Usage reporting for MAXSwerve template
    HAL.reportUsage("RobotDrive", "REV_MaxSwerve");
  }

  @Override
  public void periodic() {
    // Update the odometry in the periodic block
    m_odometry.update(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        });
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPose();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        },
        pose);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xVelocity     Velocity of the robot in the x direction (forward).
   * @param yVelocity     Velocity of the robot in the y direction (sideways).
   * @param rot           Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y velocities are relative to the
   *                      field.
   * @param period        The duration of the timestep the velocities should be applied
   *                      for, in seconds.
   */
  public void drive(double xVelocity, double yVelocity, double rot, boolean fieldRelative, double period) {
    // Convert the commanded velocities into the correct units for the drivetrain
    double xVelocityDelivered = xVelocity * DriveConstants.kMaxVelocityMetersPerSecond;
    double yVelocityDelivered = yVelocity * DriveConstants.kMaxVelocityMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularVelocity;

    var chassisVelocities = new ChassisVelocities(xVelocityDelivered, yVelocityDelivered, rotDelivered);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(m_gyro.getRotation2d());
    }
    chassisVelocities = chassisVelocities.discretize(period);

    var swerveModuleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(
        DriveConstants.kDriveKinematics.toWheelVelocities(chassisVelocities),
        DriveConstants.kMaxVelocityMetersPerSecond);
    m_frontLeft.setDesiredVelocity(swerveModuleVelocities[0]);
    m_frontRight.setDesiredVelocity(swerveModuleVelocities[1]);
    m_rearLeft.setDesiredVelocity(swerveModuleVelocities[2]);
    m_rearRight.setDesiredVelocity(swerveModuleVelocities[3]);
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredVelocity(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the swerve module velocities.
   *
   * @param desiredVelocities The desired SwerveModule velocities.
   */
  public void setModuleVelocities(SwerveModuleVelocity[] desiredVelocities) {
    var velocities = SwerveDriveKinematics.desaturateWheelVelocities(
        desiredVelocities, DriveConstants.kMaxVelocityMetersPerSecond);
    m_frontLeft.setDesiredVelocity(velocities[0]);
    m_frontRight.setDesiredVelocity(velocities[1]);
    m_rearLeft.setDesiredVelocity(velocities[2]);
    m_rearRight.setDesiredVelocity(velocities[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    m_gyro.resetYaw();
  }

  /**
   * Returns the heading of the robot.
   *
   * @return the robot's heading in degrees, from -180 to 180
   */
  public double getHeading() {
    return m_gyro.getRotation2d().getDegrees();
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return The turn rate of the robot, in degrees per second
   */
  public double getTurnRate() {
    return UnitConversions.radiansToDegrees(m_gyro.getGyroRateZ()) * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }
}
