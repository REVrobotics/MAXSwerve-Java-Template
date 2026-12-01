// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;

import frc.robot.Configs;
import frc.robot.Constants.ModuleConstants;

public class MAXSwerveModule {
  private final SparkMax m_drivingSpark;
  private final SparkMax m_turningSpark;

  private final RelativeEncoder m_drivingEncoder;
  private final AbsoluteEncoder m_turningEncoder;

  private final SparkClosedLoopController m_drivingClosedLoopController;
  private final SparkClosedLoopController m_turningClosedLoopController;

  private double m_chassisAngularOffset = 0;
  private SwerveModuleVelocity m_desiredVelocity = new SwerveModuleVelocity(0.0, new Rotation2d());

  /**
   * Constructs a MAXSwerveModule and configures the driving and turning motor,
   * encoder, and PID controller. This configuration is specific to the REV
   * MAXSwerve Module built with NEOs, SPARKS MAX, and a Through Bore
   * Encoder.
   */
  public MAXSwerveModule(CANPort busCANId, int drivingCANId, int turningCANId, double chassisAngularOffset) {
    m_drivingSpark = new SparkMax(busCANId, drivingCANId, MotorType.kBrushless);
    m_turningSpark = new SparkMax(busCANId, turningCANId, MotorType.kBrushless);

    m_drivingEncoder = m_drivingSpark.getEncoder();
    m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

    m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
    m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

    // Apply the respective configurations to the SPARKS. Reset parameters before
    // applying the configuration to bring the SPARK to a known good state. Persist
    // the settings to the SPARK to avoid losing them on a power cycle.
    m_drivingSpark.configure(Configs.MAXSwerveModule.drivingConfig, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    m_turningSpark.configure(Configs.MAXSwerveModule.turningConfig, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    m_chassisAngularOffset = chassisAngularOffset;
    m_desiredVelocity.angle = Rotation2d.fromRadians(getTurningAngle());
    m_drivingEncoder.setPosition(0);
  }

  /**
   * Returns the turning encoder angle in radians, without the chassis offset.
   */
  private double getTurningAngle() {
    return m_turningEncoder.getPosition().get() * ModuleConstants.kTurningEncoderPositionFactor;
  }

  /**
   * Returns the current velocity of the module.
   *
   * @return The current velocity of the module.
   */
  public SwerveModuleVelocity getVelocity() {
    // Apply chassis angular offset to the encoder position to get the position
    // relative to the chassis.
    return new SwerveModuleVelocity(
        m_drivingEncoder.getVelocity().get() * ModuleConstants.kDrivingEncoderVelocityFactor,
        Rotation2d.fromRadians(getTurningAngle() - m_chassisAngularOffset));
  }

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  public SwerveModulePosition getPosition() {
    // Apply chassis angular offset to the encoder position to get the position
    // relative to the chassis.
    return new SwerveModulePosition(
        m_drivingEncoder.getPosition().get() * ModuleConstants.kDrivingEncoderPositionFactor,
        Rotation2d.fromRadians(getTurningAngle() - m_chassisAngularOffset));
  }

  /**
   * Sets the desired velocity for the module.
   *
   * @param desiredVelocity Desired velocity with velocity and angle.
   */
  public void setDesiredVelocity(SwerveModuleVelocity desiredVelocity) {
    // Apply chassis angular offset to the desired velocity.
    SwerveModuleVelocity correctedDesiredVelocity = new SwerveModuleVelocity(
        desiredVelocity.velocity,
        desiredVelocity.angle.plus(Rotation2d.fromRadians(m_chassisAngularOffset)));

    Rotation2d encoderRotation = Rotation2d.fromRadians(getTurningAngle());

    // Optimize the desired velocity to avoid spinning further than 90 degrees, then scale velocity
    // by cosine of angle error. This scales down movement perpendicular to the desired direction of
    // travel that can occur when modules change directions. This results in smoother driving.
    SwerveModuleVelocity velocity =
        correctedDesiredVelocity.optimize(encoderRotation).cosineScale(encoderRotation);

    // Command driving and turning SPARKS towards their respective setpoints. The SPARK closed
    // loop runs in native units (RPM and rotations).
    m_drivingClosedLoopController.setSetpoint(
        velocity.velocity / ModuleConstants.kDrivingEncoderVelocityFactor, ControlType.kVelocity);
    m_turningClosedLoopController.setSetpoint(
        velocity.angle.getRadians() / ModuleConstants.kTurningEncoderPositionFactor,
        ControlType.kPosition);

    m_desiredVelocity = desiredVelocity;
  }

  /** Zeroes all the SwerveModule encoders. */
  public void resetEncoders() {
    m_drivingEncoder.setPosition(0);
  }
}
