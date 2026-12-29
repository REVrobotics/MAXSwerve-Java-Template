package frc.robot;

import com.revrobotics.config.EncoderPreset;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.ModuleConstants;

public final class Configs {
    public static final class MAXSwerveModule {
        public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
        public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

        static {
            // Use module constants to calculate the feed forward gain. The SPARK closed
            // loop runs in native units (RPM), so kV is volts per motor RPM.
            double nominalVoltage = 12.0;
            double drivingVelocityFeedForward = nominalVoltage / (ModuleConstants.kDrivingMotorFreeSpeedRps * 60.0);

            drivingConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(50);
            drivingConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                    // These are example gains you may need to them for your own robot!
                    // P is tuned per m/s of error, then scaled to the native units (RPM) that the SPARK uses.
                    .pid(0.04 * ModuleConstants.kDrivingEncoderVelocityFactor, 0, 0)
                    .outputRange(-1, 1)
                    .feedForward.kV(drivingVelocityFeedForward);

            turningConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(20);

            turningConfig.absoluteEncoder
                    // This applies to REV Through Bore Encoder V2 (use kREV_ThroughBoreEncoder for V1):
                    .apply(EncoderPreset.kREV_ThroughBoreEncoderV2)
                    // Invert the turning encoder, since the output shaft rotates in the opposite
                    // direction of the steering motor in the MAXSwerve Module.
                    .inverted(true);

            turningConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                    // These are example gains you may need to them for your own robot!
                    // P is tuned per radian of error, then scaled to native units (rotations).
                    .pid(1 * ModuleConstants.kTurningEncoderPositionFactor, 0, 0)
                    .outputRange(-1, 1)
                    // Enable PID wrap around for the turning motor. This will allow the PID
                    // controller to go through 0 to get to the setpoint i.e. going from 350 degrees
                    // to 10 degrees will go through 0 rather than the other direction which is a
                    // longer route. The range is in native units (rotations).
                    .positionWrappingEnabled(true)
                    .positionWrappingInputRange(0, 1);
        }
    }
}
