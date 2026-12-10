// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

// import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;

// import java.lang.classfile.instruction.NewPrimitiveArrayInstruction;

import org.wpilib.hardware.bus.CANPort;



/** Represents a swerve drive style drivetrain. */
public class Drivetrain {
  public static final double MAX_VELOCITY = SwerveConstants.kMaxVelocity;
  public static final double MAX_ANGULAR_VELOCITY = SwerveConstants.kMaxAngularVelocity;

  private final Translation2d frontLeftLocation  = new Translation2d(SwerveConstants.kFrontLeftx,  SwerveConstants.kFrontLefty);
  private final Translation2d frontRightLocation = new Translation2d(SwerveConstants.kFrontRightx, SwerveConstants.kFrontRighty);
  private final Translation2d backLeftLocation   = new Translation2d(SwerveConstants.kBackLeftx,   SwerveConstants.kBackLefty);
  private final Translation2d backRightLocation  = new Translation2d(SwerveConstants.kBackRightx,  SwerveConstants.kBackRighty);

  private final SwerveModule frontLeft = new SwerveModule("FrontLeft",
      SwerveConstants.kFrontLeftDriveMotorCanID, SwerveConstants.kFrontLeftTurningMotorCanID, SwerveConstants.kFrontLeftTurningEncoderCanID,
      SwerveConstants.kFrontLeftEncoderOffset, SwerveConstants.kFrontLeftDriveInverted);
  private final SwerveModule frontRight = new SwerveModule("FrontRight",
      SwerveConstants.kFrontRightDriveMotorCanID, SwerveConstants.kFrontRightTurningMotorCanID, SwerveConstants.kFrontRightTurningEncoderCanID,
      SwerveConstants.kFrontRightEncoderOffset, SwerveConstants.kFrontRightDriveInverted);
  private final SwerveModule backLeft = new SwerveModule("BackLeft",
      SwerveConstants.kRearLeftDriveMotorCanID, SwerveConstants.kRearLeftTurningMotorCanID, SwerveConstants.kRearLeftTurningEncoderCanID,
      SwerveConstants.kRearLeftEncoderOffset, SwerveConstants.kRearLeftDriveInverted);
  private final SwerveModule backRight = new SwerveModule("BackRight",
      SwerveConstants.kRearRightDriveMotorCanID, SwerveConstants.kRearRightTurningMotorCanID, SwerveConstants.kRearRightTurningEncoderCanID,
      SwerveConstants.kRearRightEncoderOffset, SwerveConstants.kRearRightDriveInverted);

  // private final OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);
  private final Pigeon2 imu = new Pigeon2(SwerveConstants.kPigeonCanID, new CANBus(CANPort.CAN_S0));
  
  

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

  private final SwerveDriveOdometry odometry =
      new SwerveDriveOdometry(
          kinematics,
          imu.getRotation2d(),
          new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
          });

/**
 * 
 * 
 * Hi
 * - Andrew C
 * 
 */

  public Drivetrain() {
    imu.reset();
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xVelocity Velocity of the robot in the x direction (forward).
   * @param yVelocity Velocity of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y velocities are relative to the field.
   */
  public void drive(
      double xVelocity, double yVelocity, double rot, boolean fieldRelative, double period) {
    if (SwerveConstants.kCalibrationMode) {
      stop();
      return;
    }
    var chassisVelocities = new ChassisVelocities(xVelocity, yVelocity, rot);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(imu.getRotation2d());
    }
    chassisVelocities = chassisVelocities.discretize(period);

    var velocities =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toWheelVelocities(chassisVelocities), MAX_VELOCITY);

    frontLeft.setDesiredVelocity(velocities[0]);
    frontRight.setDesiredVelocity(velocities[1]);
    backLeft.setDesiredVelocity(velocities[2]);
    backRight.setDesiredVelocity(velocities[3]);
  }

  /** Commands zero voltage to every module. */
  public void stop() {
    frontLeft.stop();
    frontRight.stop();
    backLeft.stop();
    backRight.stop();
  }

  /** Publishes every module's readings to NetworkTables under Swerve/. */
  public void publishTelemetry() {
    frontLeft.publishTelemetry();
    frontRight.publishTelemetry();
    backLeft.publishTelemetry();
    backRight.publishTelemetry();
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    odometry.update(
        imu.getRotation2d(),
        new SwerveModulePosition[] {
          frontLeft.getPosition(),
          frontRight.getPosition(),
          backLeft.getPosition(),
          backRight.getPosition()
        });
  }

  public void zeroHeading(){
    imu.reset();
  }

  
}
