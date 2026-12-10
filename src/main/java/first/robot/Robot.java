// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.driverstation.Gamepad;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.util.MathUtil;

public class Robot extends TimedRobot {
  private final Gamepad controllerLeft = new Gamepad(0);
  private final Gamepad controllerRight = new Gamepad(1);
  private final Drivetrain swerve = new Drivetrain();

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
  private final SlewRateLimiter xVelocityLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter yVelocityLimiter = new SlewRateLimiter(3);
  private final SlewRateLimiter rotLimiter = new SlewRateLimiter(3);

  @Override
  public void robotPeriodic() {
    swerve.updateOdometry();
    swerve.publishTelemetry();
  }

  @Override
  public void autonomousPeriodic() {
    driveWithJoystick(false);
  }

  @Override
  public void teleopPeriodic() {
    if (controllerRight.getHID().getRawButtonPressed(4)){
        swerve.zeroHeading();
    }
    driveWithJoystick(true);

  }

// Use for controllerRight & controllerLeft
  private void driveWithJoystick(boolean fieldRelative) {
    // Get the x velocity. We are inverting this because gamepads return 
    // negative values when we push forward.
    final var xVelocity =
        -xVelocityLimiter.calculate(MathUtil.applyDeadband(controllerRight.getLeftY(), 0.02))
            * Drivetrain.MAX_VELOCITY;

    // Get the y velocity or sideways/strafe velocity. We are inverting this because
    // we want a positive value when we pull to the left. Xbox controllers
    // return positive values when you pull to the right by default.
    final var yVelocity =
        -yVelocityLimiter.calculate(MathUtil.applyDeadband(controllerRight.getLeftX(), 0.02))
            * Drivetrain.MAX_VELOCITY;

    // Get the rate of angular rotation. We are inverting this because we want a
    // positive value when we pull to the left (remember, CCW is positive in
    // mathematics). Xbox controllers return positive values when you pull to
    // the right by default.
    final var rot =
        -rotLimiter.calculate(MathUtil.applyDeadband(controllerLeft.getRightX(), 0.02))
            * Drivetrain.MAX_ANGULAR_VELOCITY;

    swerve.drive(xVelocity, yVelocity, rot, fieldRelative, getPeriod());
  }
}
