package first.robot;


public class SwerveConstants {

    // ---------------------------------------------------------------- SAFETY
    // CALIBRATION MODE: while true, NO motor is ever commanded, even when enabled.
    // The robot only publishes CANcoder readings to NetworkTables under "Swerve/".
    // Use it to find the offsets below, then set it to false for the first drive test.
    public final static boolean kCalibrationMode = false;

    // Kept low on purpose for first bring-up. Raise once the drivetrain behaves.
    public final static double kMaxVelocity = 1.0; // meters per second
    public final static double kMaxAngularVelocity = Math.PI * 8; // radians per second (1/4 turn per second)

    // ---------------------------------------------------------- MODULE LAYOUT
    // WPILib convention: +x is toward the robot's front, +y is toward the robot's left.
    // "Front" here is the end the CAN ID labels call front.
    public final static double kFrontLeftx = 0.381;
    public final static double kFrontLefty = 0.381;

    public final static double kFrontRightx = 0.381;
    public final static double kFrontRighty = -0.381;

    public final static double kBackLeftx = -0.381;
    public final static double kBackLefty = 0.381;

    public final static double kBackRightx = -0.381;
    public final static double kBackRighty = -0.381;

    // ------------------------------------------------------------- CAN IDs
    // CAN motor IDs (from the labels on the robot)
    public final static int kRearLeftDriveMotorCanID = 25;
    public final static int kRearLeftTurningMotorCanID = 20;
    public final static int kFrontLeftDriveMotorCanID = 10;
    public final static int kFrontLeftTurningMotorCanID = 23;
    public final static int kFrontRightDriveMotorCanID = 21;
    public final static int kFrontRightTurningMotorCanID = 22;
    public final static int kRearRightDriveMotorCanID = 12;
    public final static int kRearRightTurningMotorCanID = 13;

    // CANcoder CAN IDs
    public final static int kRearLeftTurningEncoderCanID = 2;
    public final static int kFrontLeftTurningEncoderCanID = 3;
    public final static int kRearRightTurningEncoderCanID = 5;
    public final static int kFrontRightTurningEncoderCanID = 4;

    // Pigeon CAN IDs
    public final static int kPigeonCanID = 40;
    // ------------------------------------------------------ CANCODER OFFSETS
    // Units: rotations, range [-0.5, 0.5). The code WRITES these to each CANcoder on boot
    // (with counterclockwise-positive direction), so whatever was stored on the devices
    // before is replaced and the robot always matches this file.
    //
    // 0.0 = uncalibrated. To calibrate: deploy with kCalibrationMode = true, point every
    // wheel straight toward the front with all bevel gears facing the same side, then copy
    // each module's "Swerve/<module>/suggestedOffset" value from NetworkTables into here.
    //
    // For reference only (do NOT trust blindly; the robot's "front" was the other end then,
    // and the CANcoder that is now ID 5 used to be ID 1):
    //   old 2026Rebuilt offsets, CW-positive: CANcoder1 -0.0617, CANcoder2 -0.0771,
    //   CANcoder3 -0.0976, CANcoder4 0.255
    public final static double kFrontLeftEncoderOffset = 0.100;
    public final static double kFrontRightEncoderOffset = 0.253;
    public final static double kRearLeftEncoderOffset = -0.420;
    public final static double kRearRightEncoderOffset = -0.435;

    // ------------------------------------------------------ MOTOR INVERSIONS
    // Drive: with the robot on blocks and offsets calibrated (bevels all facing the same side),
    // push the stick forward slowly; flip any wheel that spins backward.
    public final static boolean kFrontLeftDriveInverted = false;
    public final static boolean kFrontRightDriveInverted = false;
    public final static boolean kRearLeftDriveInverted = true;
    public final static boolean kRearRightDriveInverted = false;

    // Turning: the code needs positive voltage to turn the wheel counterclockwise (seen from above).
    // MK4i-style modules (150/7 steering) usually need this inverted. If a wheel spins nonstop
    // instead of settling at an angle on the first enabled test, flip this.
    public final static boolean kTurningMotorInverted = true;

}
