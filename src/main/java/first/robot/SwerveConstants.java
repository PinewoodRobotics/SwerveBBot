package first.robot;


public class SwerveConstants {

    // Translation2d x y locations for Drivetrain.java
    public final static double kFrontLeftx = 0.381;
    public final static double kFrontLefty = 0.381;

    public final static double kFrontRightx = 0.381;
    public final static double kFrontRighty = -0.381;

    public final static double kBackLeftx = -0.381;
    public final static double kBackLefty = 0.381;

    public final static double kBackRightx = -0.381;
    public final static double kBackRighty = -0.381;

    // CAN motor IDs 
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

}
