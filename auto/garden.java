package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

@Autonomous(name = "GardenShootParkAuton", group = "Bot")
public class Garden_Shoot_Park_Auton extends LinearOpMode {

    private DcMotor leftFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightFrontDrive;
    private DcMotor rightBackDrive;

    private DcMotorEx leftShooter;
    private DcMotorEx rightShooter;
    private DcMotorEx leftIntake;
    private DcMotorEx rightIntake;

    private Servo leftPlowerServo;
    private Servo rightPlowerServo;
    private Servo indexerServo;
    private CRServo blockerServo;

    // Shooter & indexer settings.
    public static final double LAUNCHER_TARGET_VELOCITY = 2000.0;
    public static final double INDEXER_FEED_VELOCITY = 1000.0;

    // Drivetrain calibration. Measure on your robot before match play.
    public static final double TICKS_PER_INCH = 50.0;
    public static final double ROTATION_TICKS_PER_DEGREE = 6.0;
    private static final double MOVE_TIMEOUT_SECONDS = 6.0;


    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Drive orientation", "Robot-oriented mecanum (no IMU)");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            return;
        }
        ElapsedTime time = new ElapsedTime();
        double elapsedSeconds = 0;
        while(opModeIsActive()){
            elapsedSeconds = time.seconds();
            telemetry.addData("time", elapsedSeconds);
            telemetry.addData("LShooter", leftShooter.getVelocity());
            telemetry.addData("RShooter", rightShooter.getVelocity());
            telemetry.update();
            

            //1a. far side shoot and park (movement under the hive)
            if(elapsedSeconds < 3){//windup
                setShooterVelocity(LAUNCHER_TARGET_VELOCITY);
            }else if(elapsedSeconds < 6){//shoot
                openIndexer();
                startIntake();
            }else if(elapsedSeconds < 7){//end shoot
                stopIntake();
                closeIndexer();
                setShooterVelocity(0);
            }else if(elapsedSeconds < 9){//strafe left; end in park zone 
                mecanumDrive(0, -1, 0, 0.5);
            }else if(elapsedSeconds < 12){
                mecanumDrive(1, 0, 0, 0.5); // move forward
            }else{
                stopDriveMotors();
            }

            /*
            //1b. far side shoot and park (strafe left first)
             }else if(elapsedSeconds > 7 && elapsedSeconds < 10){//move forward and left 
                mecanumDrive(0.5, 0.7, 0, 0.5);
            }else if(elapsedSeconds > 10 && elapsedSeconds < 12){//straight forward
                mecanumDrive(0, 1, 0, 0.5);
            }else if(elapsedSeconds > 12 && elapsedSeconds < 13){//move left into park zone
                mecanumDrive(0, 0.2, 0, 0.5);
            }

            //2. close side shoot and park 
i           if(elapsedSeconds<3){//windup
                setShooterVelocity(LAUNCHER_TARGET_VELOCITY);
            }else if(elapsedSeconds > 3 && elapsedSeconds < 6){//shoot
                openIndexer();
                startIntake();
            }else if(elapsedSeconds > 6){//end shoot
                stopIntake();
                closeIndexer();
                setShooterVelocity(0);
            }else if(elapsedSeconds > 7 && elapsedSeconds < 9){//move forward and right into the park zone
                mecanumDrive(0.4, 0.7, 0, 0.5);
            }
            */
        }
    }

    private void initializeHardware() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "eh1");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "ch1");
        leftBackDrive = hardwareMap.get(DcMotor.class, "eh0");
        rightBackDrive = hardwareMap.get(DcMotor.class, "ch0");

        leftShooter = hardwareMap.get(DcMotorEx.class, "eh2");
        rightShooter = hardwareMap.get(DcMotorEx.class, "ch2");
        leftIntake = hardwareMap.get(DcMotorEx.class, "eh3");
        rightIntake = hardwareMap.get(DcMotorEx.class, "ch3");

        leftPlowerServo = hardwareMap.get(Servo.class, "ehs0");
        rightPlowerServo = hardwareMap.get(Servo.class, "chs5");
        indexerServo = hardwareMap.get(Servo.class, "eh5");
        blockerServo = hardwareMap.get(CRServo.class, "chs0");

        // Match TeleOp motor directions.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftShooter.setDirection(DcMotor.Direction.FORWARD);
        rightShooter.setDirection(DcMotor.Direction.REVERSE);
        leftIntake.setDirection(DcMotor.Direction.REVERSE);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);
        blockerServo.setDirection(CRServo.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        leftIntake.setZeroPowerBehavior(BRAKE);
        rightIntake.setZeroPowerBehavior(BRAKE);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftIntake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightIntake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients shooterPidf = new PIDFCoefficients(35, 0, 0.5, 25);
        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPidf);
        //rightShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPidf);

        //moveIndexerOutOfWay();
        blockerServo.setPower(0.0);
    }

    public enum Direction {
        FORWARD,
        BACKWARD,
        LEFT,
        RIGHT
    }

    /**
     * Computes normalized mecanum wheel powers and applies them to all four drive motors.
     * Positive forward = forward; positive strafe = right; positive rotate = counter-clockwise/left.
     */
    public void mecanumDrive(double forward, double strafe, double rotate, double maxPowerScale) {
        double scale = Math.max(0.0, Math.min(1.0, Math.abs(maxPowerScale)));

        double lf = forward + strafe + rotate;
        double rf = forward - strafe - rotate;
        double lb = forward - strafe + rotate;
        double rb = forward + strafe - rotate;

        double maxMagnitude = Math.max(
                Math.max(Math.abs(lf), Math.abs(rf)),
                Math.max(Math.abs(lb), Math.abs(rb))
        );

        if (maxMagnitude > 1.0) {
            lf /= maxMagnitude;
            rf /= maxMagnitude;
            lb /= maxMagnitude;
            rb /= maxMagnitude;
        }

        leftFrontDrive.setPower(lf * scale);
        rightFrontDrive.setPower(rf * scale);
        leftBackDrive.setPower(lb * scale);
        rightBackDrive.setPower(rb * scale);
    }

    /** Ensures the shot indexer is rotated clear of the shooting path. */
    public void openIndexer() {
        indexerServo.setPosition(0);
    }

    /** Moves the shot indexer into position to feed a game piece into the shooter. */
    public void closeIndexer() {
        indexerServo.setPosition(0.5);
    }


    private void setShooterVelocity(double velocity) {
        leftShooter.setVelocity(velocity);
        rightShooter.setPower(leftShooter.getPower());
    }

    public void startIntake() {
        leftIntake.setVelocity(INDEXER_FEED_VELOCITY);
        rightIntake.setVelocity(INDEXER_FEED_VELOCITY);
    }

    public void stopIntake() {
        leftIntake.setVelocity(0.0);
        rightIntake.setVelocity(0.0);
    }

    public void raiseFlowerPlower() {
        leftPlowerServo.setPosition(0.78);
        rightPlowerServo.setPosition(0.32);
    }

    public void lowerFlowerPlower() {
        leftPlowerServo.setPosition(0.30);
        rightPlowerServo.setPosition(0.80);
    }


    private void stopDriveMotors() {
        leftFrontDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);
    }
}
