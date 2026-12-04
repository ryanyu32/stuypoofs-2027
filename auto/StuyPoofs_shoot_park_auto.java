package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
//imports for huskylens
import com.qualcomm.hardware.dfrobot.HuskyLens;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import java.util.concurrent.TimeUnit;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "StuyPoofs_shoot_park_auto", group = "Bot")
//@Disabled
public class StuyPoofs_shoot_park_auto extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;

    private DcMotorEx leftShooter = null;
    private DcMotorEx rightShooter = null;

    private DcMotorEx leftIntake = null;
    private DcMotorEx rightIntake = null;

    private Servo leftPlowerServo = null;
    private Servo rightPlowerServo = null;
    private Servo indexerServo = null;
    
    private IMU imu = null;

    // need to update
    public final int LAUNCHER_TARGET_VELOCITY = 1550; //needs to be higher 
    public final int LAUNCHER_MIN_VELOCITY = 1500;
    public final int LAUNCHER_COAST_VELOCITY = 1400;
    public final int INDEXER_FEED_VELOCITY = 2500;
    
    //current logic is for a position; not for power
    double plowerPosition;
    // double blockerPower;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;
    

    //ran at INIT, this is just setup
    @Override
    public void runOpMode() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "eh1");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "ch1");
        leftBackDrive = hardwareMap.get(DcMotor.class, "eh0");
        rightBackDrive = hardwareMap.get(DcMotor.class, "ch0");

        leftShooter = hardwareMap.get(DcMotorEx.class, "eh2");
        rightShooter = hardwareMap.get(DcMotorEx.class, "ch2");

        leftIntake = hardwareMap.get(DcMotorEx.class, "eh3");
        rightIntake = hardwareMap.get(DcMotorEx.class, "ch3");
        
        leftPlowerServo = hardwareMap.get(Servo.class, "ehs0");
        rightPlowerServo = hardwareMap.get(Servo.class, "chs0");
        indexerServo = hardwareMap.get(Servo.class, "eh5");
        // blockerServo = hardwareMap.get(CRServo.class, "");

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
            new RevHubOrientationOnRobot(//UPDATE
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
            )
        );
        imu.initialize(parameters);
        waitForStart();
        if (isStopRequested()) return;

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftShooter.setDirection(DcMotor.Direction.FORWARD);
        rightShooter.setDirection(DcMotor.Direction.REVERSE);

        leftIntake.setDirection(DcMotor.Direction.REVERSE);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        
        leftIntake.setZeroPowerBehavior(BRAKE);
        rightIntake.setZeroPowerBehavior(BRAKE);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry.addData("Status", "Initialized");

        imu.resetYaw();
        
        //auto path
        plowerCheck();
        launch();
        driveForward(0.25);
        turnDegrees(90);
        driveForward(0.25);
        turnDegrees(-90);
        driveForward(3);
        turnDegrees(90);
        driveForward(0.25);
    }

    
    void launch() {
        leftIntake.setVelocity(INDEXER_FEED_VELOCITY);
        rightIntake.setVelocity(INDEXER_FEED_VELOCITY);

        leftShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
        rightShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
        sleep(5000);
        //if (leftShooter.getVelocity() > LAUNCHER_MIN_VELOCITY && rightShooter.getVelocity() > LAUNCHER_MIN_VELOCITY){
            indexerServo.setPosition(0.5);
        //}

        sleep(2000);
        leftIntake.setVelocity(0);
        rightIntake.setVelocity(0);
        leftShooter.setVelocity(0);
        leftShooter.setVelocity(0);
    }
        
        void plowerCheck(){
            leftPlowerServo.setPosition(0.75);
            rightPlowerServo.setPosition(0.25);
        }

        private void turnDegrees(double degrees) {
            double target = imu.getRobotYawPitchRollAngles()
                               .getYaw(AngleUnit.DEGREES) + degrees;
            double timeout = getRuntime() + 3.0;
    
            while (opModeIsActive() && getRuntime() < timeout) {
                double current = imu.getRobotYawPitchRollAngles()
                                     .getYaw(AngleUnit.DEGREES);
                double error = normalizeAngle(target - current);
    
                telemetry.addData("yaw", current);
                telemetry.addData("error", error);
                telemetry.update();
    
                if (Math.abs(error) < 3.0) break;
    
                double power = Math.max(0.12,
                    Math.min(0.35, Math.abs(error) * 0.012));//lower to see jitters
                setDrive(0, 0, Math.signum(error) * power);//negate to see jitters
            }
    
            stopDrive();
            sleep(200);
        }
    
        private void driveForward(double seconds) {
            setDrive(DRIVE_POWER, 0, 0);
            sleep((long) (seconds * 1000));
            stopDrive();
            sleep(150);
        }
    
        private double normalizeAngle(double angle) {
            while (angle > 180) angle -= 360;
            while (angle < -180) angle += 360;
            return angle;
        }
    
        private void setDrive(double forward, double strafe, double turn) {
            double leftFront  = forward + strafe + turn;
            double rightFront = forward - strafe - turn;
            double leftBack   = forward - strafe + turn;
            double rightBack  = forward + strafe - turn;
    
            double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(leftFront), Math.abs(rightFront)),
                Math.max(Math.abs(leftBack), Math.abs(rightBack))
            ));
    
            lf.setPower(leftFront / max);
            rf.setPower(rightFront / max);
            lb.setPower(leftBack / max);
            rb.setPower(rightBack / max);
        }
    
        private void stopDrive() {
            setDrive(0, 0, 0);
        }
    }
