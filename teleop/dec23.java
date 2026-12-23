package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import java.io.Serializable;
import java.lang.Comparable;
//imports for huskylens
import com.qualcomm.hardware.dfrobot.HuskyLens;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import java.util.concurrent.TimeUnit;
import android.os.SystemClock;


@TeleOp(name = "srcv0", group = "Bot")
//@Disabled
public class srcv0 extends OpMode {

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

    private CRServo blockerServo = null;

    private IMU imu = null;

    // need to update
    public final int LAUNCHER_TARGET_VELOCITY = 1925;
    public int LAUNCHER_MIN_VELOCITY = 1320;
    //TEST LAUNCH MIN VELOCITY (1900, 1225)
    public final int LAUNCHER_COAST_VELOCITY = 1100;
    public final int INDEXER_FEED_VELOCITY = 2000;
    private boolean shooterStatus = true;

    double plowerPosition;
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;
    boolean blockerStatus = false;


    //ran at INIT, this is just setup
    @Override
    public void init() {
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

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(//UPDATE
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(parameters);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftShooter.setDirection(DcMotor.Direction.FORWARD);
        rightShooter.setDirection(DcMotor.Direction.REVERSE);

        leftIntake.setDirection(DcMotor.Direction.REVERSE);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);

        blockerServo.setDirection(CRServo.Direction.FORWARD);

        //behaviors
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        leftIntake.setZeroPowerBehavior(BRAKE);
        rightIntake.setZeroPowerBehavior(BRAKE);

        //PID config, don't know if necessary
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized");
        imu.resetYaw();
    }

    //Code to run REPEATEDLY after the driver hits INIT, but before they hit START
    @Override
    public void init_loop() {
    }

    //Code to run ONCE when the driver hits START
    @Override
    public void start() {
        imu.resetYaw();
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        //intake is the butt
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        //orient intake towards you and reset
        if(gamepad1.cross){
            imu.resetYaw();
        }

        fieldDrive(forward, strafe, rotate);
        intake();
        launch(shooterStatus);
        plowerCheck();
        blockerCheck();
        shooterSpinUp();
        shooterOff();

        telemetry.addData("shooterL", leftShooter.getVelocity());
        telemetry.addData("shooterR", rightShooter.getVelocity());
        telemetry.addData("left Intake", leftIntake.getVelocity());
        telemetry.addData("right Intake", rightIntake.getVelocity());

        telemetry.addData("right pos", rightPlowerServo.getPosition());
        telemetry.addData("left pos", leftPlowerServo.getPosition());

        // telemetry.addData("imu orient", imu.getRobotOrientation(AxesReference INTRINSIC, AxesOrder XYZ, AngleUnit DEGREES));
        telemetry.addData("imu orient", imu.getRobotYawPitchRollAngles());
        telemetry.addData("blocker power", blockerServo.getPower());
        telemetry.addData("target", LAUNCHER_MIN_VELOCITY);
        telemetry.addData("shooter", shooterStatus);
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // keep mecanumDrive as this will call it after converting numbers
    // call this as main driving function
    void fieldDrive(double forward, double right, double rotate) {
        // convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta - imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        // polar back to rectangular
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        mecanumDrive(newForward, newRight, rotate);
    }

    void intake(){
        if(gamepad1.left_trigger > 0.1){
            rightIntake.setVelocity(INDEXER_FEED_VELOCITY);
            leftIntake.setVelocity(INDEXER_FEED_VELOCITY);
        }else if(gamepad1.square){
            leftIntake.setVelocity(-1 * INDEXER_FEED_VELOCITY);
            rightIntake.setVelocity(-1 * INDEXER_FEED_VELOCITY);
        }else{
            rightIntake.setVelocity(0);
            leftIntake.setVelocity(0);
        }
    }

    void launch(boolean shooterStatus){
        if(shooterStatus){
            //shooter disable in center button
            /*if(gamepad1.touchpad){
                leftIntake.setVelocity(0);
                rightIntake.setVelocity(0);
                indexerServo.setPosition(0);
            }else{
                leftShooter.setVelocity(LAUNCHER_MIN_VELOCITY);
                rightShooter.setPower(leftShooter.getPower());
            }*/
            leftShooter.setVelocity(LAUNCHER_MIN_VELOCITY);
            rightShooter.setPower(leftShooter.getPower());
            if(gamepad1.right_trigger > 0.1){
                indexerServo.setPosition(0.5);
                leftIntake.setVelocity(INDEXER_FEED_VELOCITY);
                rightIntake.setVelocity(INDEXER_FEED_VELOCITY);
            }else{
                indexerServo.setPosition(0);
            }
        }else{
            leftShooter.setPower(0);
            rightShooter.setPower(0);
        }

    }

    void plowerCheck(){
        if(gamepad1.left_bumper){
            leftPlowerServo.setPosition(0.30);
            rightPlowerServo.setPosition(0.80);
            leftIntake.setVelocity(INDEXER_FEED_VELOCITY);
            rightIntake.setVelocity(INDEXER_FEED_VELOCITY);
        }else{
            leftPlowerServo.setPosition(0.78);
            rightPlowerServo.setPosition(0.32);
        }
    }

    void blockerCheck(){
        if(gamepad1.triangle){
            blockerServo.setPower(-1);
        }else if(gamepad1.circle){
            blockerServo.setPower(1);
        }else{
            blockerServo.setPower(0);
        }
    }
        
    void shooterOff(){
        if(gamepad1.dpad_left){
            boolean current = shooterStatus;
            shooterStatus = !current;
        }
    }
    
    void shooterSpinUp(){
        if(gamepad1.dpad_up){
            LAUNCHER_MIN_VELOCITY += 50;
        }else if(gamepad1.dpad_down){
            LAUNCHER_MIN_VELOCITY -= 50;
        }
    }
    
}
