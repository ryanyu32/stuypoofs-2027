// for own robot

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous
public class auton extends OpMode {

    public final int LAUNCHER_TARGET_VELOCITY = 2000;
    public final int LAUNCHER_MIN_VELOCITY = 1600;
    public final int INDEXER_FEED_VELOCITY = 2000;

    final double DRIVE_SPEED = 0.5;
    final double WHEEL_DIAMETER_MM = 96;
    final double ENCODER_TICKS_PER_REV = 537.7;
    final double TICKS_PER_MM = (ENCODER_TICKS_PER_REV / (WHEEL_DIAMETER_MM * Math.PI));
    final int ENCODER_TOLERANCE_TICKS = 15;
    final double DEFAULT_MOVE_TIMEOUT_SEC = 5.0;

    private ElapsedTime stepTimer = new ElapsedTime();
    private ElapsedTime autoTimer = new ElapsedTime();
    private boolean moveInitialized = false;

    // Drivetrain & Mechanism Hardware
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

    private enum AutonomousState {
        ALIGN_IMU,
        LAUNCH,
        DRIVE_BACK,
        STRAFE_LEFT,
        COMPLETE
    }

    private AutonomousState autonomousState;

    @Override
    public void init() {
        autonomousState = AutonomousState.ALIGN_IMU;
        moveInitialized = false;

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

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));
        imu.initialize(parameters);

        // Matched left and right side motor directions
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftShooter.setDirection(DcMotor.Direction.FORWARD);
        rightShooter.setDirection(DcMotor.Direction.REVERSE);

        leftIntake.setDirection(DcMotor.Direction.REVERSE);
        rightIntake.setDirection(DcMotor.Direction.REVERSE);

        setEncoderMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {
        autoTimer.reset();
        stepTimer.reset();
        moveInitialized = false;
        imu.resetYaw();
    }

    @Override
    public void loop() {
        switch (autonomousState) {
            case ALIGN_IMU:
                imu.resetYaw();
                stepTimer.reset();
                autonomousState = AutonomousState.LAUNCH;
                break;

            case LAUNCH:
                launch(true);
                if (stepTimer.seconds() > 3.0) {
                    launch(false);
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_BACK;
                }
                break;

            case DRIVE_BACK:
                // Drive backwards 1000 mm relative to robot
                if (driveRobotCentric(DRIVE_SPEED, 0, -1000, DistanceUnit.MM, DEFAULT_MOVE_TIMEOUT_SEC)) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_LEFT;
                }
                break;

            case STRAFE_LEFT:
                // Strafe left 2000 mm relative to robot
                if (driveRobotCentric(DRIVE_SPEED, -2000, 0, DistanceUnit.MM, 8.0)) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.COMPLETE;
                }
                break;

            case COMPLETE:
                setDrivePower(0, 0, 0, 0);
                telemetry.addLine("Auto Complete!");
                break;
        }

        telemetry.addData("AutoState", autonomousState);
        telemetry.addData("Heading", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.addData("Enc LF/LB/RF/RB", "%d / %d / %d / %d",
                leftFrontDrive.getCurrentPosition(),
                leftBackDrive.getCurrentPosition(),
                rightFrontDrive.getCurrentPosition(),
                rightBackDrive.getCurrentPosition());
        telemetry.addData("Busy LF/LB/RF/RB", "%b / %b / %b / %b",
                leftFrontDrive.isBusy(),
                leftBackDrive.isBusy(),
                rightFrontDrive.isBusy(),
                rightBackDrive.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        setDrivePower(0, 0, 0, 0);
        setIntakePower(0);
    }

    void launch(boolean input) {
        if (input) {
            leftShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
            rightShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);

            if (leftShooter.getVelocity() > LAUNCHER_MIN_VELOCITY && rightShooter.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                indexerServo.setPosition(0.5);
                setIntakePower(INDEXER_FEED_VELOCITY);
            }
        } else {
            leftShooter.setVelocity(1100);
            rightShooter.setVelocity(1100);
            indexerServo.setPosition(0);
            setIntakePower(0);
        }
    }

    void setIntakePower(double velocity) {
        leftIntake.setVelocity(velocity);
        rightIntake.setVelocity(velocity);
    }

    void setDrivePower(double lf, double lb, double rf, double rb) {
        leftFrontDrive.setPower(lf);
        leftBackDrive.setPower(lb);
        rightFrontDrive.setPower(rf);
        rightBackDrive.setPower(rb);
    }

    void setEncoderMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }

    private boolean withinTolerance(DcMotor motor) {
        return Math.abs(motor.getCurrentPosition() - motor.getTargetPosition()) <= ENCODER_TOLERANCE_TICKS;
    }

    boolean driveRobotCentric(double speed, double strafeDist, double forwardDist, DistanceUnit distanceUnit, double timeoutSec) {
        if (!moveInitialized) {
            stepTimer.reset();
            setEncoderMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            double strafeMm = distanceUnit.toMm(strafeDist);
            double forwardMm = distanceUnit.toMm(forwardDist);

            double strafeTicks = strafeMm * TICKS_PER_MM;
            double forwardTicks = forwardMm * TICKS_PER_MM;

            int lfTarget = (int) Math.round(forwardTicks + strafeTicks);
            int lbTarget = (int) Math.round(forwardTicks - strafeTicks);
            int rfTarget = (int) Math.round(forwardTicks - strafeTicks);
            int rbTarget = (int) Math.round(forwardTicks + strafeTicks);

            leftFrontDrive.setTargetPosition(lfTarget);
            leftBackDrive.setTargetPosition(lbTarget);
            rightFrontDrive.setTargetPosition(rfTarget);
            rightBackDrive.setTargetPosition(rbTarget);

            setEncoderMode(DcMotor.RunMode.RUN_TO_POSITION);

            double power = Math.abs(speed);
            setDrivePower(power, power, power, power);
            moveInitialized = true;
        }

        boolean allAtTarget =
                (!leftFrontDrive.isBusy() || withinTolerance(leftFrontDrive)) &&
                (!leftBackDrive.isBusy() || withinTolerance(leftBackDrive)) &&
                (!rightFrontDrive.isBusy() || withinTolerance(rightFrontDrive)) &&
                (!rightBackDrive.isBusy() || withinTolerance(rightBackDrive));

        boolean timedOut = stepTimer.seconds() >= timeoutSec;

        if (allAtTarget || timedOut) {
            setDrivePower(0, 0, 0, 0);
            setEncoderMode(DcMotor.RunMode.RUN_USING_ENCODER);
            moveInitialized = false;
            return true;
        }

        return false;
    }
}

