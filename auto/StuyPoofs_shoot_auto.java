package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous
public class auton extends OpMode {

    public final int LAUNCHER_TARGET_VELOCITY = 2000;
    public final int LAUNCHER_MIN_VELOCITY = 1750;
    public final int INDEXER_FEED_VELOCITY = 2000;
    
    final double DRIVE_SPEED = 1;
    final double WHEEL_DIAMETER_MM = 96;
    final double ENCODER_TICKS_PER_REV = 537.7;
    final double TICKS_PER_MM = (ENCODER_TICKS_PER_REV / (WHEEL_DIAMETER_MM * Math.PI));
    
    private ElapsedTime stepTimer = new ElapsedTime();
    private ElapsedTime autoTimer = new ElapsedTime();
    
    // Drivetrain & Mechanism Hardware (Matched with TeleOp)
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
        LAUNCH_1,
        DRIVE_FORWARD_1,/*
        LOWER_PLOWER_1,
        RUN_INTAKE_1,
        STRAFE_RIGHT_1,
        WAIT_1,
        STRAFE_LEFT_2,
        STOP_INTAKE_1,
        RAISE_PLOWER_1,
        DRIVE_BACK_1,
        ROTATE_180,
        STRAFE_LEFT_3,
        LAUNCH_2,
        STRAFE_RIGHT_2,
        DRIVE_BACK_2,
        LOWER_PLOWER_2,
        RUN_INTAKE_2,
        STRAFE_LEFT_4,
        WAIT_2,
        STRAFE_RIGHT_3,
        STOP_INTAKE_2,
        RAISE_PLOWER_2,
        DRIVE_FORWARD_2,
        STRAFE_LEFT_5,
        LAUNCH_3,
        STRAFE_RIGHT_4,
        DRIVE_BACK_3,*/
        COMPLETE
    }
    
    private AutonomousState autonomousState;
    
    @Override
    public void init() {
        autonomousState = AutonomousState.ALIGN_IMU;

        // Corrected port mappings matching TeleOp configuration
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

        // Corrected motor directions matching TeleOp configuration
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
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
        imu.resetYaw();
    }

    @Override
    public void loop() {
        switch (autonomousState) {
            case ALIGN_IMU:
                imu.resetYaw();
                stepTimer.reset();
                autonomousState = AutonomousState.LAUNCH_1;
                break;

            case LAUNCH_1:
                launch(true);
                if (autoTimer.seconds() > 5.0) { 
                    launch(false);
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_FORWARD_1;
                }
                break;
            
            case DRIVE_FORWARD_1:
                leftShooter.setVelocity(0);
                rightShooter.setVelocity(0);
                // if (driveMecanum(DRIVE_SPEED, 0, 330, DistanceUnit.MM)) { 
                //     stepTimer.reset();
                //     autonomousState = AutonomousState.COMPLETE;
                // }
                stepTimer.reset();
                autonomousState = AutonomousState.COMPLETE;
                break;/*

    
          /*  case STRAFE_LEFT_1:
                driveForward(0.5); 
                stepTimer.reset();
                autonomousState = AutonomousState.COMPLETE;
                break;*/
/*
            case LOWER_PLOWER_1:
                setFlowerPlower(0.48, 0.52);
                if (stepTimer.seconds() > 0.5) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.RUN_INTAKE_1;
                }
                break;

            case RUN_INTAKE_1:
                setIntakePower(INDEXER_FEED_VELOCITY);
                if (stepTimer.seconds() > 1.0) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_RIGHT_1;
                }
                break;

            case STRAFE_RIGHT_1:
                if (driveMecanum(DRIVE_SPEED, 260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.WAIT_1;
                }
                break;

            case WAIT_1:
                setIntakePower(INDEXER_FEED_VELOCITY); 
                if (stepTimer.seconds() > 5.0) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_LEFT_2;
                }
                break;

            case STRAFE_LEFT_2:
                if (driveMecanum(DRIVE_SPEED, -260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.STOP_INTAKE_1;
                }
                break;

            case STOP_INTAKE_1:
                setIntakePower(0);
                stepTimer.reset();
                autonomousState = AutonomousState.RAISE_PLOWER_1;
                break;

            case RAISE_PLOWER_1:
                setFlowerPlower(0.75, 0.25);
                if (stepTimer.seconds() > 0.5) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_BACK_1;
                }
                break;

            case DRIVE_BACK_1:
                if (driveMecanum(DRIVE_SPEED, 0, -330, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.ROTATE_180;
                }
                break;

            case ROTATE_180:
                if (rotateToDegrees(0.4, 180, 0.5)) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_LEFT_3;
                }
                break;

            case STRAFE_LEFT_3:
                if (driveMecanum(DRIVE_SPEED, -1200, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.LAUNCH_2;
                }
                break;

            case LAUNCH_2:
                launch(true);
                if (stepTimer.seconds() > 3.0) {
                    launch(false);
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_RIGHT_2;
                }
                break;

            case STRAFE_RIGHT_2:
                if (driveMecanum(DRIVE_SPEED, 260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_BACK_2;
                }
                break;

            case DRIVE_BACK_2:
                if (driveMecanum(DRIVE_SPEED, 0, -180, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.LOWER_PLOWER_2;
                }
                break;

            case LOWER_PLOWER_2:
                setFlowerPlower(0.48, 0.52);
                if (stepTimer.seconds() > 0.5) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.RUN_INTAKE_2;
                }
                break;

            case RUN_INTAKE_2:
                setIntakePower(INDEXER_FEED_VELOCITY);
                if (stepTimer.seconds() > 1.0) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_LEFT_4;
                }
                break;

            case STRAFE_LEFT_4:
                if (driveMecanum(DRIVE_SPEED, -260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.WAIT_2;
                }
                break;

            case WAIT_2:
                setIntakePower(INDEXER_FEED_VELOCITY);
                if (stepTimer.seconds() > 5.0) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_RIGHT_3;
                }
                break;

            case STRAFE_RIGHT_3:
                if (driveMecanum(DRIVE_SPEED, 260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.STOP_INTAKE_2;
                }
                break;

            case STOP_INTAKE_2:
                setIntakePower(0);
                stepTimer.reset();
                autonomousState = AutonomousState.RAISE_PLOWER_2;
                break;

            case RAISE_PLOWER_2:
                setFlowerPlower(0.75, 0.25);
                if (stepTimer.seconds() > 0.5) {
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_FORWARD_2;
                }
                break;

            case DRIVE_FORWARD_2:
                if (driveMecanum(DRIVE_SPEED, 0, 180, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_LEFT_5;
                }
                break;

            case STRAFE_LEFT_5:
                if (driveMecanum(DRIVE_SPEED, -260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.LAUNCH_3;
                }
                break;

            case LAUNCH_3:
                launch(true);
                if (stepTimer.seconds() > 3.0) {
                    launch(false);
                    stepTimer.reset();
                    autonomousState = AutonomousState.STRAFE_RIGHT_4;
                }
                break;

            case STRAFE_RIGHT_4:
                if (driveMecanum(DRIVE_SPEED, 260, 0, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.DRIVE_BACK_3;
                }
                break;

            case DRIVE_BACK_3:
                if (driveMecanum(DRIVE_SPEED, 0, -500, DistanceUnit.MM)) { 
                    stepTimer.reset();
                    autonomousState = AutonomousState.COMPLETE;
                }
                break;
                */
            case COMPLETE:
                setDrivePower(0, 0, 0, 0);
                leftShooter.setVelocity(0);
                rightShooter.setVelocity(0);
                telemetry.addLine("Auto Complete!");
                break;
        }

        telemetry.addData("AutoState", autonomousState);
        telemetry.addData("Heading", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void stop() {}

    void launch(boolean input) {
        if (input) {
            leftShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
            rightShooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
            if (leftShooter.getVelocity() > LAUNCHER_MIN_VELOCITY && rightShooter.getVelocity() > LAUNCHER_MIN_VELOCITY){
                indexerServo.setPosition(0.5);
                setIntakePower(INDEXER_FEED_VELOCITY);
            }
        } else {
            leftShooter.setVelocity(0); // Coast velocity
            rightShooter.setVelocity(0);
            indexerServo.setPosition(0);
            setIntakePower(0);
        }
    }

    void setIntakePower(double velocity) {
        leftIntake.setVelocity(velocity);
        rightIntake.setVelocity(velocity);
    }

    void setFlowerPlower(double leftPos, double rightPos) {
        if (leftPlowerServo != null) leftPlowerServo.setPosition(leftPos);
        if (rightPlowerServo != null) rightPlowerServo.setPosition(rightPos);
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
    
    boolean driveMecanum(double speed, double strafeMm, double forwardMm, DistanceUnit distanceUnit) {
        // Initialize target positions on the first loop execution of this state
        if (leftFrontDrive.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            setEncoderMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            
            double strafeTicks = distanceUnit.toMm(strafeMm) * TICKS_PER_MM;
            double forwardTicks = distanceUnit.toMm(forwardMm) * TICKS_PER_MM;

            int lfTarget = (int)(forwardTicks + strafeTicks);
            int lbTarget = (int)(forwardTicks - strafeTicks);
            int rfTarget = (int)(forwardTicks - strafeTicks);
            int rbTarget = (int)(forwardTicks + strafeTicks);

            leftFrontDrive.setTargetPosition(lfTarget);
            leftBackDrive.setTargetPosition(lbTarget);
            rightFrontDrive.setTargetPosition(rfTarget);
            rightBackDrive.setTargetPosition(rbTarget);

            setEncoderMode(DcMotor.RunMode.RUN_TO_POSITION);
            
            // Set speed to start movement toward targets
            setDrivePower(speed, speed, speed, speed);
        }

        boolean reached = !leftFrontDrive.isBusy() && !leftBackDrive.isBusy() && 
                          !rightFrontDrive.isBusy() && !rightBackDrive.isBusy();

        if (reached) {
            setDrivePower(0, 0, 0, 0);
            setEncoderMode(DcMotor.RunMode.RUN_USING_ENCODER); // Reset mode for the next state
            return true;
        }
        return false;
    }

    boolean rotateToDegrees(double speed, double degrees, double holdSeconds) {
        double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double error = degrees - currentHeading;

        if (Math.abs(error) > 2) {
            stepTimer.reset();
            double turnPower = Math.copySign(Math.max(Math.abs(error) * 0.02, 0.15), error);
            turnPower = Math.min(Math.max(turnPower, -speed), speed);
            setDrivePower(-turnPower, -turnPower, turnPower, turnPower);
            return false;
        } else {
            setDrivePower(0, 0, 0, 0);
            return (stepTimer.seconds() > holdSeconds);
        }
    }
}

