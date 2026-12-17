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
    public static final double LAUNCHER_TARGET_VELOCITY = 2200.0;
    public static final double LAUNCHER_MIN_VELOCITY = 2000.0;
    public static final double LAUNCHER_COAST_VELOCITY = 1100.0;
    public static final double INDEXER_FEED_VELOCITY = 2000.0;
    public static final double INDEXER_CLEAR_POSITION = 0.0; // Out of shot path before/between shots
    public static final double INDEXER_FEED_POSITION = 0.5;  
    private static final long INDEXER_CLEAR_SETTLE_MS = 250;
    private static final double SHOOTER_READY_TIMEOUT_SECONDS = 5.0;
    private static final double SHOOTER_STABLE_SECONDS = 0.15;

    // Drivetrain calibration. Measure on your robot before match play.
    public static final double TICKS_PER_INCH = 50.0;
    public static final double ROTATION_TICKS_PER_DEGREE = 6.0;
    private static final double MOVE_TIMEOUT_SECONDS = 6.0;

    public static final double LEFT_PLOWER_LOWERED = 0.30;
    public static final double RIGHT_PLOWER_LOWERED = 0.80;
    public static final double LEFT_PLOWER_RAISED = 0.78;
    public static final double RIGHT_PLOWER_RAISED = 0.32;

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
            
            if(elapsedSeconds<5){setShooterVelocity(2000);}
      
            telemetry.addData("LShooter", leftShooter.getVelocity());
            telemetry.addData("RShooter", rightShooter.getVelocity());
            telemetry.update();
            if(elapsedSeconds > 5 && elapsedSeconds < 10){
                indexerServo.setPosition(0.5);
                startIntake();
            }
            if(elapsedSeconds > 10){stopIntake();setShooterVelocity(0);}
            //setShooterVelocity(0);
            /*if (!shootForSeconds(10.0)) {
                telemetry.addData("Autonomous", "Shooter did not reach speed; stopping sequence");
                telemetry.update();
                return;
            }

            rotateDegrees(90.0, 1.0);
            driveInches(Direction.FORWARD, 36.0, 1.0);
            driveInches(Direction.RIGHT, 97.0, 1.0);*/
        /*} finally {
            stopDriveMotors();
            stopIntake();
            moveIndexerOutOfWay();
            leftShooter.setVelocity(0.0);
            rightShooter.setVelocity(0.0);
            blockerServo.setPower(0.0);
        }*/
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

        resetAndEnableDriveEncoders();

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

    /** Translates the robot along its local forward/backward or left/right mecanum axes. */
    public void driveInches(Direction direction, double inches, double speed) {
        double distance = Math.abs(inches);
        double forwardCmd = 0.0;
        double strafeCmd = 0.0;

        switch (direction) {
            case FORWARD:
                forwardCmd = 1.0;
                break;
            case BACKWARD:
                forwardCmd = -1.0;
                break;
            case LEFT:
                strafeCmd = -1.0;
                break;
            case RIGHT:
                strafeCmd = 1.0;
                break;
        }

        double targetTicks = distance * TICKS_PER_INCH;
        executeMecanumMove(forwardCmd, strafeCmd, 0.0, targetTicks, speed,
                String.format("Mecanum %s %.1f in", direction, distance));
    }

    /** Rotates in place using mecanum wheel opposition (positive = counter-clockwise/left). */
    public void rotateDegrees(double degrees, double speed) {
        if (Math.abs(degrees) < 0.01) {
            stopDriveMotors();
            return;
        }

        double rotateCmd = Math.signum(degrees);
        double targetTicks = Math.abs(degrees) * ROTATION_TICKS_PER_DEGREE;
        executeMecanumMove(0.0, 0.0, rotateCmd, targetTicks, speed,
                String.format("Mecanum rotate %.1f deg", degrees));
    }

    /**
     * Drives with mecanum kinematics using RUN_USING_ENCODER until average wheel travel
     * reaches targetTicks or timeout expires.
     */
    private void executeMecanumMove(double forwardCmd, double strafeCmd, double rotateCmd,
                                    double targetTicks, double speed, String label) {
        if (!opModeIsActive()) return;

        double clampedSpeed = Math.max(0.0, Math.min(1.0, Math.abs(speed)));
        if (clampedSpeed < 0.01 || targetTicks <= 0.0) {
            stopDriveMotors();
            return;
        }

        resetAndEnableDriveEncoders();
        ElapsedTime moveTimer = new ElapsedTime();
        moveTimer.reset();

        while (opModeIsActive() && moveTimer.seconds() < MOVE_TIMEOUT_SECONDS) {
            double avgTicksMoved = (
                    Math.abs(leftFrontDrive.getCurrentPosition())
                            + Math.abs(rightFrontDrive.getCurrentPosition())
                            + Math.abs(leftBackDrive.getCurrentPosition())
                            + Math.abs(rightBackDrive.getCurrentPosition())
            ) / 4.0;

            if (avgTicksMoved >= targetTicks) {
                break;
            }

            mecanumDrive(forwardCmd, strafeCmd, rotateCmd, clampedSpeed);

            telemetry.addData("Movement", label);
            telemetry.addData("Progress (ticks)", "%.0f / %.0f", avgTicksMoved, targetTicks);
            telemetry.addData("Timer", "%.1f / %.1f s", moveTimer.seconds(), MOVE_TIMEOUT_SECONDS);
            telemetry.update();
            idle();
        }

        stopDriveMotors();
    }

    /** Ensures the shot indexer is rotated clear of the shooting path. */
    public void moveIndexerOutOfWay() {
        indexerServo.setPosition(INDEXER_CLEAR_POSITION);
    }

    /** Moves the shot indexer into position to feed a game piece into the shooter. */
    public void engageIndexerFeed() {
        indexerServo.setPosition(INDEXER_FEED_POSITION);
    }

    /**
     * Verifies the indexer is cleared out of the way before spin-up/shooting,
     * waits for both flywheels to reach speed, then feeds for the specified duration.
     */
    public boolean shootForSeconds(double seconds) {
        // 1. Rotate indexer out of the way before shooting begins.
        moveIndexerOutOfWay();
        stopIntake();
        sleep(INDEXER_CLEAR_SETTLE_MS);
        if (!opModeIsActive()) {
            return false;
        }

        // 2. Spin up flywheels while indexer remains clear.
        setShooterVelocity(LAUNCHER_TARGET_VELOCITY);
        if (!waitForShooterReady(SHOOTER_READY_TIMEOUT_SECONDS)) {
            moveIndexerOutOfWay();
            stopIntake();
            telemetry.addData("Shooter", "Did not reach minimum speed; feed cancelled");
            telemetry.update();
            return false;
        }

        // 3. Feed game pieces while holding target flywheel speed.
        ElapsedTime shootingTimer = new ElapsedTime();
        shootingTimer.reset();

        while (opModeIsActive() && shootingTimer.seconds() < seconds) {
            setShooterVelocity(LAUNCHER_TARGET_VELOCITY);
            engageIndexerFeed();
            startIntake();

            telemetry.addData("Shooting", "%.2f / %.2f sec",
                    shootingTimer.seconds(), seconds);
            telemetry.addData("Indexer", "FEEDING (%.2f)", INDEXER_FEED_POSITION);
            telemetry.addData("Shooter left velocity", "%.0f", leftShooter.getVelocity());
            telemetry.addData("Shooter right velocity", "%.0f", rightShooter.getVelocity());
            telemetry.update();
            idle();
        }

        // 4. Return indexer out of the way after shooting finishes.
        moveIndexerOutOfWay();
        stopIntake();
        setShooterVelocity(LAUNCHER_COAST_VELOCITY);
        return opModeIsActive();
    }

    private boolean waitForShooterReady(double timeoutSeconds) {
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();
        boolean wasAtSpeed = false;
        timeout.reset();

        while (opModeIsActive() && timeout.seconds() < timeoutSeconds) {
            moveIndexerOutOfWay();
            setShooterVelocity(LAUNCHER_TARGET_VELOCITY);

            double leftVelocity = Math.abs(leftShooter.getVelocity());
            double rightVelocity = Math.abs(rightShooter.getVelocity());
            boolean bothAtSpeed = leftVelocity >= LAUNCHER_MIN_VELOCITY
                    && rightVelocity >= LAUNCHER_MIN_VELOCITY;

            if (bothAtSpeed) {
                if (!wasAtSpeed) {
                    stableTimer.reset();
                    wasAtSpeed = true;
                }
                if (stableTimer.seconds() >= SHOOTER_STABLE_SECONDS) {
                    telemetry.addData("Shooter", "At speed (indexer clear)");
                    telemetry.update();
                    return true;
                }
            } else {
                wasAtSpeed = false;
            }

            telemetry.addData("Shooter left velocity", "%.0f / %.0f",
                    leftVelocity, LAUNCHER_MIN_VELOCITY);
            telemetry.addData("Shooter right velocity", "%.0f / %.0f",
                    rightVelocity, LAUNCHER_MIN_VELOCITY);
            telemetry.addData("Waiting for shooter", "%.1f / %.1f sec",
                    timeout.seconds(), timeoutSeconds);
            telemetry.update();
            idle();
        }

        return false;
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
        leftPlowerServo.setPosition(LEFT_PLOWER_RAISED);
        rightPlowerServo.setPosition(RIGHT_PLOWER_RAISED);
    }

    public void lowerFlowerPlower() {
        leftPlowerServo.setPosition(LEFT_PLOWER_LOWERED);
        rightPlowerServo.setPosition(RIGHT_PLOWER_LOWERED);
    }

    private void resetAndEnableDriveEncoders() {
        setDriveRunMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveRunMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setDriveRunMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }

    private void stopDriveMotors() {
        leftFrontDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);
    }
}

