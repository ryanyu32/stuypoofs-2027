/*
 * MIT License
 * Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Team37245StuyPoofsTeleop", group = "StarterBot")
//@Disabled
public class _37245_StuyPoofsTeleop extends OpMode {

    private enum ShootState {
        IDLE,
        SPINNING_FOR_TAG,
        ALIGNING_AND_SHOOTING
    }

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private CRServo flower_plower = null;

    // IMU for Field-Relative Driving and 360-degree spin tracking
    private IMU imu;

    // Cam alignment and shoot-search variables
    private HuskyLens cam;
    private Deadline huskyRateLimit;
    private final double KP_TURN = 0.0045;          // Tuning coefficient for tracking sharpness
    private final double MIN_TURN_POWER = 0.20;     // Power required to overcome drivetrain friction
    private final double SPIN_SEARCH_POWER = 0.28;  // Steady spin speed while searching for a tag
    private final int CAMERA_CENTER_X = 160;        // Midpoint of cam X-resolution (0-320)
    private final int ALIGN_TOLERANCE_PX = 12;      // Acceptable pixel offset before feeding

    // Shoot state machine tracking
    private ShootState shootState = ShootState.IDLE;
    private double lastYawDeg = 0.0;
    private double accumulatedSpinDeg = 0.0;
    private double autoTurnRx = 0.0;
    private boolean prevYPressed = false;

    public final int LAUNCHER_TARGET_VELOCITY = 1180;
    public final int LAUNCHER_MIN_VELOCITY = 1100;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    double intakePower;
    double windmillPower;
    double flowerPower = 0.0;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        flower_plower = hardwareMap.get(CRServo.class, "flower_plower");

        cam = hardwareMap.get(HuskyLens.class, "cam");

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        flower_plower.setPower(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        if (!cam.knock()) {
            telemetry.addData("cam Status", "NOT CONNECTED - Check I2C Port / Address");
        } else {
            telemetry.addData("cam Status", "Connected and Operational");
        }
        cam.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        huskyRateLimit = new Deadline(50, TimeUnit.MILLISECONDS);
        huskyRateLimit.expire();

        telemetry.addData("Status", "Initialized - Press X to reset IMU Yaw, Y to Shoot");
        telemetry.update();
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        shootState = ShootState.IDLE;
        accumulatedSpinDeg = 0.0;
        autoTurnRx = 0.0;
    }

    @Override
    public void loop() {
        if (gamepad1.x) {
            imu.resetYaw();
        }

        updateShootState();
        mecanumDrive();
        intake();
        flower();
        launch();
        applyActuatorOutputs();
        telemetryData();
    }

    @Override
    public void stop() {
    }

    private void updateShootState() {
        boolean yPressed = gamepad1.y;
        boolean yJustPressed = yPressed && !prevYPressed;
        prevYPressed = yPressed;

        double currentYawDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        // Pressing Y starts the spin-and-shoot sequence, or cancels it if already running
        if (yJustPressed) {
            if (shootState == ShootState.IDLE) {
                shootState = ShootState.SPINNING_FOR_TAG;
                lastYawDeg = currentYawDeg;
                accumulatedSpinDeg = 0.0;
                autoTurnRx = SPIN_SEARCH_POWER;
                huskyRateLimit.expire();
            } else {
                stopShootSequence();
            }
        }

        if (shootState == ShootState.SPINNING_FOR_TAG) {
            double deltaDeg = AngleUnit.normalizeDegrees(currentYawDeg - lastYawDeg);
            accumulatedSpinDeg += Math.abs(deltaDeg);
            lastYawDeg = currentYawDeg;

            if (huskyRateLimit.hasExpired()) {
                huskyRateLimit.reset();
                HuskyLens.Block[] blocks = cam.blocks();
                if (blocks.length > 0) {
                    // Tag detected: switch to alignment and shooting
                    shootState = ShootState.ALIGNING_AND_SHOOTING;
                    autoTurnRx = computeAlignmentRx(blocks[0].x);
                    return;
                }
            }

            // Spun a full 360 degrees without seeing an AprilTag -> stop alignment/search
            if (accumulatedSpinDeg >= 360.0) {
                stopShootSequence();
                return;
            }

            autoTurnRx = SPIN_SEARCH_POWER;

        } else if (shootState == ShootState.ALIGNING_AND_SHOOTING) {
            if (huskyRateLimit.hasExpired()) {
                huskyRateLimit.reset();
                HuskyLens.Block[] blocks = cam.blocks();
                if (blocks.length > 0) {
                    autoTurnRx = computeAlignmentRx(blocks[0].x);
                } else {
                    // Lost tag during alignment: halt rotation and stop shooting
                    stopShootSequence();
                }
            }
        }
    }

    private void stopShootSequence() {
        shootState = ShootState.IDLE;
        accumulatedSpinDeg = 0.0;
        autoTurnRx = 0.0;
    }

    private double computeAlignmentRx(int targetCenterX) {
        double errorX = CAMERA_CENTER_X - targetCenterX;
        if (Math.abs(errorX) <= ALIGN_TOLERANCE_PX) {
            return 0.0;
        }
        double rx = errorX * KP_TURN;
        if (Math.abs(rx) > 0.01 && Math.abs(rx) < MIN_TURN_POWER) {
            rx = Math.signum(rx) * MIN_TURN_POWER;
        }
        return rx;
    }

    public void mecanumDrive() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x * 1.1;
        double rx = gamepad1.right_stick_x;

        if (shootState != ShootState.IDLE) {
            rx = autoTurnRx;
        } else if (gamepad1.left_bumper && huskyRateLimit.hasExpired()) {
            huskyRateLimit.reset();

            HuskyLens.Block[] blocks = cam.blocks();
            if (blocks.length > 0) {
                rx = computeAlignmentRx(blocks[0].x);
            } else {
                rx = 0.0;
            }
        }

        double theta = Math.atan2(y, x);
        double r = Math.hypot(x, y);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double fieldRelativeY = r * Math.sin(theta);
        double fieldRelativeX = r * Math.cos(theta);

        leftFrontPower  = fieldRelativeY + fieldRelativeX + rx;
        leftBackPower   = fieldRelativeY - fieldRelativeX + rx;
        rightFrontPower = fieldRelativeY - fieldRelativeX - rx;
        rightBackPower  = fieldRelativeY + fieldRelativeX - rx;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightFrontDrive.setPower(rightFrontPower);
        rightBackDrive.setPower(rightBackPower);
    }

    public void intake() {
        if (gamepad1.a) {
            intakePower = 1.0;
        } else if (gamepad1.b) {
            intakePower = -1.0;
        } else {
            intakePower = 0.0;
        }
    }

    public void flower() {
        if (gamepad1.dpad_up) {
            flowerPower = 1.0;
        } else if (gamepad1.dpad_down) {
            flowerPower = -1.0;
        } else {
            flowerPower = 0.0;
        }
    }

    void launch() {
        windmillPower = 0.0;

        if (shootState == ShootState.ALIGNING_AND_SHOOTING) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
            boolean aligned = Math.abs(autoTurnRx) == 0.0;
            if (aligned && launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                windmillPower = 1.0;
                intakePower = 1.0;
            }
        } else if (gamepad1.right_bumper) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
            if (launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                windmillPower = 1.0;
                intakePower += 0.5;
            }
        } else {
            launcher.setVelocity(0);
        }
    }

    private void applyActuatorOutputs() {
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);
        windmillServo.setPower(windmillPower);
        flower_plower.setPower(flowerPower);
    }

    public void telemetryData() {
        telemetry.addData("Shoot State", shootState);
        telemetry.addData("Spin Searched (deg)", "%.1f / 360.0", accumulatedSpinDeg);
        telemetry.addData("IMU Heading (deg)", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.addData("Left Front Drive Power", leftFrontPower);
        telemetry.addData("Left Back Drive Power", leftBackDrive.getPower());
        telemetry.addData("Right Front Drive Power", rightFrontDrive.getPower());
        telemetry.addData("Right Back Drive Power", rightBackDrive.getPower());
        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Launcher Target Velocity", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher Actual Velocity", launcher.getVelocity());
        if (gamepad1.left_bumper) {
            telemetry.addLine("--- Cam Tracking Active ---");
        }
        telemetry.addLine("Press X to reset IMU Yaw | Press Y to Shoot");
        telemetry.update();
    }
}
