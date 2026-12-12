package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "FTC 4-Motor Test", group = "Diagnostic")
public class ftc extends LinearOpMode {

    // --- Drive Motors ---
    private DcMotorEx fr = null;
    private DcMotorEx fl = null;
    private DcMotorEx br = null;
    private DcMotorEx bl = null;

    private static final double TEST_POWER = 0.75;

    // --- Flywheel Motors ---
    private DcMotorEx flywheelMotor1 = null;
    private DcMotorEx flywheelMotor2 = null;

    private static final double FLYWHEEL_MOTOR_TICKS_PER_REV = 560;
    private double targetRpm1 = 140.0;
    private double targetRpm2 = 110.0;
    private static final double B_DOUBLE_TAP_SECONDS = 0.35;
    private static final double FLYWHEEL_2_REVERSE_SECONDS = 1.0;
    private static final double FLYWHEEL_2_REVERSE_RPM = 150.0;

    private boolean dpadUpPressedLast = false;
    private boolean dpadDownPressedLast = false;
    private boolean dpadRightPressedLast = false;
    private boolean dpadLeftPressedLast = false;

    // --- Servo Motor ---
    private Servo servo = null;

    private enum ServoState { STOPPED, FORWARD, REVERSE }
    private ServoState servoState = ServoState.STOPPED;

    private boolean yPressedLast = false;
    private boolean xPressedLast = false;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initializing...");
        telemetry.update();

        // --- Initialize Drive Motors ---
        try {
            fr = hardwareMap.get(DcMotorEx.class, "fr");
            fl = hardwareMap.get(DcMotorEx.class, "fl");
            br = hardwareMap.get(DcMotorEx.class, "br");
            bl = hardwareMap.get(DcMotorEx.class, "bl");

            fr.setDirection(DcMotorEx.Direction.FORWARD);
            fl.setDirection(DcMotorEx.Direction.REVERSE);
            br.setDirection(DcMotorEx.Direction.FORWARD);
            bl.setDirection(DcMotorEx.Direction.REVERSE);

            fr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            fl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            br.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            bl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

            fr.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            fl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            br.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            bl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Drive Motors", "Error: " + e.getMessage());
        }

        IMU imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot mounting = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        if (!imu.initialize(new IMU.Parameters(mounting))) {
            telemetry.addLine("Drive unavailable: IMU initialization failed.");
            telemetry.update();
            return;
        }

        // --- Initialize Flywheel Motors ---
        try {
            flywheelMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel_motor_1");
            flywheelMotor1.setDirection(DcMotorEx.Direction.REVERSE);
            flywheelMotor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            flywheelMotor1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            flywheelMotor1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Flywheel 1", "Error: " + e.getMessage());
        }

        try {
            flywheelMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel_motor_2");
            flywheelMotor2.setDirection(DcMotorEx.Direction.REVERSE);
            flywheelMotor2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            flywheelMotor2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            flywheelMotor2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Flywheel 2", "Error: " + e.getMessage());
        }

        // --- Initialize Servo ---
        try {
            servo = hardwareMap.get(Servo.class, "servo");
            servo.setPosition(0.5);
        } catch (Exception e) {
            telemetry.addData("Servo", "Error: " + e.getMessage());
        }

        telemetry.addData("Status", "Initialized. Ready to start.");
        telemetry.addLine("\n--- Controls Mapping ---");
        telemetry.addLine("Point the robot toward field forward before Start.");
        telemetry.addLine("Left stick: field-relative drive and strafe");
        telemetry.addLine("Right stick: turn | Right stick click: reset field forward");
        telemetry.addLine("DPAD UP/DOWN: Adjust Flywheel 1 by 5 RPM per press");
        telemetry.addLine("DPAD RIGHT/LEFT: Increase/Decrease Flywheel 2 RPM");
        telemetry.addLine("Button A: Toggle Flywheel 1 On/Off");
        telemetry.addLine("B: Toggle Flywheel 2 | Double-tap: reverse for 1 second, then stop");
        telemetry.addLine("RT: Start flywheel 1, then flywheel 2 + reverse servo after 1 sec. Squeeze again to stop all.");
        telemetry.addLine("Button Y: Servo Forward (Toggle)");
        telemetry.addLine("Button X: Servo Reverse (Toggle)");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        imu.resetYaw();
        boolean resetPressedLast = false;

        boolean flywheel1Enabled = false;
        boolean aWasPressed = gamepad1.a;
        boolean flywheel2Enabled = false;
        boolean bWasPressed = gamepad1.b;
        double pendingBTapUntil = -1.0;
        double reverseUntil = -1.0;
        boolean rtWasPressed = gamepad1.right_trigger > 0.5;
        double rtFollowUpAt = -1.0;
        while (opModeIsActive()) {
            boolean rtPressed = gamepad1.right_trigger > 0.5;
            if (rtPressed && !rtWasPressed) {
                double rtTime = getRuntime();
                boolean startGroup = rtFollowUpAt < 0 && !flywheel1Enabled && !flywheel2Enabled
                        && rtTime >= reverseUntil && servoState == ServoState.STOPPED;
                flywheel1Enabled = startGroup;
                flywheel2Enabled = false;
                servoState = ServoState.STOPPED;
                rtFollowUpAt = startGroup ? rtTime + 1.0 : -1.0;
                pendingBTapUntil = -1.0;
                reverseUntil = -1.0;

                // Give the group command priority over simultaneous button presses.
                aWasPressed = gamepad1.a;
                bWasPressed = gamepad1.b;
                xPressedLast = gamepad1.x;
                yPressedLast = gamepad1.y;
            }
            rtWasPressed = rtPressed;

            if (rtFollowUpAt >= 0 && getRuntime() >= rtFollowUpAt) {
                rtFollowUpAt = -1.0;
                flywheel2Enabled = true;
                pendingBTapUntil = -1.0;
                reverseUntil = -1.0;
                servoState = ServoState.REVERSE;
            }

            boolean resetPressed = gamepad1.right_stick_button;
            if (resetPressed && !resetPressedLast) imu.resetYaw();
            resetPressedLast = resetPressed;

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double fieldForward = stickInput(-gamepad1.left_stick_y);
            double fieldRight = stickInput(gamepad1.left_stick_x);
            double turnRight = stickInput(gamepad1.right_stick_x);

            // FTC yaw increases counterclockwise. Rotate the field command into robot axes.
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double forward = fieldForward * cos - fieldRight * sin;
            double right = fieldRight * cos + fieldForward * sin;
            double scale = TEST_POWER / Math.max(1, Math.abs(forward) + Math.abs(right) + Math.abs(turnRight));
            setMotorPowers((forward - right - turnRight) * scale,
                    (forward + right + turnRight) * scale,
                    (forward + right - turnRight) * scale,
                    (forward - right + turnRight) * scale);
            telemetry.addData("Field heading", "%.0f degrees", Math.toDegrees(heading));

            // --- Flywheel Target RPM Adjustment ---
            // Flywheel 1 RPM (DPAD Up / Down)
            if (gamepad1.dpad_up && !dpadUpPressedLast) {
                targetRpm1 += 5;
            }
            if (gamepad1.dpad_down && !dpadDownPressedLast) {
                targetRpm1 = Math.max(0, targetRpm1 - 5);
            }
            dpadUpPressedLast = gamepad1.dpad_up;
            dpadDownPressedLast = gamepad1.dpad_down;

            // Flywheel 2 RPM (DPAD Right / Left)
            if (gamepad1.dpad_right && !dpadRightPressedLast) {
                targetRpm2 += 10;
            }
            if (gamepad1.dpad_left && !dpadLeftPressedLast) {
                targetRpm2 = Math.max(0, targetRpm2 - 10);
            }
            dpadRightPressedLast = gamepad1.dpad_right;
            dpadLeftPressedLast = gamepad1.dpad_left;

            telemetry.addData("Flywheel 1 Target", "%.0f RPM (DPAD Up/Down)", targetRpm1);
            telemetry.addData("Flywheel 2 Target", "%.0f RPM (DPAD Right/Left)", targetRpm2);

            double targetVelocity1 = (targetRpm1 / 60.0) * FLYWHEEL_MOTOR_TICKS_PER_REV;
            double targetVelocity2 = (targetRpm2 / 60.0) * FLYWHEEL_MOTOR_TICKS_PER_REV;

            // --- Flywheel 1 Control ---
            boolean aPressed = gamepad1.a;
            if (aPressed && !aWasPressed) {
                flywheel1Enabled = !flywheel1Enabled;
            }
            aWasPressed = aPressed;

            if (flywheelMotor1 != null) {
                if (flywheel1Enabled) {
                    flywheelMotor1.setVelocity(targetVelocity1);
                    double actualRpm1 = (flywheelMotor1.getVelocity() / FLYWHEEL_MOTOR_TICKS_PER_REV) * 60.0;
                    telemetry.addData("Flywheel 1", "Actual: %.0f RPM", actualRpm1);
                } else {
                    flywheelMotor1.setVelocity(0);
                    telemetry.addData("Flywheel 1", "Stopped");
                }
            } else {
                telemetry.addData("Flywheel 1", "NOT INITIALIZED");
            }

            // --- Flywheel 2 Control ---
            double now = getRuntime();
            boolean bPressed = gamepad1.b;
            if (pendingBTapUntil >= 0 && now > pendingBTapUntil) {
                flywheel2Enabled = !flywheel2Enabled;
                pendingBTapUntil = -1.0;
            }
            if (bPressed && !bWasPressed) {
                if (now < reverseUntil) {
                    reverseUntil = -1.0;
                } else if (pendingBTapUntil >= 0) {
                    flywheel2Enabled = false;
                    pendingBTapUntil = -1.0;
                    reverseUntil = now + FLYWHEEL_2_REVERSE_SECONDS;
                } else {
                    pendingBTapUntil = now + B_DOUBLE_TAP_SECONDS;
                }
            }
            bWasPressed = bPressed;

            if (flywheelMotor2 != null) {
                if (now < reverseUntil) {
                    flywheelMotor2.setVelocity(-FLYWHEEL_2_REVERSE_RPM / 60.0 * FLYWHEEL_MOTOR_TICKS_PER_REV);
                    telemetry.addData("Flywheel 2", "Reversing: %.1f s", reverseUntil - now);
                } else if (flywheel2Enabled) {
                    flywheelMotor2.setVelocity(targetVelocity2);
                    double actualRpm2 = (flywheelMotor2.getVelocity() / FLYWHEEL_MOTOR_TICKS_PER_REV) * 60.0;
                    telemetry.addData("Flywheel 2", "Actual: %.0f RPM", actualRpm2);
                } else {
                    flywheelMotor2.setVelocity(0);
                    telemetry.addData("Flywheel 2", "Stopped");
                }
            } else {
                telemetry.addData("Flywheel 2", "NOT INITIALIZED");
            }

            // --- Servo Controls ---
            boolean currentY = gamepad1.y;
            boolean currentX = gamepad1.x;

            if (currentY && !yPressedLast) {
                if (servoState == ServoState.FORWARD) {
                    servoState = ServoState.STOPPED;
                } else {
                    servoState = ServoState.FORWARD;
                }
            }

            if (currentX && !xPressedLast) {
                if (servoState == ServoState.REVERSE) {
                    servoState = ServoState.STOPPED;
                } else {
                    servoState = ServoState.REVERSE;
                }
            }

            yPressedLast = currentY;
            xPressedLast = currentX;

            if (servo != null) {
                if (servoState == ServoState.FORWARD) {
                    servo.setPosition(1.0);
                    telemetry.addData("Servo", "FORWARD (Pos: 1.0)");
                } else if (servoState == ServoState.REVERSE) {
                    servo.setPosition(0.0);
                    telemetry.addData("Servo", "REVERSE (Pos: 0.0)");
                } else {
                    servo.setPosition(0.5);
                    telemetry.addData("Servo", "STOPPED (Pos: 0.5)");
                }
            } else {
                telemetry.addData("Servo", "NOT INITIALIZED (check config: servo)");
            }

            telemetry.update();
        }

        // Stop all motors on exit
        setMotorPowers(0, 0, 0, 0);
        if (flywheelMotor1 != null) flywheelMotor1.setVelocity(0);
        if (flywheelMotor2 != null) flywheelMotor2.setVelocity(0);
        if (servo != null) servo.setPosition(0.5);
    }

    private static double stickInput(double value) {
        return Math.abs(value) < 0.05 ? 0.0 : value;
    }

    // Helper method to set drive motor powers safely
    private void setMotorPowers(double frPower, double flPower, double brPower, double blPower) {
        if (fr != null) fr.setPower(frPower);
        if (fl != null) fl.setPower(flPower);
        if (br != null) br.setPower(brPower);
        if (bl != null) bl.setPower(blPower);
    }
}
