package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "RoosterBots Auto", group = "RoosterBots")
public class RoosterBotsAuto extends LinearOpMode {
    private static final int TARGET_TICKS = 500;
    private static final double DRIVE_POWER = 0.25;
    private static final double TIMEOUT_SECONDS = 4.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "fl");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "bl");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "fr");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "br");
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        DcMotor[] wheels = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor wheel : wheels) {
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        String[] names = {"front left", "back left", "front right", "back right"};
        int[] start = new int[wheels.length];
        for (int i = 0; i < wheels.length; i++) {
            start[i] = wheels[i].getCurrentPosition();
        }
        while (opModeInInit()) {
            telemetry.addLine("Encoder check: roll the robot straight forward by hand.");
            for (int i = 0; i < wheels.length; i++) {
                telemetry.addData(names[i], "%d ticks (target %d)",
                        wheels[i].getCurrentPosition() - start[i], TARGET_TICKS);
            }
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) return;

        String result = "Time limit reached";
        ElapsedTime timer = new ElapsedTime();
        try {
            for (int i = 0; i < wheels.length; i++) {
                start[i] = wheels[i].getCurrentPosition();
                wheels[i].setTargetPosition(start[i] + TARGET_TICKS);
                wheels[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            for (DcMotor wheel : wheels) wheel.setPower(DRIVE_POWER);
            int[] lastProgress = new int[wheels.length];
            double lastCheck = 0;
            drive: while (opModeIsActive() && timer.seconds() < TIMEOUT_SECONDS) {
                double now = timer.seconds();
                boolean checkProgress = now - lastCheck >= 0.4;
                boolean complete = true;
                double slowest = Double.POSITIVE_INFINITY;
                double fastest = Double.NEGATIVE_INFINITY;
                for (int i = 0; i < wheels.length; i++) {
                    int progress = wheels[i].getCurrentPosition() - start[i];
                    boolean reached = progress >= TARGET_TICKS - Math.max(1, TARGET_TICKS / 50);
                    complete &= reached;
                    double fraction = (double) progress / TARGET_TICKS;
                    slowest = Math.min(slowest, fraction);
                    fastest = Math.max(fastest, fraction);
                    if (checkProgress) {
                        if (!reached && progress <= lastProgress[i]) {
                            result = "No forward encoder progress: " + names[i];
                            break drive;
                        }
                        lastProgress[i] = progress;
                    }
                }
                if (fastest - slowest > 0.10) {
                    result = "Wheel encoders disagree";
                    break;
                }
                if (complete) {
                    result = "Encoder targets reached";
                    break;
                }
                if (checkProgress) lastCheck = now;
                idle();
            }
        } finally {
            for (DcMotor wheel : wheels) wheel.setPower(0);
            for (DcMotor wheel : wheels) wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        while (opModeIsActive()) {
            telemetry.addData("Drive stopped", result);
            for (int i = 0; i < wheels.length; i++) {
                telemetry.addData(names[i], "%d / %d ticks",
                        wheels[i].getCurrentPosition() - start[i], TARGET_TICKS);
            }
            telemetry.update();
            idle();
        }
    }
}
