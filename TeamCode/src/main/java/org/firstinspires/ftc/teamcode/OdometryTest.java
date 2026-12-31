package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Odometry Test", group = "Diagnostic")
public class OdometryTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odometry");
        if (pinpoint == null) {
            telemetry.addLine("Missing goBILDA Pinpoint named odometry.");
            telemetry.addLine("Check the active configuration and I2C port, then restart this test.");
            telemetry.update();
            while (!isStopRequested()) sleep(100);
            return;
        }

        GoBildaOdometryPods pods = null;
        while (opModeInInit()) {
            if (gamepad1.dpad_left) pods = GoBildaOdometryPods.goBILDA_SWINGARM_POD;
            if (gamepad1.dpad_right) pods = GoBildaOdometryPods.goBILDA_4_BAR_POD;
            if (gamepad1.b) pods = null;
            pinpoint.update();
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("Pods", pods == null ? "Ticks only" : pods.name());
            telemetry.addLine("D-pad left = Swingarm, right = Four-Bar, B = ticks only");
            telemetry.addLine("Keep still at Start for gyro calibration. Move by hand only.");
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        if (pods != null) pinpoint.setEncoderResolution(pods);
        boolean previousA = gamepad1.a;
        boolean reset = true;
        boolean needBaseline = true;
        int zeroX = 0;
        int zeroY = 0;
        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            if (reset || (a && !previousA)) {
                telemetry.addLine("Calibrating Pinpoint - keep robot still");
                telemetry.update();
                pinpoint.resetPosAndIMU();
                reset = false;
                needBaseline = true;
                sleep(350);
                if (isStopRequested()) return;
            }
            previousA = a;
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            telemetry.addData("Pinpoint", status);
            int x = pinpoint.getEncoderX();
            int y = pinpoint.getEncoderY();
            telemetry.addData("Raw ticks", "X %d  Y %d", x, y);
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                if (needBaseline) {
                    zeroX = x;
                    zeroY = y;
                    needBaseline = false;
                }
                telemetry.addData("Ticks since zero", "X %d  Y %d", x - zeroX, y - zeroY);
                telemetry.addData("Heading", "%.1f deg", pinpoint.getHeading(AngleUnit.DEGREES));
                if (pods != null) {
                    telemetry.addData("Pods", pods.name());
                    telemetry.addData("X forward", "%.2f in", pinpoint.getPosX(DistanceUnit.INCH));
                    telemetry.addData("Y left", "%.2f in", pinpoint.getPosY(DistanceUnit.INCH));
                    telemetry.addLine("Offsets unverified. Test straight moves before turns.");
                } else {
                    telemetry.addLine("Ticks only. Select pod type during Init for inches.");
                }
                telemetry.addLine("Move by hand. Press A while still to zero.");
            } else {
                telemetry.addLine("Keep still until READY. If stuck, check Pinpoint and pod cables.");
            }
            telemetry.update();
            sleep(50);
        }
    }
}
