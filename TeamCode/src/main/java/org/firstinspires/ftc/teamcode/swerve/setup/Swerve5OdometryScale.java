package org.firstinspires.ftc.teamcode.swerve.setup;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.swerve.SwerveCalibration;
import org.firstinspires.ftc.teamcode.swerve.SwerveLocalizer;

import java.util.Properties;

/**
 * Step 5, robot ON THE FLOOR. Nothing is powered.
 * Point all wheels forward first (Swerve 3 with dpad up, or by hand). Mark the start, press start,
 * then PUSH the robot straight forward exactly PUSH_DISTANCE inches. Press A to compute and save
 * inchesPerTick.
 * Then run Pedro's Tests -> Localization Test to check forward, strafe and turning.
 */
@TeleOp(name = "Swerve 5: Odometry Scale", group = "Swerve Setup")
public class Swerve5OdometryScale extends LinearOpMode {
    static final double PUSH_DISTANCE = 48.0;

    @Override
    public void runOpMode() {
        SwerveCalibration.apply(Constants.modules(), null);
        SwerveLocalizer.Config cfg = new SwerveLocalizer.Config();
        cfg.imuName = Constants.localizerConfig.imuName;
        cfg.logoDirection = Constants.localizerConfig.logoDirection;
        cfg.usbDirection = Constants.localizerConfig.usbDirection;
        cfg.useImu = Constants.localizerConfig.useImu;
        cfg.inchesPerTick = 1.0;   // pose comes out in ticks
        SwerveLocalizer localizer = new SwerveLocalizer(hardwareMap, cfg, Constants.modules());

        telemetry.addLine("Press start, then push the robot straight forward " + PUSH_DISTANCE + " in, then press A.");
        telemetry.update();
        waitForStart();
        localizer.reset();

        Double result = null;
        while (opModeIsActive()) {
            localizer.update();
            Pose p = localizer.pose();
            double ticks = Math.hypot(p.x(), p.y());

            if (gamepad1.a && result == null && ticks > 50) {
                result = PUSH_DISTANCE / ticks;
                Properties props = SwerveCalibration.load();
                SwerveCalibration.put(props, "inchesPerTick", result);
                SwerveCalibration.save(props);
            }

            telemetry.addData("Distance (ticks)", "%.0f", ticks);
            telemetry.addData("Forward / sideways (ticks)", "%.0f / %.0f", p.x(), p.y());
            telemetry.addData("Heading (deg)", "%.1f  (keep near 0)", Math.toDegrees(p.heading()));
            if (p.x() < -50) telemetry.addLine("Forward is NEGATIVE: driveDirection(s) wrong, redo step 3.");
            if (result != null) {
                telemetry.addLine(String.format("SAVED inchesPerTick = %.6f", result));
                telemetry.addLine(String.format("Paste into Constants: localizerConfig.inchesPerTick = %.6f;", result));
            }
            telemetry.update();
        }
    }
}
