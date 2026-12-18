package org.firstinspires.ftc.teamcode.swerve.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.swerve.AxonSwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;

/**
 * Step 3, wheels OFF THE GROUND.
 * The pods steer to the selected angle. Check that EVERY wheel points:
 *   dpad up = forward, dpad left = robot's left, dpad right = robot's right.
 *   (Pointing the opposite way of what you pressed? Offsets/encoderReversed are wrong: redo 1 and 2.)
 * Hold A: drive motors spin slowly once the pods are aligned. The TOP of every wheel must move in
 * the selected direction. A wheel whose top moves the other way: flip its driveDirection.
 */
@TeleOp(name = "Swerve 3: Drive Directions", group = "Swerve Setup")
public class Swerve3DriveDirections extends LinearOpMode {
    static final double DRIVE_POWER = 0.2;

    @Override
    public void runOpMode() {
        SwerveDrivetrain drive = Constants.drivetrain(hardwareMap);
        double target = 0;
        String targetName = "FORWARD";

        telemetry.addLine("Wheels OFF THE GROUND. dpad = direction, hold A = spin wheels.");
        telemetry.update();
        waitForStart();

        int[] startTicks = new int[drive.modules.length];
        drive.update();
        for (int i = 0; i < drive.modules.length; i++) startTicks[i] = drive.modules[i].getDriveTicks();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up) { target = 0; targetName = "FORWARD"; }
            if (gamepad1.dpad_left) { target = Math.PI / 2; targetName = "LEFT"; }
            if (gamepad1.dpad_right) { target = -Math.PI / 2; targetName = "RIGHT"; }

            for (AxonSwerveModule m : drive.modules) {
                m.setExactTarget(target);
                boolean aligned = Math.abs(m.getAngleError()) < Math.toRadians(5);
                m.setDrivePower(gamepad1.a && aligned ? DRIVE_POWER : 0);
            }
            drive.update();

            telemetry.addData("Target", "%s (%.0f°)", targetName, Math.toDegrees(target));
            for (int i = 0; i < drive.modules.length; i++) {
                AxonSwerveModule m = drive.modules[i];
                telemetry.addData(m.name(), "angle %.1f° | err %.1f° | ticks %d",
                        Math.toDegrees(m.getAngle()), Math.toDegrees(m.getAngleError()),
                        m.getDriveTicks() - startTicks[i]);
            }
            telemetry.update();
        }
        drive.shutdown();
    }
}
