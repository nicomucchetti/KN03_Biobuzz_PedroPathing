package org.firstinspires.ftc.teamcode.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Driving through Pedro's Follower, so the pose is tracked the same way as in auto.
 *   left stick   = translate     right stick x = turn
 *   right trigger = slow mode    Y = toggle field-centric    dpad up = reset heading (face away from you)
 */
@TeleOp(name = "Swerve TeleOp", group = "Swerve")
public class SwerveTeleOp extends LinearOpMode {
    static final double DEADBAND = 0.05;
    static final double SLOW = 0.35;

    @Override
    public void runOpMode() {
        Follower follower = Constants.createFollower(hardwareMap);
        follower.setPose(Pose.zero());

        boolean fieldCentric = true, lastY = false;
        double headingZero = 0;

        while (opModeInInit()) {
            telemetry.addLine("Ready. (Pods start holding their angle when you press start.)");
            telemetry.addData("Pose", follower.pose());
            telemetry.update();
        }

        while (opModeIsActive()) {
            if (gamepad1.y && !lastY) fieldCentric = !fieldCentric;
            lastY = gamepad1.y;
            if (gamepad1.dpad_up) headingZero = follower.pose().heading();

            double scale = 1.0 - (1.0 - SLOW) * gamepad1.right_trigger;
            double forward = shape(-gamepad1.left_stick_y) * scale;
            double left = shape(-gamepad1.left_stick_x) * scale;
            double turn = shape(-gamepad1.right_stick_x) * scale;

            if (fieldCentric) {
                double h = follower.pose().heading() - headingZero;
                double f = forward * Math.cos(-h) - left * Math.sin(-h);
                double l = forward * Math.sin(-h) + left * Math.cos(-h);
                forward = f;
                left = l;
            }

            follower.manual(new DrivePowers(forward, left, turn));
            follower.update();

            telemetry.addData("Mode", fieldCentric ? "FIELD centric" : "ROBOT centric");
            telemetry.addData("Pose", follower.pose());
            telemetry.update();
        }
        follower.stop();
    }

    private static double shape(double v) {
        if (Math.abs(v) < DEADBAND) return 0;
        v = (Math.abs(v) - DEADBAND) / (1 - DEADBAND) * Math.signum(v);
        return v * Math.abs(v);
    }
}
