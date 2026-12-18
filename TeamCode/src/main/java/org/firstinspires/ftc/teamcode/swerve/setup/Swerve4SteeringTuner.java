package org.firstinspires.ftc.teamcode.swerve.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.swerve.AxonSwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SteeringGains;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;

/**
 * Step 4, robot ON THE FLOOR (real friction), drive motors stay off.
 * Every STEP_PERIOD s all pods step between +90° and -90° (a 180° move, the worst case is 90° in
 * use, so this is a hard test). Tune with gamepad 1:
 *   dpad up/down    = select gain
 *   dpad right/left = increase/decrease it
 *   A               = pause/resume stepping
 * Goal: fast, overshoot under ~5°, settles inside tolerance. Usual order: kS until pods just reach
 * the target, then kP up until it overshoots, then kD to remove the overshoot.
 */
@TeleOp(name = "Swerve 4: Steering Tuner", group = "Swerve Setup")
public class Swerve4SteeringTuner extends LinearOpMode {
    static final double STEP_PERIOD = 1.5;
    static final String[] NAMES = {"kP", "kD", "kS", "kI"};

    @Override
    public void runOpMode() {
        SwerveDrivetrain drive = Constants.drivetrain(hardwareMap);
        SteeringGains g = SwerveDrivetrain.steeringGains();
        int n = drive.modules.length;

        int sel = 0;
        boolean running = true;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastA = false;
        double target = Math.PI / 2;
        double[] overshoot = new double[n], settle = new double[n], lastOutside = new double[n];
        double[] reportOvershoot = new double[n], reportSettle = new double[n];
        ElapsedTime stepTimer = new ElapsedTime();

        telemetry.addLine("Robot ON THE FLOOR. Pods will swing +/-90°. Hands clear.");
        telemetry.update();
        waitForStart();
        stepTimer.reset();

        while (opModeIsActive()) {
            // ---- gamepad ----
            if (gamepad1.dpad_up && !lastUp) sel = (sel + NAMES.length - 1) % NAMES.length;
            if (gamepad1.dpad_down && !lastDown) sel = (sel + 1) % NAMES.length;
            int dir = (gamepad1.dpad_right && !lastRight) ? 1 : (gamepad1.dpad_left && !lastLeft) ? -1 : 0;
            if (gamepad1.a && !lastA) running = !running;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right; lastA = gamepad1.a;

            if (dir != 0) {
                double f = dir > 0 ? 1.15 : 1 / 1.15;
                switch (sel) {
                    case 0: g.kP *= f; break;
                    case 1: g.kD = g.kD == 0 && dir > 0 ? 0.005 : g.kD * f; break;
                    case 2: g.kS = Math.max(0, g.kS + 0.005 * dir); break;
                    case 3: g.kI = g.kI == 0 && dir > 0 ? 0.05 : g.kI * f; break;
                }
            }

            // ---- stepping ----
            if (running && stepTimer.seconds() > STEP_PERIOD) {
                target = -target;
                stepTimer.reset();
                for (int i = 0; i < n; i++) {
                    reportOvershoot[i] = overshoot[i];
                    reportSettle[i] = settle[i];
                    overshoot[i] = 0;
                    lastOutside[i] = 0;
                }
            }
            double sign = Math.signum(target);
            for (int i = 0; i < n; i++) {
                AxonSwerveModule m = drive.modules[i];
                m.setExactTarget(target);
                double err = m.getAngleError();
                overshoot[i] = Math.max(overshoot[i], -sign * err);
                if (Math.abs(err) > g.toleranceRad * 2) lastOutside[i] = stepTimer.seconds();
                settle[i] = lastOutside[i];
            }
            drive.update();

            // ---- telemetry ----
            for (int k = 0; k < NAMES.length; k++) {
                double val = k == 0 ? g.kP : k == 1 ? g.kD : k == 2 ? g.kS : g.kI;
                telemetry.addLine(String.format("%s %s = %.4f", k == sel ? ">>" : "  ", NAMES[k], val));
            }
            telemetry.addData("Stepping", running ? "ON (A to pause)" : "PAUSED");
            for (int i = 0; i < n; i++) {
                AxonSwerveModule m = drive.modules[i];
                telemetry.addData(m.name(), "err %5.1f° | last step: overshoot %.1f°, settled %.2fs",
                        Math.toDegrees(m.getAngleError()), Math.toDegrees(reportOvershoot[i]), reportSettle[i]);
            }
            telemetry.addLine(String.format("Paste into Constants: driveConfig.steering.pidfs(%.4f, %.4f, %.4f, %.4f);",
                    g.kP, g.kI, g.kD, g.kS));
            telemetry.update();
        }
        drive.shutdown();
    }
}
