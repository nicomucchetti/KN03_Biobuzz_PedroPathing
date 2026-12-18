package org.firstinspires.ftc.teamcode.swerve.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.swerve.AxonSwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveCalibration;
import org.firstinspires.ftc.teamcode.swerve.SwerveModuleConfig;

import java.util.Properties;

/**
 * Step 1, wheels OFF THE GROUND.
 * Hold A: every servo gets +SPIN_POWER. Seen from ABOVE each pod must turn COUNTER-clockwise.
 *   - A pod turning clockwise: flip its servoDirection in Constants.
 *   - "travel" must go UP while A is held. If it goes down (and the pod turns CCW): flip encoderReversed.
 * Keep A held until every pod shows "range OK" (2+ full turns), then press X to save min/max voltage.
 */
@TeleOp(name = "Swerve 1: Directions + Range", group = "Swerve Setup")
public class Swerve1DirectionsRange extends LinearOpMode {
    static final double SPIN_POWER = 0.2;

    @Override
    public void runOpMode() {
        SwerveModuleConfig[] cfgs = Constants.modules();
        AxonSwerveModule[] mods = new AxonSwerveModule[cfgs.length];
        for (int i = 0; i < cfgs.length; i++) mods[i] = new AxonSwerveModule(hardwareMap, cfgs[i]);

        int n = mods.length;
        double[] minV = new double[n], maxV = new double[n], travel = new double[n], last = new double[n];
        java.util.Arrays.fill(minV, 99);
        java.util.Arrays.fill(maxV, -99);

        telemetry.addLine("Wheels OFF THE GROUND. Hold A to spin every pod.");
        telemetry.addLine("From ABOVE every pod must turn COUNTER-clockwise.");
        telemetry.update();
        waitForStart();

        for (int i = 0; i < n; i++) last[i] = mods[i].getRawAngle();
        boolean saved = false;

        while (opModeIsActive()) {
            boolean spin = gamepad1.a;
            for (int i = 0; i < n; i++) {
                AxonSwerveModule m = mods[i];
                m.setRawServoPower(spin ? SPIN_POWER : 0);
                m.setRawDrivePower(0);

                double v = m.getVoltage();
                minV[i] = Math.min(minV[i], v);
                maxV[i] = Math.max(maxV[i], v);
                double raw = m.getRawAngle();
                travel[i] += AxonSwerveModule.wrap(raw - last[i]);
                last[i] = raw;

                String dir;
                if (Math.abs(travel[i]) < Math.toRadians(30)) dir = "hold A";
                else if (travel[i] > 0) dir = "encoder OK";
                else dir = "travel NEGATIVE -> flip encoderReversed (if pod turns CCW)";
                String range = Math.abs(travel[i]) > 4 * Math.PI ? "range OK" : "keep spinning";
                telemetry.addData(m.name(), "travel %.0f° | %s | V %.3f..%.3f (%s)",
                        Math.toDegrees(travel[i]), dir, minV[i], maxV[i], range);
            }

            if (gamepad1.x && !saved) {
                Properties p = SwerveCalibration.load();
                for (int i = 0; i < n; i++) {
                    SwerveCalibration.put(p, cfgs[i].name + ".minV", minV[i]);
                    SwerveCalibration.put(p, cfgs[i].name + ".maxV", maxV[i]);
                }
                SwerveCalibration.save(p);
                saved = true;
            }

            telemetry.addLine();
            telemetry.addLine(saved ? "SAVED. Also paste into Constants:" : "Press X to save voltage ranges.");
            for (int i = 0; i < n; i++) {
                telemetry.addLine(String.format("  %s: .voltage(%.3f, %.3f)", cfgs[i].name, minV[i], maxV[i]));
            }
            telemetry.update();
        }
        for (AxonSwerveModule m : mods) m.stop();
    }
}
