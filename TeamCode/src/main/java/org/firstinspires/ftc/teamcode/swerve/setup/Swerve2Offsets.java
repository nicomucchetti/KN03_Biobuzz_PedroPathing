package org.firstinspires.ftc.teamcode.swerve.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.swerve.AxonSwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveCalibration;
import org.firstinspires.ftc.teamcode.swerve.SwerveModuleConfig;

import java.util.Properties;

/**
 * Step 2 (after step 1 is saved). Nothing moves.
 * By hand, point every wheel straight FORWARD (use a straight edge along the wheels), then press A.
 * Don't worry which way each wheel's bevel gear faces: step 3 fixes any wheel that drives backwards.
 */
@TeleOp(name = "Swerve 2: Offsets", group = "Swerve Setup")
public class Swerve2Offsets extends LinearOpMode {
    @Override
    public void runOpMode() {
        SwerveCalibration.apply(Constants.modules(), null);
        SwerveModuleConfig[] cfgs = Constants.modules();
        AxonSwerveModule[] mods = new AxonSwerveModule[cfgs.length];
        for (int i = 0; i < cfgs.length; i++) mods[i] = new AxonSwerveModule(hardwareMap, cfgs[i]);

        double[] captured = null;
        while (!isStopRequested()) {
            for (AxonSwerveModule m : mods) m.stop();   // servos off so wheels turn freely by hand

            if (gamepad1.a && captured == null) {
                captured = new double[mods.length];
                Properties p = SwerveCalibration.load();
                for (int i = 0; i < mods.length; i++) {
                    captured[i] = mods[i].getRawAngle();
                    SwerveCalibration.put(p, cfgs[i].name + ".offset", captured[i]);
                }
                SwerveCalibration.save(p);
            }
            if (gamepad1.b) captured = null;

            telemetry.addLine("Point every wheel FORWARD by hand, then press A. (B = redo)");
            for (AxonSwerveModule m : mods) {
                m.read();
                telemetry.addData(m.name(), "raw %.4f rad | angle with current offset %.1f°",
                        m.getRawAngle(), Math.toDegrees(m.getAngle()));
            }
            if (captured != null) {
                telemetry.addLine();
                telemetry.addLine("SAVED. Also paste into Constants:");
                for (int i = 0; i < mods.length; i++) {
                    telemetry.addLine(String.format("  %s: .offset(%.4f)", cfgs[i].name, captured[i]));
                }
                telemetry.addLine("Restart this OpMode to see the angles read ~0°.");
            }
            telemetry.update();
        }
    }
}
