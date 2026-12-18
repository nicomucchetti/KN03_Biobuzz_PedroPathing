package org.firstinspires.ftc.teamcode.swerve.setup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveCalibration;

import java.util.Properties;

/** Shows the saved swerve calibration. Press X then Y to delete it (Constants values are used again after a restart of the robot app). */
@TeleOp(name = "Swerve 0: Show / Clear Calibration", group = "Swerve Setup")
public class Swerve0ClearCalibration extends LinearOpMode {
    @Override
    public void runOpMode() {
        boolean armed = false;
        String status = "";
        while (!isStopRequested()) {
            if (gamepad1.x) armed = true;
            if (armed && gamepad1.y) {
                status = SwerveCalibration.clear() ? "Deleted. Restart the robot app." : "Could not delete the file.";
                armed = false;
            }
            Properties p = SwerveCalibration.load();
            telemetry.addData("File", SwerveCalibration.file().getAbsolutePath());
            if (p.isEmpty()) telemetry.addLine("(no saved calibration: Constants values are used)");
            for (String k : new java.util.TreeSet<>(p.stringPropertyNames())) {
                telemetry.addData(k, p.getProperty(k));
            }
            telemetry.addLine(armed ? "Press Y to DELETE" : "X then Y = delete saved calibration");
            telemetry.addLine(status);
            telemetry.update();
        }
    }
}
