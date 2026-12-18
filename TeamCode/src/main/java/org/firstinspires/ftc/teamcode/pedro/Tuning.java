package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro AutoTune procedures for the swerve. Do the "Swerve Setup" OpModes first (see Constants).
 * Localizer is always constructed before the drivetrain inside these procedures, which is what
 * SwerveLocalizer needs to keep the CR servos steering between drive() calls.
 */
public class Tuning {
    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer, Constants::algorithm);
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }
}
