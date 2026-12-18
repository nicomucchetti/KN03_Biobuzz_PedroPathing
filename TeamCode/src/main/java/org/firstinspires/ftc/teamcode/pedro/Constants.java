package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.swerve.SwerveCalibration;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.swerve.SwerveLocalizer;
import org.firstinspires.ftc.teamcode.swerve.SwerveModuleConfig;

/**
 * Robot constants for Cassie: 4x coaxial swerve (Axon MK2 CR + analog wire, HD Hex drive),
 * module odometry + Control Hub IMU, Pedro Pathing v3 Foresight follower.
 *
 * Setup order (Driver Station, group "Swerve Setup"), wheels OFF THE GROUND unless noted:
 *   Swerve 1: Directions + Range   -> servoDirection, encoderReversed, min/max voltage
 *   Swerve 2: Offsets              -> angleOffsetRad (wheels pointed forward by hand)
 *   Swerve 3: Drive Directions     -> driveDirection
 *   Swerve 4: Steering Tuner       -> steering gains
 *   Swerve 5: Odometry Scale       -> inchesPerTick (ON THE FLOOR, push 48 in)
 * then the Pedro tuners from Tuning.java: Tests -> Localization Test, then Foresight Tuner.
 * Values measured by 1, 2 and 5 are saved on the hub and used automatically; paste the printed
 * values in here too.
 */
public class Constants {

    // =========================================================================================
    // Module geometry, from Cassie.step (steering bearing axes).
    // Pedro frame: +x forward, +y left, inches from the center of the four steering axes.
    //
    // ASSUMPTION: CAD +Y is the robot's front. The module pair 200 mm apart is the FRONT, the
    // pair 178 mm apart is the BACK. If the narrow pair is actually the front, swap the FRONT_*
    // and BACK_* half widths below.
    // =========================================================================================
    public static double FRONT_X = 4.03;            // 204.4 mm front-back between axes / 2
    public static double BACK_X = -4.03;
    public static double FRONT_HALF_WIDTH = 3.944;  // 200.3 mm / 2
    public static double BACK_HALF_WIDTH = 3.506;   // 178.1 mm / 2

    public static SwerveModuleConfig frontLeft = new SwerveModuleConfig(
            "frontLeft", "frontLeftM", "frontLeftS", "frontLeftE", FRONT_X, FRONT_HALF_WIDTH)
            .voltage(0.0, 3.3).offset(0.0)
            .encoderReversed(false)
            .servo(DcMotorSimple.Direction.FORWARD)
            .drive(DcMotorSimple.Direction.FORWARD);

    public static SwerveModuleConfig frontRight = new SwerveModuleConfig(
            "frontRight", "frontRightM", "frontRightS", "frontRightE", FRONT_X, -FRONT_HALF_WIDTH)
            .voltage(0.0, 3.3).offset(0.0)
            .encoderReversed(false)
            .servo(DcMotorSimple.Direction.FORWARD)
            .drive(DcMotorSimple.Direction.FORWARD);

    public static SwerveModuleConfig backLeft = new SwerveModuleConfig(
            "backLeft", "backLeftM", "backLeftS", "backLeftE", BACK_X, BACK_HALF_WIDTH)
            .voltage(0.0, 3.3).offset(0.0)
            .encoderReversed(false)
            .servo(DcMotorSimple.Direction.FORWARD)
            .drive(DcMotorSimple.Direction.FORWARD);

    public static SwerveModuleConfig backRight = new SwerveModuleConfig(
            "backRight", "backRightM", "backRightS", "backRightE", BACK_X, -BACK_HALF_WIDTH)
            .voltage(0.0, 3.3).offset(0.0)
            .encoderReversed(false)
            .servo(DcMotorSimple.Direction.FORWARD)
            .drive(DcMotorSimple.Direction.FORWARD);

    public static SwerveModuleConfig[] modules() {
        return new SwerveModuleConfig[]{frontLeft, frontRight, backLeft, backRight};
    }

    // =========================================================================================
    // Drivetrain + steering
    // =========================================================================================
    public static SwerveDrivetrain.Config driveConfig = new SwerveDrivetrain.Config();
    static {
        driveConfig.manualBrakeMode = true;
        driveConfig.voltageCompensation = false;
        driveConfig.xLockWhenIdle = false;
        // From "Swerve 4: Steering Tuner"
        driveConfig.steering.pidfs(0.6, 0.0, 0.02, 0.05);
        driveConfig.steering.toleranceRad = Math.toRadians(1.5);
    }

    // =========================================================================================
    // Localizer: drive encoders + module angles + Control Hub IMU
    // =========================================================================================
    public static SwerveLocalizer.Config localizerConfig = new SwerveLocalizer.Config();
    static {
        localizerConfig.imuName = "imu";
        // Check against how the Control Hub is mounted on the robot.
        localizerConfig.logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        localizerConfig.usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        // PLACEHOLDER until "Swerve 5: Odometry Scale" is run (wheel size / gearing not in the CAD export).
        localizerConfig.inchesPerTick = 0.01;
        localizerConfig.useImu = true;
    }

    // =========================================================================================
    // Foresight (path follower). PLACEHOLDERS, deliberately slow and soft:
    // run the Foresight Tuner from Tuning.java and replace this whole block with its output.
    // =========================================================================================
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                c.forwardTranslational.set(Controller.proportional(0.08));
                c.strafeTranslational.set(Controller.proportional(0.08));

                c.coast.set(Controller.proportionalFeedforward(0.0));
                c.brake.set(Controller.proportionalFeedforward(0.0));

                c.headingFeedback.set(Controller.proportional(0.8));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.0));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002, 0.002));

                c.maxAchievableForwardVelocity.set(40.0);
                c.maxAchievableStrafeVelocity.set(40.0);
                c.naturalForwardDeceleration.set(40.0);
                c.naturalStrafeDeceleration.set(40.0);
            }
    );

    // =========================================================================================
    // Factories
    // =========================================================================================
    private static void applyCalibration() {
        SwerveCalibration.apply(modules(), localizerConfig);
    }

    public static SwerveDrivetrain drivetrain(HardwareMap hw) {
        applyCalibration();
        return new SwerveDrivetrain(hw, driveConfig, modules());
    }

    public static SwerveLocalizer localizer(HardwareMap hw) {
        applyCalibration();
        return new SwerveLocalizer(hw, localizerConfig, modules());
    }

    public static Foresight algorithm() {
        return new Foresight(foresightConfig);
    }

    /** Localizer is built before the drivetrain on purpose (see SwerveLocalizer). */
    public static Follower createFollower(HardwareMap hw) {
        SwerveLocalizer localizer = localizer(hw);
        SwerveDrivetrain drivetrain = drivetrain(hw);
        return new Follower(localizer, drivetrain, algorithm());
    }
}
