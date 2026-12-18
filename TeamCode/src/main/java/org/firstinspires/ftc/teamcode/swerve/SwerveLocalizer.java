package org.firstinspires.ftc.teamcode.swerve;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Pedro Pathing v3 {@link Localizer} that needs no odometry pods: it uses the swerve modules
 * themselves (drive motor encoder distance + Axon module angle) for translation and the hub IMU
 * for heading.
 *
 * Accuracy is lower than dead wheels (drive wheels slip under hard acceleration), so keep
 * Pedro's max power/acceleration reasonable and calibrate inchesPerTick with "Swerve 5".
 *
 * Every update() also runs the steering loop of the active {@link SwerveDrivetrain}, so CR
 * servos keep steering even in Pedro tuners that don't call drive() every loop.
 */
public class SwerveLocalizer implements Localizer {

    public static class Config {
        public String imuName = "imu";
        public RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        /** Inches the wheel rolls per drive encoder tick (wheel circumference / ticks per wheel rev). */
        public double inchesPerTick = 0.01;
        /** If false, heading also comes from the wheels (worse, but works without an IMU). */
        public boolean useImu = true;
    }

    private final AxonSwerveModule[] modules;
    private final IMU imu;
    private final Config config;

    private final int[] lastTicks;
    private final double[] lastAngles;
    private double lastImuYaw;
    private long lastNanos;

    private Pose pose = Pose.zero();
    private Velocity velocity = Velocity.zero();
    private MotionState state = MotionState.ofVelocity(Pose.zero(), Velocity.zero());

    public SwerveLocalizer(HardwareMap hw, Config config, SwerveModuleConfig... moduleConfigs) {
        this.config = config;

        // A drivetrain left over from a previous OpMode must not be steered by this localizer.
        // Pedro builds the localizer before the drivetrain, so the new drivetrain becomes active after this.
        SwerveDrivetrain.clearActive();

        modules = new AxonSwerveModule[moduleConfigs.length];
        for (int i = 0; i < moduleConfigs.length; i++) {
            modules[i] = new AxonSwerveModule(hw, moduleConfigs[i], false);
        }

        if (config.useImu) {
            imu = hw.get(IMU.class, config.imuName);
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(config.logoDirection, config.usbDirection)));
        } else {
            imu = null;
        }

        lastTicks = new int[modules.length];
        lastAngles = new double[modules.length];
        resetReferences();
    }

    private void resetReferences() {
        for (int i = 0; i < modules.length; i++) {
            modules[i].read();
            lastTicks[i] = modules[i].getDriveTicks();
            lastAngles[i] = modules[i].getAngle();
        }
        lastImuYaw = readImuYaw();
        lastNanos = System.nanoTime();
    }

    private double readImuYaw() {
        return imu == null ? 0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        SwerveDrivetrain drive = SwerveDrivetrain.active();
        if (drive != null) drive.update();

        long now = System.nanoTime();
        double dt = Math.max((now - lastNanos) / 1e9, 1e-4);
        lastNanos = now;

        // Robot-frame displacement of each wheel since the last update.
        int n = modules.length;
        double[] dx = new double[n], dy = new double[n];
        for (int i = 0; i < n; i++) {
            AxonSwerveModule m = modules[i];
            m.read();
            int ticks = m.getDriveTicks();
            double dist = (ticks - lastTicks[i]) * config.inchesPerTick;
            // Average old and new module angle (handles the wheel turning during the loop).
            double a = lastAngles[i] + AxonSwerveModule.wrap(m.getAngle() - lastAngles[i]) / 2;
            dx[i] = dist * Math.cos(a);
            dy[i] = dist * Math.sin(a);
            lastTicks[i] = ticks;
            lastAngles[i] = m.getAngle();
        }

        // Rigid body: wheel i moves (dX - dTheta * y_i, dY + dTheta * x_i).
        double dTheta;
        if (imu != null) {
            double yaw = readImuYaw();
            dTheta = AxonSwerveModule.wrap(yaw - lastImuYaw);
            lastImuYaw = yaw;
        } else {
            // Least squares for dTheta from the wheels, about the module centroid.
            double cx = 0, cy = 0;
            for (AxonSwerveModule m : modules) { cx += m.config.x / n; cy += m.config.y / n; }
            double mdx = 0, mdy = 0;
            for (int i = 0; i < n; i++) { mdx += dx[i] / n; mdy += dy[i] / n; }
            double num = 0, den = 0;
            for (int i = 0; i < n; i++) {
                double rx = modules[i].config.x - cx, ry = modules[i].config.y - cy;
                num += rx * (dy[i] - mdy) - ry * (dx[i] - mdx);
                den += rx * rx + ry * ry;
            }
            dTheta = den > 0 ? num / den : 0;
        }

        double rdx = 0, rdy = 0;
        for (int i = 0; i < n; i++) {
            rdx += (dx[i] + dTheta * modules[i].config.y) / n;
            rdy += (dy[i] - dTheta * modules[i].config.x) / n;
        }

        // Constant-curvature (pose exponential) integration into the field frame.
        double s, c;
        if (Math.abs(dTheta) < 1e-6) {
            s = 1 - dTheta * dTheta / 6;
            c = dTheta / 2;
        } else {
            s = Math.sin(dTheta) / dTheta;
            c = (1 - Math.cos(dTheta)) / dTheta;
        }
        double localX = s * rdx - c * rdy;
        double localY = c * rdx + s * rdy;
        double h = pose.heading();
        double fieldDx = localX * Math.cos(h) - localY * Math.sin(h);
        double fieldDy = localX * Math.sin(h) + localY * Math.cos(h);

        pose = new Pose(pose.x() + fieldDx, pose.y() + fieldDy, pose.heading() + dTheta);
        velocity = new Velocity(fieldDx / dt, fieldDy / dt, dTheta / dt);
        state = MotionState.ofVelocity(pose, velocity);
    }

    @Override
    public void setPose(Pose p) {
        pose = p;
        state = MotionState.ofVelocity(p, velocity);
        resetReferences();
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void reset() {
        if (imu != null) imu.resetYaw();
        velocity = Velocity.zero();
        setPose(Pose.zero());
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("pose", pose.toString());
        map.put("velocity", velocity.toString());
        for (int i = 0; i < modules.length; i++) {
            map.put(modules[i].name() + " ticks", lastTicks[i]);
        }
        return map;
    }
}
