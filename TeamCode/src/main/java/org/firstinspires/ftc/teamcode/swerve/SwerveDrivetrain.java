package org.firstinspires.ftc.teamcode.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Pedro Pathing v3 {@link Drivetrain} for coaxial swerve with Axon MK2 servos in CR mode.
 *
 * DrivePowers: forward (+x), strafe (+y = left), turn (+ = CCW), the same convention Pedro's
 * Follower and tuners use. Module positions come from each {@link SwerveModuleConfig}, so
 * non-rectangular layouts (our trapezoid) are handled exactly.
 *
 * IMPORTANT for CR servos: steering only runs when something calls {@link #drive}, {@link #update}
 * or {@link #stop}. The {@link SwerveLocalizer} calls {@link #update} on the active drivetrain every
 * loop, so the pods keep steering even in Pedro tuners that don't call drive() every loop.
 */
public class SwerveDrivetrain implements Drivetrain {

    public static class Config {
        /** Brake drive motors when driving manually (TeleOp) with zero input. Pedro autos always float. */
        public boolean manualBrakeMode = true;
        /** Scale powers by nominalVoltage / batteryVoltage. */
        public boolean voltageCompensation = false;
        public double nominalVoltage = 12.0;
        /** Below this |power| the drivetrain counts as "not moving" and keeps the wheel angles. */
        public double epsilon = 0.01;
        /** With zero input: point wheels in an X instead of keeping their angles. */
        public boolean xLockWhenIdle = false;
        public SteeringGains steering = new SteeringGains();
    }

    private static SteeringGains gains = new SteeringGains();
    private static SwerveDrivetrain active = null;

    public final AxonSwerveModule[] modules;
    private final Config config;
    private final VoltageSensor voltageSensor;
    /** Module positions divided by the largest radius, so turn = 1 gives speed 1 on the farthest wheel. */
    private final double[] nx, ny;

    private DrivePowers lastPowers = DrivePowers.zero();
    private double lastScale = 1;
    private Boolean brakeState = null;

    public SwerveDrivetrain(HardwareMap hw, Config config, SwerveModuleConfig... moduleConfigs) {
        this.config = config;
        gains = config.steering;

        // Bulk reads: one read per hub when every channel is read once per loop.
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            if (hub.getBulkCachingMode() == LynxModule.BulkCachingMode.OFF) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        modules = new AxonSwerveModule[moduleConfigs.length];
        nx = new double[moduleConfigs.length];
        ny = new double[moduleConfigs.length];
        double maxR = 1e-9;
        for (SwerveModuleConfig c : moduleConfigs) maxR = Math.max(maxR, Math.hypot(c.x, c.y));
        for (int i = 0; i < moduleConfigs.length; i++) {
            modules[i] = new AxonSwerveModule(hw, moduleConfigs[i]);
            nx[i] = moduleConfigs[i].x / maxR;
            ny[i] = moduleConfigs[i].y / maxR;
        }

        voltageSensor = hw.voltageSensor.iterator().next();
        setBrake(false);
        active = this;
    }

    /** The most recently created drivetrain (the one the localizer keeps steering). */
    public static SwerveDrivetrain active() { return active; }
    static void clearActive() { active = null; }
    public static SteeringGains steeringGains() { return gains; }

    // =====================================================================================
    // Kinematics
    // =====================================================================================

    /** Unnormalized module velocity vectors {vx, vy} (robot frame) for the given powers. */
    public double[][] moduleVectors(DrivePowers p) {
        double[][] v = new double[modules.length][2];
        for (int i = 0; i < modules.length; i++) {
            v[i][0] = p.forward() - p.turn() * ny[i];
            v[i][1] = p.strafe() + p.turn() * nx[i];
        }
        return v;
    }

    // =====================================================================================
    // Drivetrain interface
    // =====================================================================================

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        setBrake(manual && config.manualBrakeMode);
        lastPowers = powers;
        readSensors();

        double[][] v = moduleVectors(powers);
        double max = 1;
        for (double[] m : v) max = Math.max(max, Math.hypot(m[0], m[1]));
        double scale = 1.0 / max;
        if (config.voltageCompensation) {
            scale *= config.nominalVoltage / Math.max(voltageSensor.getVoltage(), 1.0);
        }
        lastScale = scale;

        boolean idle = Math.abs(powers.forward()) < config.epsilon
                && Math.abs(powers.strafe()) < config.epsilon
                && Math.abs(powers.turn()) < config.epsilon;

        for (int i = 0; i < modules.length; i++) {
            AxonSwerveModule m = modules[i];
            if (idle) {
                if (config.xLockWhenIdle) {
                    // Perpendicular to the turning direction: wheels form an X.
                    m.setDesiredState(Math.atan2(ny[i], nx[i]), 0);
                } else {
                    m.setDrivePower(0);   // keep the current target angle
                }
            } else {
                double speed = Math.hypot(v[i][0], v[i][1]);
                if (speed * scale < config.epsilon) {
                    m.setDrivePower(0);
                } else {
                    m.setDesiredState(Math.atan2(v[i][1], v[i][0]), Math.min(1, speed * scale));
                }
            }
            m.control(gains);
        }
    }

    /** Read sensors and run steering with the current targets. Safe to call every loop. */
    public void update() {
        readSensors();
        for (AxonSwerveModule m : modules) m.control(gains);
    }

    @Override
    public void stop() {
        stop(config.manualBrakeMode);
    }

    @Override
    public void stop(boolean brake) {
        setBrake(brake);
        lastPowers = DrivePowers.zero();
        readSensors();
        for (AxonSwerveModule m : modules) {
            m.setDrivePower(0);     // keep holding the current target angle
            m.control(gains);
        }
    }

    /** Turn everything off: drive motors and servos at 0, no steering hold. */
    public void shutdown() {
        for (AxonSwerveModule m : modules) m.stop();
    }

    /**
     * Largest t in [0, 1] such that current + t * delta keeps every module's power at or below 1.
     * Same idea as Pedro's Swerve, using our exact module positions.
     */
    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double[][] a = moduleVectors(current);
        double[][] b = moduleVectors(delta);
        double lambda = 1.0;
        for (int i = 0; i < a.length; i++) {
            double qa = b[i][0] * b[i][0] + b[i][1] * b[i][1];
            double qb = 2 * (a[i][0] * b[i][0] + a[i][1] * b[i][1]);
            double qc = a[i][0] * a[i][0] + a[i][1] * a[i][1] - 1;
            if (qa < 1e-12) continue;
            double disc = qb * qb - 4 * qa * qc;
            if (disc < 0) continue;
            double sq = Math.sqrt(disc);
            double t1 = (-qb - sq) / (2 * qa);
            double t2 = (-qb + sq) / (2 * qa);
            if (t1 >= 0 && t1 < lambda) lambda = t1;
            if (t2 >= 0 && t2 < lambda) lambda = t2;
        }
        return Math.max(0, Math.min(1, lambda));
    }

    /** Swerve can drive equally fast in any direction: ellipse between the measured maxima. */
    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        if (Math.abs(xRadius - yRadius) < 0.001) return xRadius;
        double c = Math.cos(theta), s = Math.sin(theta);
        return 1.0 / Math.sqrt((c * c) / (xRadius * xRadius) + (s * s) / (yRadius * yRadius));
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("forward", lastPowers.forward());
        map.put("strafe", lastPowers.strafe());
        map.put("turn", lastPowers.turn());
        map.put("powerScale", lastScale);
        for (AxonSwerveModule m : modules) {
            map.put(m.name(), String.format("angle %.1f° target %.1f° drive %.2f",
                    Math.toDegrees(m.getAngle()), Math.toDegrees(m.getTargetAngle()), m.getDrivePower()));
        }
        return map;
    }

    // =====================================================================================

    private long lastReadNanos = 0;

    /** Reads every module at most once per millisecond (drive() and update() can both run in one loop). */
    private void readSensors() {
        long now = System.nanoTime();
        if (now - lastReadNanos < 1_000_000L) return;
        lastReadNanos = now;
        for (AxonSwerveModule m : modules) m.read();
    }

    private void setBrake(boolean brake) {
        if (brakeState != null && brakeState == brake) return;
        brakeState = brake;
        for (AxonSwerveModule m : modules) m.setBrake(brake);
    }
}
