package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * One swerve module: Axon MK2 in continuous (CR) mode steering, closed loop on the Axon's analog
 * feedback wire, plus a DC drive motor whose encoder is used for odometry.
 *
 * Sensors are read once in {@link #read()}; {@link #control(SteeringGains)} only uses those cached
 * readings, so it can safely run more than once per loop.
 */
public class AxonSwerveModule {
    public final SwerveModuleConfig config;

    private final AnalogInput encoder;
    private final DcMotorEx driveMotor;
    private final CRServo servo;        // null for a read-only (sensor) module

    // ---- sensor state (updated in read()) ----
    private double angle;               // rad, wrapped to (-pi, pi]
    private double angularVelocity;     // rad/s, filtered
    private int driveTicks;
    private long lastReadNanos = 0;
    private double readDt = 0;

    // ---- command state ----
    private double targetAngle;
    private double drivePower = 0;
    private boolean steeringEnabled = true;
    private double integral = 0;

    // ---- write caching ----
    private double lastServoPower = Double.NaN;
    private double lastDrivePower = Double.NaN;
    private static final double SERVO_WRITE_THRESHOLD = 0.003;
    private static final double MOTOR_WRITE_THRESHOLD = 0.005;

    /** Full module: drives the servo and motor. */
    public AxonSwerveModule(HardwareMap hw, SwerveModuleConfig config) {
        this(hw, config, true);
    }

    /**
     * @param controllable false = sensors only (used by the localizer, never writes to hardware
     *                     except to set the motor direction so encoder counts have the right sign)
     */
    public AxonSwerveModule(HardwareMap hw, SwerveModuleConfig config, boolean controllable) {
        this.config = config;
        this.encoder = hw.get(AnalogInput.class, config.encoderName);
        this.driveMotor = hw.get(DcMotorEx.class, config.motorName);
        driveMotor.setDirection(config.driveDirection);

        if (controllable) {
            servo = hw.get(CRServo.class, config.servoName);
            servo.setDirection(config.servoDirection);
            driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            writeServo(0);
            writeDrive(0);
        } else {
            servo = null;
        }

        read();
        angularVelocity = 0;
        targetAngle = angle;    // hold wherever the wheel is now, don't snap on enable
    }

    // =====================================================================================
    // Sensors
    // =====================================================================================

    /** Raw analog angle in [0, 2pi), with encoderReversed applied but no offset. */
    public double getRawAngle() {
        double range = config.maxVoltage - config.minVoltage;
        if (range <= 0) return 0;
        double v = (encoder.getVoltage() - config.minVoltage) / range;
        v = Math.max(0, Math.min(1, v));
        double a = v * 2 * Math.PI;
        if (config.encoderReversed) a = 2 * Math.PI - a;
        return a % (2 * Math.PI);
    }

    public double getVoltage() {
        return encoder.getVoltage();
    }

    /** Reads the encoder and drive motor once. Call once per loop before control(). */
    public void read() {
        long now = System.nanoTime();
        double newAngle = wrap(getRawAngle() - config.angleOffsetRad);
        driveTicks = driveMotor.getCurrentPosition();

        if (lastReadNanos != 0) {
            readDt = (now - lastReadNanos) / 1e9;
            if (readDt > 1e-4) {
                double raw = wrap(newAngle - angle) / readDt;
                double f = SwerveDrivetrain.steeringGains().dFilter;
                angularVelocity = f * angularVelocity + (1 - f) * raw;
            }
        }
        lastReadNanos = now;
        angle = newAngle;
    }

    /** Module angle from the last read(), radians, 0 = forward, CCW positive. */
    public double getAngle() { return angle; }
    public double getAngularVelocity() { return angularVelocity; }
    public int getDriveTicks() { return driveTicks; }
    public double getTargetAngle() { return targetAngle; }
    public double getDrivePower() { return drivePower; }
    public double getAngleError() { return wrap(targetAngle - angle); }
    public String name() { return config.name; }
    public DcMotorEx driveMotor() { return driveMotor; }

    // =====================================================================================
    // Commands
    // =====================================================================================

    /**
     * Ask for a wheel direction and drive power. If the target is more than 90 degrees away, the
     * module goes to the opposite angle and drives backwards instead (never turns more than 90).
     */
    public void setDesiredState(double angleRad, double power) {
        double a = wrap(angleRad);
        if (Math.abs(wrap(a - angle)) > Math.PI / 2) {
            a = wrap(a + Math.PI);
            power = -power;
        }
        targetAngle = a;
        drivePower = power;
        steeringEnabled = true;
    }

    /** Steer to an exact angle, no 180-degree flip, drive off. Used by setup OpModes. */
    public void setExactTarget(double angleRad) {
        targetAngle = wrap(angleRad);
        drivePower = 0;
        steeringEnabled = true;
    }

    /** Keep the current target angle and set drive power. */
    public void setDrivePower(double power) {
        drivePower = power;
    }

    /** Stop the drive motor and stop actively steering (servo off). */
    public void idle() {
        drivePower = 0;
        steeringEnabled = false;
        targetAngle = angle;
        integral = 0;
    }

    /** Runs the steering controller and writes servo + drive powers. */
    public void control(SteeringGains g) {
        if (servo == null) return;

        double error = wrap(targetAngle - angle);
        double servoPower;
        if (!steeringEnabled || Math.abs(error) < g.toleranceRad) {
            servoPower = 0;
            integral = 0;
        } else {
            if (g.kI != 0 && readDt > 0) {
                integral = clip(integral + error * readDt, -0.5 / g.kI, 0.5 / g.kI);
            }
            // Derivative on measurement: no kick when the target jumps.
            servoPower = g.kP * error + g.kI * integral - g.kD * angularVelocity
                    + Math.signum(error) * g.kS;
        }
        writeServo(clip(servoPower, -g.maxPower, g.maxPower));

        double alignment = Math.max(0, Math.cos(error));
        writeDrive(drivePower * Math.pow(alignment, g.alignmentExponent));
    }

    /** Open loop servo power, for setup OpModes. Bypasses the controller. */
    public void setRawServoPower(double power) {
        if (servo == null) return;
        steeringEnabled = false;
        writeServo(clip(power, -1, 1));
    }

    /** Open loop drive power, for setup OpModes. Bypasses alignment scaling. */
    public void setRawDrivePower(double power) {
        drivePower = power;
        writeDrive(clip(power, -1, 1));
    }

    public void setBrake(boolean brake) {
        driveMotor.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void stop() {
        idle();
        writeServo(0);
        writeDrive(0);
    }

    public void resetDriveEncoder() {
        DcMotor.RunMode mode = driveMotor.getMode();
        driveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driveMotor.setMode(mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : mode);
        driveTicks = 0;
    }

    private void writeServo(double p) {
        if (Double.isNaN(p)) p = 0;
        if (Double.isNaN(lastServoPower) || Math.abs(p - lastServoPower) > SERVO_WRITE_THRESHOLD
                || (p == 0 && lastServoPower != 0)) {
            servo.setPower(p);
            lastServoPower = p;
        }
    }

    private void writeDrive(double p) {
        if (Double.isNaN(p)) p = 0;
        if (Double.isNaN(lastDrivePower) || Math.abs(p - lastDrivePower) > MOTOR_WRITE_THRESHOLD
                || (p == 0 && lastDrivePower != 0)) {
            driveMotor.setPower(p);
            lastDrivePower = p;
        }
    }

    public static double wrap(double a) {
        a %= 2 * Math.PI;
        if (a > Math.PI) a -= 2 * Math.PI;
        if (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
