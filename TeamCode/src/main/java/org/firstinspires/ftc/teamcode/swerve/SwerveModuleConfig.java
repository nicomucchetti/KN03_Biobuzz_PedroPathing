package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Hardware and geometry for one swerve module (Axon MK2 in CR mode + analog wire + drive motor).
 *
 * Frame used everywhere in the swerve package (same as Pedro):
 *   +x = robot forward, +y = robot left, angles CCW-positive seen from above, radians.
 *   Module angle 0 = wheel rolling the robot forward.
 */
public class SwerveModuleConfig {
    public String name;
    public String motorName;
    public String servoName;
    public String encoderName;

    /** Steering axis position relative to the robot center, inches. */
    public double x, y;

    /** Encoder angle (after encoderReversed is applied) when the wheel points forward. Set by "Swerve 2: Offsets". */
    public double angleOffsetRad = 0;

    /** Lowest / highest voltage the Axon analog wire reports. Set by "Swerve 1: Directions + Range". */
    public double minVoltage = 0.0;
    public double maxVoltage = 3.3;

    /** True if the encoder angle goes DOWN when the module turns CCW (seen from above). */
    public boolean encoderReversed = false;
    /** Set so positive servo power turns the module CCW (seen from above). */
    public DcMotorSimple.Direction servoDirection = DcMotorSimple.Direction.FORWARD;
    /** Set so positive drive power (wheel at angle 0) rolls the robot forward. */
    public DcMotorSimple.Direction driveDirection = DcMotorSimple.Direction.FORWARD;

    public SwerveModuleConfig(String name, String motorName, String servoName, String encoderName,
                              double x, double y) {
        this.name = name;
        this.motorName = motorName;
        this.servoName = servoName;
        this.encoderName = encoderName;
        this.x = x;
        this.y = y;
    }

    public SwerveModuleConfig offset(double rad) { angleOffsetRad = rad; return this; }
    public SwerveModuleConfig voltage(double min, double max) { minVoltage = min; maxVoltage = max; return this; }
    public SwerveModuleConfig encoderReversed(boolean r) { encoderReversed = r; return this; }
    public SwerveModuleConfig servo(DcMotorSimple.Direction d) { servoDirection = d; return this; }
    public SwerveModuleConfig drive(DcMotorSimple.Direction d) { driveDirection = d; return this; }
}
