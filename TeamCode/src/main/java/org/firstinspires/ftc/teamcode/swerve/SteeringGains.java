package org.firstinspires.ftc.teamcode.swerve;

/**
 * Steering controller gains shared by all modules. Error is in radians, output is CR servo power.
 * Fields are public and mutable so "Swerve 4: Steering Tuner" can change them live.
 */
public class SteeringGains {
    public double kP = 0.6;
    public double kI = 0.0;
    public double kD = 0.02;
    /** Static friction push, added in the direction of the error when outside the tolerance. */
    public double kS = 0.05;
    /** Inside this error the servo is turned off. */
    public double toleranceRad = Math.toRadians(1.5);
    public double maxPower = 1.0;
    /** 0 = raw derivative, closer to 1 = smoother (velocity low-pass filter). */
    public double dFilter = 0.5;
    /** Drive power is multiplied by cos(steering error)^alignmentExponent, so misaligned wheels don't push sideways. */
    public double alignmentExponent = 2.0;

    public SteeringGains pidfs(double kP, double kI, double kD, double kS) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        return this;
    }
}
