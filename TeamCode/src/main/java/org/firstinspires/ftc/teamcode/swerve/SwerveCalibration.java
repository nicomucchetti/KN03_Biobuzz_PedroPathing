package org.firstinspires.ftc.teamcode.swerve;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Properties;

/**
 * Calibration values measured by the "Swerve N: ..." setup OpModes, saved on the Control Hub
 * (FIRST/settings/swerve_calibration.properties). When present they override the defaults in
 * Constants, so you don't have to redeploy after calibrating. The setup OpModes also print the
 * values so you can paste them into Constants (recommended before competition).
 *
 * Delete the file with "Swerve 0: Clear Calibration" to go back to Constants values.
 */
public final class SwerveCalibration {
    private static final String FILE_NAME = "swerve_calibration.properties";

    private SwerveCalibration() {}

    public static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    public static Properties load() {
        Properties p = new Properties();
        File f = file();
        if (!f.exists()) return p;
        try (InputStream in = new FileInputStream(f)) {
            p.load(in);
        } catch (Exception ignored) {
        }
        return p;
    }

    public static void save(Properties p) {
        try (OutputStream out = new FileOutputStream(file())) {
            p.store(out, "Swerve calibration");
        } catch (Exception e) {
            throw new RuntimeException("Could not save swerve calibration: " + e.getMessage(), e);
        }
    }

    public static boolean clear() {
        File f = file();
        return !f.exists() || f.delete();
    }

    /** Applies any saved values onto the module configs and localizer config (in place). */
    public static boolean apply(SwerveModuleConfig[] modules, SwerveLocalizer.Config localizer) {
        Properties p = load();
        if (p.isEmpty()) return false;
        for (SwerveModuleConfig m : modules) {
            m.angleOffsetRad = get(p, m.name + ".offset", m.angleOffsetRad);
            m.minVoltage = get(p, m.name + ".minV", m.minVoltage);
            m.maxVoltage = get(p, m.name + ".maxV", m.maxVoltage);
        }
        if (localizer != null) {
            localizer.inchesPerTick = get(p, "inchesPerTick", localizer.inchesPerTick);
        }
        return true;
    }

    public static void put(Properties p, String key, double value) {
        p.setProperty(key, Double.toString(value));
    }

    private static double get(Properties p, String key, double fallback) {
        String s = p.getProperty(key);
        if (s == null) return fallback;
        try {
            return Double.parseDouble(s);
        } catch (NumberFormatException e) {
            return fallback;
        }
    }
}
