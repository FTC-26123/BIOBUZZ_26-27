package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;

/** Noncritical, bounded 20 Hz diagnostic log; no disk I/O in the drive loop. */
public final class ControlLog {
    private static final int MAX_ROWS = 4000;
    private StringBuilder rows;
    private double lastTime = Double.NEGATIVE_INFINITY;
    private int count;
    private String label, status = "Off";
    public String status() { return status; }

    public void start(String mode) {
        if (!ControlExperiments.CSV_LOG) return;
        label = mode.replaceAll("[^a-zA-Z0-9_-]", "_");
        rows = new StringBuilder(65536);
        rows.append("time_s,x_in,y_in,heading_rad,vx_in_s,vy_in_s,omega_rad_s,turret_target_deg,turret_angle_deg,turret_rate_deg_s,turret_power,vision_fresh,vision_confidence,intercept_requested,flight_s,virtual_distance_in,flywheel_target_ticks_s,flywheel_actual_ticks_s,flywheel_power,battery_v,feed_stage,estimated_shots,boosting,predictive_duty,intercept_enabled,weighted_vision,anticipatory_feed,gain_schedule,auto_budget,bang_bang,voltage_compensation,camera_latency,odometry_fallback,turret_rate_ff\n");
        count = 0;
        lastTime = Double.NEGATIVE_INFINITY;
        status = "Recording";
    }

    public void sample(double now, Pose p, Velocity v, Turret t, Shooter s) {
        if (rows == null || count >= MAX_ROWS || !Double.isFinite(now) || now - lastTime < 0.05) return;
        lastTime = now;
        int mark = rows.length();
        try {
        count++;
        BallisticIntercept.Solution sol = t == null ? null : t.getIntercept();
        rows.append(now).append(',').append(p == null ? Double.NaN : p.x()).append(',')
                .append(p == null ? Double.NaN : p.y()).append(',').append(p == null ? Double.NaN : p.heading()).append(',')
                .append(v == null ? Double.NaN : v.vx).append(',').append(v == null ? Double.NaN : v.vy).append(',')
                .append(v == null ? Double.NaN : v.omega).append(',')
                .append(t == null ? Double.NaN : t.getTargetDegrees()).append(',')
                .append(t == null ? Double.NaN : t.getAngleDegrees()).append(',')
                .append(t == null ? Double.NaN : t.getSpeedDegreesPerSecond()).append(',')
                .append(t == null ? Double.NaN : t.getPower()).append(',')
                .append(t != null && t.isVisionFresh()).append(',').append(t == null ? Double.NaN : t.getVisionConfidence()).append(',')
                .append(t != null && t.isInterceptRequested()).append(',')
                .append(sol == null ? Double.NaN : sol.flightSec).append(',').append(sol == null ? Double.NaN : sol.equivalentDistanceIn).append(',')
                .append(s.getTargetLaunchPower()).append(',').append(s.getLastSpeed()).append(',').append(s.getLastPower()).append(',')
                .append(s.getBatteryVoltage()).append(',').append(s.getFeedStage()).append(',').append(s.getShotCount()).append(',')
                .append(s.isBoosting()).append(',').append(s.getPredictiveDuty()).append(',')
                .append(ControlExperiments.BALLISTIC_INTERCEPT).append(',').append(ControlExperiments.WEIGHTED_VISION).append(',')
                .append(ControlExperiments.PREDICTIVE_RECOVERY).append(',').append(ControlExperiments.GAIN_SCHEDULING).append(',')
                .append(ControlExperiments.ADAPTIVE_AUTO_BUDGET).append(',').append(Shooter.BANG_BANG).append(',')
                .append(Shooter.VOLTAGE_COMPENSATION).append(',').append(ControlExperiments.COMPENSATE_CAMERA_LATENCY).append(',')
                .append(ControlExperiments.ODOMETRY_FALLBACK).append(',').append(ControlExperiments.TURRET_RATE_FEEDFORWARD).append('\n');
        } catch (RuntimeException ex) {
            rows.setLength(mark);
            status = "Recording (sample skipped)";
        }
    }

    /** Call only after all motors have stopped. Failure cannot interrupt the robot or subsequent matches. */
    public void close() {
        if (rows == null) return;
        String data = rows.toString();
        rows = null;
        try {
            File dir = new File("/sdcard/FIRST/control-logs");
            if (!dir.exists() && !dir.mkdirs()) throw new java.io.IOException("Cannot create control-logs");
            File file = File.createTempFile(label + "-", ".csv", dir);
            try (Writer out = new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8)) {
                out.write(data);
            }
            status = "Saved " + file.getName();
        } catch (Exception e) {
            status = "Log failed: " + e.getClass().getSimpleName();
        }
    }
}
