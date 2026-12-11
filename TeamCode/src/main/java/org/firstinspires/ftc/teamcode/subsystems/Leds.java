package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Log;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * REV Blinkin LED driver, configured as "led" (a Servo port on the hub, type "REV Blinkin LED Driver").
 *
 * <p>FOUR LOOKS, ONE MEANING EACH, THE SAME IN EVERY OPMODE:
 * <table>
 *   <tr><td>RED</td><td>PROBLEM: something is wrong or cannot be done (fault, target in the turret's dead zone,
 *       feed jam, hardware missing, a test failed)</td></tr>
 *   <tr><td>YELLOW</td><td>WORKING: getting there (flywheel spinning up, turret turning / searching, tuning,
 *       moving)</td></tr>
 *   <tr><td>GREEN</td><td>READY: good to go (OK to shoot, on target, test passed, saved, all hardware found)</td></tr>
 *   <tr><td>WHITE flash</td><td>TIME: 30 s left (slow) / 10 s left (fast), for 2 s. Never hides RED.</td></tr>
 *   <tr><td>off</td><td>idle</td></tr>
 * </table>
 * A missing Blinkin never stops an OpMode: every call just does nothing. A pattern is only sent when it changes.
 */
public class Leds {
    public static final String DEVICE_NAME = "led";

    /** Master switch. false = the Blinkin is never touched. */
    public static boolean ENABLED = true;

    public enum Signal { OFF, WORKING, READY, PROBLEM }

    public static final BlinkinPattern PROBLEM = BlinkinPattern.RED;
    public static final BlinkinPattern WORKING = BlinkinPattern.YELLOW;
    public static final BlinkinPattern READY = BlinkinPattern.GREEN;
    public static final BlinkinPattern FIRST_WARNING = BlinkinPattern.HEARTBEAT_WHITE;
    public static final BlinkinPattern LAST_WARNING = BlinkinPattern.STROBE_WHITE;

    private RevBlinkinLedDriver blinkin;
    private BlinkinPattern current;
    private Signal signal = Signal.OFF;
    private String problem = "";

    /** Finds the Blinkin. @return true if it was found. */
    public boolean init(HardwareMap hardwareMap) {
        blinkin = null;
        current = null;
        if (!ENABLED) { problem = "off (Leds.ENABLED)"; return false; }
        try {
            blinkin = hardwareMap.get(RevBlinkinLedDriver.class, DEVICE_NAME);
            problem = "";
        } catch (Throwable e) {   // missing from the configuration, or no Blinkin class (simulator)
            Log.w("Leds", "Blinkin unavailable: " + e);
            blinkin = null;
            problem = "not found - check the configuration name \"" + DEVICE_NAME + "\"";
        }
        return blinkin != null;
    }

    public boolean isAvailable() { return blinkin != null; }

    /** PROBLEM beats READY beats WORKING; none of them = OFF. */
    public static Signal pick(boolean problem, boolean ready, boolean working) {
        return problem ? Signal.PROBLEM : ready ? Signal.READY : working ? Signal.WORKING : Signal.OFF;
    }

    /** Shows one of the four looks. */
    public void show(Signal s) {
        signal = s;
        set(patternOf(s));
    }

    /** Same, with the match-time warnings ({@code elapsedSec} of a {@code lengthSec} period). RED always wins. */
    public void show(Signal s, double elapsedSec, double lengthSec) {
        signal = s;
        BlinkinPattern warning = s == Signal.PROBLEM ? null : timeWarning(elapsedSec, lengthSec);
        set(warning != null ? warning : patternOf(s));
    }

    public void off() { show(Signal.OFF); }

    private static BlinkinPattern patternOf(Signal s) {
        switch (s) {
            case PROBLEM: return PROBLEM;
            case WORKING: return WORKING;
            case READY: return READY;
            default: return BlinkinPattern.BLACK;
        }
    }

    /** The time-warning pattern to show now, or null. */
    public static BlinkinPattern timeWarning(double elapsedSec, double lengthSec) {
        int w = MatchTime.warning(elapsedSec, lengthSec, true);
        return w == 2 ? LAST_WARNING : w == 1 ? FIRST_WARNING : null;
    }

    private void set(BlinkinPattern pattern) {
        if (blinkin == null || pattern == null || pattern == current) return;
        try {
            blinkin.setPattern(pattern);
            current = pattern;
        } catch (Throwable e) {
            Log.w("Leds", "setPattern failed: " + e);
        }
    }

    public Signal getSignal() { return signal; }

    public void addTelemetry(Telemetry telemetry) {
        String meaning;
        switch (signal) {
            case PROBLEM: meaning = "RED = problem"; break;
            case WORKING: meaning = "YELLOW = working on it"; break;
            case READY: meaning = "GREEN = ready"; break;
            default: meaning = "off = idle"; break;
        }
        telemetry.addData("LEDs", blinkin == null ? problem : meaning);
    }
}
