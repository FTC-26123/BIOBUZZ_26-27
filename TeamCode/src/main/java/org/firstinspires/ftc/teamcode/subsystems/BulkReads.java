package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Turns on the SDK's AUTO bulk-read mode on every Control/Expansion Hub. Encoder positions, velocities and
 * digital inputs then come from one bulk read per hub instead of one hub round trip each, which makes every loop
 * faster (better position hold, faster velocity checks).
 *
 * <p>AUTO mode needs no per-loop call: the cache refreshes automatically the next time any value is read a second
 * time. Motor current (getCurrent) and I2C devices such as the Pinpoint are not part of bulk data and are unaffected.
 * Safe to call more than once; every subsystem init calls it so each OpMode gets it without extra code.
 *
 * <p>Uses reflection on purpose: the desktop simulator and check scripts compile this file without the REV hub
 * classes, and there it simply does nothing.
 */
public final class BulkReads {
    private BulkReads() {}

    public static void enable(HardwareMap hardwareMap) {
        configure(hardwareMap, "AUTO");
    }

    public static FrameCache manual(HardwareMap hardwareMap) {
        return configure(hardwareMap, "MANUAL");
    }

    public static final class FrameCache {
        private final java.lang.reflect.Method clear;
        private final java.util.List<Object> hubs;

        private FrameCache(java.lang.reflect.Method clear, java.util.List<Object> hubs) {
            this.clear = clear;
            this.hubs = hubs;
        }

        public void beginFrame() {
            for (Object hub : hubs) {
                try {
                    clear.invoke(hub);
                } catch (ReflectiveOperationException error) {
                    throw new IllegalStateException("Could not refresh REV bulk cache", error);
                }
            }
        }
    }

    @SuppressWarnings({"unchecked", "rawtypes"})
    private static FrameCache configure(HardwareMap hardwareMap, String cachingMode) {
        try {
            Class<?> lynx = Class.forName("com.qualcomm.hardware.lynx.LynxModule");
            Class modeClass = Class.forName("com.qualcomm.hardware.lynx.LynxModule$BulkCachingMode");
            Object mode = Enum.valueOf(modeClass, cachingMode);
            java.lang.reflect.Method setMode = lynx.getMethod("setBulkCachingMode", modeClass);
            java.lang.reflect.Method clear = lynx.getMethod("clearBulkCache");
            java.util.List<Object> configured = new java.util.ArrayList<>();
            Iterable<?> hubs = (Iterable<?>) hardwareMap.getClass().getMethod("getAll", Class.class)
                    .invoke(hardwareMap, lynx);
            for (Object hub : hubs) {
                setMode.invoke(hub, mode);
                configured.add(hub);
            }
            FrameCache frame = new FrameCache(clear, configured);
            frame.beginFrame();
            return frame;
        } catch (ReflectiveOperationException | LinkageError ignored) {
            // Legacy simulator fixtures may not include the REV SDK classes.
            return new FrameCache(null, java.util.Collections.emptyList());
        }
    }
}
