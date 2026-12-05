package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayDeque;

// ═══════════════════════════════════════════════════════════════════════════════
// BangBangController.java — bang-bang velocity control for the shooter flywheel, full power in SHORT bursts.
//
//   more than FULL_TPS slow (spin-up, a ball hit)  -> FULL power until back within FULL_TPS
//   a little slow (0 .. FULL_TPS)                  -> FULL power for PULSE_MS, then HOLD power
//                                                     (kS + kV * target). Still slow after REST_MS -> next burst.
//   at or a little above target (0 .. OVER_TPS)    -> LOW_SCALE x HOLD power (drifts down slowly)
//   more than OVER_TPS fast                        -> 0 (coasts down quickly)
//   only 0 .. BURST_MIN_TPS slow                   -> HOLD power, no burst (2026-12-04: bursts overshot)
//   FULL > STALL_MS and still under half speed     -> STALL: power 0 until R2 is released (jammed ball)
//   NOT SHOOTING (setShooting(false)): "FULL" is capped at IDLE_MAX_SCALE x HOLD power, so a bad speed reading
//   cannot race the wheel (2026-12-03: loose encoder signal read ~0 while the wheel spun fast).
//
// Why bursts (2026-12-03): plain bang-bang gave full power for as long as the wheel read slow. TeleOp's loop is
// slow, so one full-power loop overshot the wheel; at 0.9 x hold power above target the heavy wheel then took a
// long time to come back down ("goes crazy fast for a while"), and the on/off torque shook the turret.
// No PID: kS / kV from FlywheelController are only used for the HOLD power.
//
// Tune with "Test: Bang-Bang Shooter" (dpad R/L = PULSE_MS), then copy the values below.
//   Ripple big / wheel overshoots -> lower PULSE_MS.   Wheel sits under target -> raise PULSE_MS.
// Same methods as FlywheelController, so TeleOp can use either one.
// SPEED comes from a REV Through Bore read by POSITION (see SENSOR_COUNTS_PER_REV below), not getVelocity().
// "Test: Shooter Tuner" (PIDF) still reads motor.getVelocity() and does NOT work with the Through Bore.
// ═══════════════════════════════════════════════════════════════════════════════
public class BangBangController {

    public static double HIGH_POWER = 1.0;
    public static double FULL_TPS = 40;   // more than this slow = full power, no time limit (spin-up / ball)
    public static double PULSE_MS = 40;   // a little slow = full power this long, then hold power
    public static double REST_MS = 150;   // hold power this long after a burst before the next one may start
    public static double LOW_SCALE = 0.9; // at / a little above target = this x hold power
    public static double OVER_TPS = 40;   // more than this fast = 0 power (coast down)
    public static double FAULT_TPS = 100; // speed reads below -this = reading is backwards: power 0 (safety)
    // NOT SHOOTING: power never above this x hold power (not full power). Hold power alone settles at target, so
    // this still reaches target, just slower; with a bad speed reading the wheel tops out ~this x target instead
    // of racing at full power. Spin-up too slow -> raise it. setShooting(true) = full power allowed.
    public static double IDLE_MAX_SCALE = 1.25;
    // BURST DEADBAND (2026-12-04 logs): a burst lasts a whole loop (~40 ms, up to 90), so bursting when only
    // 2-15 slow overshot the wheel +15..+42 at the kick. Slow by BURST_MIN_TPS or less = HOLD power only.
    // Wheel sits a little under target -> lower it. Still overshoots -> raise it.
    public static double BURST_MIN_TPS = 15;
    // STALL CUTOFF (2026-12-04 logs: a jam held FULL power on a stopped wheel for 4.7 s, battery 12.3 -> 10.4 V).
    // FULL for more than STALL_MS while the speed is still under STALL_FRACTION x target = jammed: power 0
    // until R2 is released. A normal spin-up passes 60% of target in 1.2-1.5 s at the idle cap, faster at full.
    public static double STALL_MS = 1500;
    public static double STALL_FRACTION = 0.5;
    public static final double READY_TPS = FlywheelController.READY_TPS;

    // ── SPEED SENSOR: REV Through Bore on the shooter shaft (1:1 with the motor), plugged into the "ls" encoder
    // port (2026-12-03; the motor's own encoder gave bad readings). It counts 8192 per turn, so at shooting speed
    // the hub's getVelocity() overflows (max 32767). Speed is worked out from the POSITION count instead and
    // converted to the OLD motor-encoder units (28 per turn), so every tuned number (kS, kV, targets, READY_TPS,
    // FULL_TPS...) stays the same. Spin the wheel forward by hand: "actual" must go UP. Negative -> ENCODER_SIGN = -1.
    public static double SENSOR_COUNTS_PER_REV = 8192; // REV Through Bore
    public static double OLD_TICKS_PER_REV = 28;       // bare motor encoder the numbers were tuned with
    public static double ENCODER_SIGN = 1;             // -1 if forward reads negative
    // SPEED WINDOW: not shooting = speed over the last IDLE_WINDOW_MS (steady: loop-timing wobble matters less,
    // READY does not flicker). Shooting (setShooting(true)) = over ONE loop (fastest reaction to a ball hit).
    public static double IDLE_WINDOW_MS = 100;

    private final DcMotorEx motor;
    private static final class Sample {
        final double ms; final int pos;
        Sample(double ms, int pos) { this.ms = ms; this.pos = pos; }
    }
    private final ArrayDeque<Sample> samples = new ArrayDeque<>(); // recent position reads, oldest first
    private final long startNs = System.nanoTime();
    private double target = 0;
    private double velocity = 0;
    private double power = 0;
    private double burstStartMs = -1; // when the current short burst started, -1 = none
    private boolean shooting = false; // false = power capped at IDLE_MAX_SCALE x hold power
    private double fullSinceMs = -1;  // when the current FULL stretch started, -1 = not in FULL
    private boolean stalled = false;  // STALL CUTOFF tripped: power 0 until setShooting(false) or target 0
    private String mode = "OFF";
    // ── DIAGNOSTICS (read only, for the log; they do not change what the controller does) ──
    private int rawPos = 0;           // last Through Bore count
    private double readMs = 0;        // how long getCurrentPosition() took (timestamp is taken BEFORE it)
    private double dtMs = 0;          // time between the two reads the speed was worked out from
    private double velOneLoop = 0;    // speed over one loop (what shooting uses)
    private double velWindow = 0;     // speed over IDLE_WINDOW_MS (what not-shooting uses)
    private double hold = 0;          // hold power from kS / kV this loop

    public BangBangController(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast when low, no braking shock
        motor.setPower(0);
    }

    public void setTarget(double ticksPerSec) { target = Math.max(0, ticksPerSec); }

    /** true while shooting (full power allowed). false = power capped at IDLE_MAX_SCALE x hold power. */
    public void setShooting(boolean shooting) {
        this.shooting = shooting;
        if (!shooting) stalled = false; // R2 released clears a stall
    }

    /** true = STALL CUTOFF tripped (wheel jammed): power is 0 until R2 is released. */
    public boolean isStalled() { return stalled; }

    /** Reads the velocity and sends the new power. Call once per loop. */
    public void update(double batteryVolts) {
        double nowMs = (System.nanoTime() - startNs) / 1e6;
        int pos = motor.getCurrentPosition();
        readMs = (System.nanoTime() - startNs) / 1e6 - nowMs;
        rawPos = pos;
        velocity = measure(pos, nowMs);
        power = step(velocity, batteryVolts, nowMs);
        motor.setPower(power);
    }

    /**
     * Speed in OLD motor-encoder ticks/s (see SENSOR_COUNTS_PER_REV) from this position read and an earlier one:
     * shooting = the previous loop's read, otherwise the oldest read within IDLE_WINDOW_MS (at least one loop back).
     * First call = 0. Public so it can be checked without hardware.
     */
    public double measure(int pos, double nowMs) {
        Sample last = samples.peekLast();
        if (last != null && nowMs <= last.ms) return velocity; // same timestamp: keep the last value
        samples.addLast(new Sample(nowMs, pos));
        // Keep reads inside the idle window, but always the newest two (slow loop: still one loop back).
        while (samples.size() > 2 && nowMs - samples.peekFirst().ms > IDLE_WINDOW_MS) samples.removeFirst();
        if (samples.size() < 2) { velOneLoop = velWindow = 0; dtMs = 0; return 0; }
        Sample win = null;
        for (Sample s : samples) { // oldest first: the first one inside the window
            if (s != samples.peekLast() && nowMs - s.ms <= IDLE_WINDOW_MS) { win = s; break; }
        }
        if (win == null) win = last; // loop slower than the window: one loop back
        // Both speeds are worked out every loop (for the log); shooting uses one loop back, otherwise the window.
        velOneLoop = speed(pos, nowMs, last);
        velWindow = speed(pos, nowMs, win);
        Sample ref = shooting ? last : win;
        dtMs = nowMs - ref.ms;
        return shooting ? velOneLoop : velWindow;
    }

    private static double speed(int pos, double nowMs, Sample ref) {
        int delta = pos - ref.pos; // int subtraction also survives the counter wrapping around
        return ENCODER_SIGN * delta / ((nowMs - ref.ms) / 1000.0) * OLD_TICKS_PER_REV / SENSOR_COUNTS_PER_REV;
    }

    /** The control law with its burst timer. nowMs = any clock in ms (passed in so it can be checked without hardware). */
    public double step(double velocity, double batteryVolts, double nowMs) {
        if (target <= 0 || batteryVolts <= 0) { burstStartMs = -1; fullSinceMs = -1; stalled = false; mode = "OFF"; return 0; }
        if (stalled) { burstStartMs = -1; fullSinceMs = -1; mode = "STALL: JAMMED? RELEASE R2"; return 0; }
        // SAFETY: speed reads clearly NEGATIVE while we push forward = the reading is backwards (wrong encoder
        // cable / port, or something else reversing "ls"). Bang-bang would give full power forever and the wheel
        // runs away. Cut power until the reading makes sense again.
        if (velocity < -FAULT_TPS) { burstStartMs = -1; fullSinceMs = -1; mode = "FAULT: SPEED READS NEGATIVE"; return 0; }
        double err = target - velocity; // + = slow
        hold = Math.max(0, Math.min(1, (FlywheelController.kS + FlywheelController.kV * target) / batteryVolts));
        double high = shooting ? HIGH_POWER : Math.min(HIGH_POWER, IDLE_MAX_SCALE * hold);
        String capped = shooting ? "" : " (idle cap)";
        if (err > FULL_TPS) {
            burstStartMs = -1;
            if (fullSinceMs < 0) fullSinceMs = nowMs;
            // Only uncapped (R2 held) can stall-trip: capped power is too low to cook the motor.
            if (shooting && nowMs - fullSinceMs > STALL_MS && velocity < STALL_FRACTION * target) {
                stalled = true;
                fullSinceMs = -1;
                mode = "STALL: JAMMED? RELEASE R2";
                return 0;
            }
            mode = "FULL" + capped;
            return high;
        }
        fullSinceMs = -1;
        if (err <= BURST_MIN_TPS && err > 0) { burstStartMs = -1; mode = "HOLD"; return hold; } // deadband
        if (err > 0) {
            if (burstStartMs < 0 || nowMs - burstStartMs >= PULSE_MS + REST_MS) burstStartMs = nowMs;
            boolean inBurst = nowMs - burstStartMs < PULSE_MS;
            mode = inBurst ? "BURST" + capped : "HOLD";
            return inBurst ? high : hold;
        }
        burstStartMs = -1;
        if (err < -OVER_TPS) { mode = "COAST"; return 0; }
        mode = "LOW";
        return LOW_SCALE * hold;
    }

    public void stop() {
        target = 0;
        power = 0;
        burstStartMs = -1;
        fullSinceMs = -1;
        stalled = false;
        mode = "OFF";
        motor.setPower(0);
    }

    public double getTarget() { return target; }
    public double getVelocity() { return velocity; }
    public double getPower() { return power; }
    /** + = slower than target. */
    public double getError() { return target - velocity; }
    /** What the last update did: OFF, FULL, BURST, HOLD, LOW, COAST or FAULT (telemetry). */
    public String getMode() { return mode; }
    /** Mode as a number for the log: 0 OFF, 1 FULL, 2 BURST, 3 HOLD, 4 LOW, 5 COAST, 6 FAULT, 7 STALL (+10 = idle cap). */
    public int getModeCode() {
        int c = mode.startsWith("FULL") ? 1 : mode.startsWith("BURST") ? 2 : mode.equals("HOLD") ? 3
                : mode.equals("LOW") ? 4 : mode.equals("COAST") ? 5 : mode.startsWith("FAULT") ? 6
                : mode.startsWith("STALL") ? 7 : 0;
        return mode.endsWith("(idle cap)") ? c + 10 : c;
    }
    // Diagnostics (see DIAGNOSTICS above).
    public int getRawPos() { return rawPos; }
    public double getReadMs() { return readMs; }
    public double getDtMs() { return dtMs; }
    public double getVelOneLoop() { return velOneLoop; }
    public double getVelWindow() { return velWindow; }
    public double getHold() { return hold; }
    public boolean isShooting() { return shooting; }
}
