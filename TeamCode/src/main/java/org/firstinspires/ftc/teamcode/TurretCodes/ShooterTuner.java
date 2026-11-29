package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

// ═══════════════════════════════════════════════════════════════════════════════
// ShooterTuner.java — finds kS / kV / kP for FlywheelController, then lets you test them with real balls.
//
// STEP 1 — FEEDFORWARD (automatic, PLAY without holding X). About 1 minute; a very heavy wheel takes up to 3.
//   Runs the motor OPEN LOOP (RUN_WITHOUT_ENCODER) at 0.2, 0.35 ... 1.0 power. At each step it waits until the
//   wheel has STOPPED speeding up (two 1 s averages in a row within SETTLED_TPS), then uses that last 1 s
//   average of velocity AND battery voltage. A straight-line fit of (power x battery volts) against velocity
//   gives kS (the intercept) and kV (the slope).
//   Nothing is changed until you press A on the result screen, and only if the fit is good.
//   STOP at any time = nothing changed.
//   Robot on the ground or blocks, nothing touching the wheel, no balls loaded.
//
// STEP 2 — LIVE TUNING (gamepad 1). Hold X while pressing PLAY to skip step 1 and start here
// with the values in FlywheelController.
//   A            = flywheel on / off
//   dpad up/down = target +/- 50 ticks/s (dpad up = a small spin-up that measures spin-up time and overshoot)
//   dpad right/left = kP x1.25 / ÷1.25
//   RB / LB      = kV +1% / -1%
//   R2 (hold)    = feed balls (intake li/ri + blocker). Like TeleOp, the feed waits for READY, and here it
//                  also stops as soon as a ball's dip shows (DIP_TPS under target) until the wheel is back at
//                  READY, so each "Last ball" dip is one ball. A dip about twice the usual = two balls went in
//                  together: space the balls out.
//   What to do (one change at a time):
//     1. Wheel ON, no balls. "Steady error" + (too slow) -> RB. - (too fast) -> LB. Get it under about 10.
//     2. Press dpad up: "Overshoot" above about 20, or the speed keeps swinging -> dpad left (less kP).
//     3. Hold R2 with balls: slow "back to READY" -> dpad right (more kP), until step 2 shows overshoot.
//   Values changed here stay active (TeleOp too) until the Robot Controller app restarts.
//   Copy the kS / kV / kP shown at the bottom into FlywheelController.java to keep them.
// ═══════════════════════════════════════════════════════════════════════════════
@TeleOp(name = "Test: Shooter Tuner", group = "Test")
public class ShooterTuner extends LinearOpMode {

    private static final String SHOOTER_NAME = "ls";
    private static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.FORWARD; // same as TeleOp

    // Step 1
    private static final double[] TEST_POWERS = {0.2, 0.35, 0.5, 0.65, 0.8, 1.0};
    private static final double WINDOW_MS = 1000;     // velocity and battery are averaged over back-to-back 1 s windows
    private static final double SETTLED_TPS = 4;      // two windows in a row closer than this = stopped speeding up
    private static final double MAX_STEP_MS = 30000;  // still changing after this = step NOT SETTLED, left out of the fit
    private static final double MIN_FIT_TPS = 50;     // below this the wheel is stuck on friction: not used in the fit
    private static final int MIN_FIT_POINTS = 3;
    private static final double MIN_R2 = 0.98;        // worse = something rubs or slips: the values are not used

    // Step 2
    private static final double START_TARGET = 1200; // ticks/s, TeleOp's SHOOTER_START_VELOCITY
    private static final double TARGET_STEP = 50;
    private static final double DIP_TPS = 1.5 * FlywheelController.READY_TPS; // this far under target = a ball hit
    private static final double OVERSHOOT_AVG_MS = 250; // overshoot uses 0.25 s averages (hides the hub's 20 ticks/s steps)
    private static final double INTAKE_POWER = 1.0;
    private static final double BLOCKER_CLOSED = 1.0, BLOCKER_OPEN = 0.6; // same as TeleOp

    private DcMotorEx shooter;

    /** Result of step 1. Nothing goes into FlywheelController until the driver accepts it with A. */
    private static final class Sweep {
        final StringBuilder text = new StringBuilder();
        boolean wiringProblem; // positive power gave negative velocity: stop here
        boolean usable;        // at least MIN_FIT_POINTS settled points and R^2 >= MIN_R2
        double kS, kV;
    }

    /** Mean of a signal over back-to-back blocks of fixed length. */
    private static final class BlockMean {
        private final double blockMs;
        private final ElapsedTime timer = new ElapsedTime();
        private double sum = 0;
        private int count = 0;
        double last = Double.NaN, previous = Double.NaN;

        BlockMean(double blockMs) { this.blockMs = blockMs; }

        void reset() {
            timer.reset();
            sum = 0;
            count = 0;
            last = Double.NaN;
            previous = Double.NaN;
        }

        /** Adds a sample. Returns true when a block just finished (last / previous were updated). */
        boolean add(double x) {
            sum += x;
            count++;
            if (timer.milliseconds() < blockMs) return false;
            previous = last;
            last = sum / count;
            sum = 0;
            count = 0;
            timer.reset();
            return true;
        }

        /** The last two finished blocks are within tol of each other. */
        boolean flat(double tol) {
            return !Double.isNaN(previous) && Math.abs(last - previous) < tol;
        }
    }

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(SHOOTER_DIRECTION);
        FlywheelController fly = new FlywheelController(shooter); // sets RUN_WITHOUT_ENCODER + FLOAT

        // Optional feed hardware (step 2 R2). Missing = feeding disabled, tuning still works.
        DcMotorEx li = hardwareMap.tryGet(DcMotorEx.class, "li");
        DcMotorEx ri = hardwareMap.tryGet(DcMotorEx.class, "ri");
        Servo blocker = hardwareMap.tryGet(Servo.class, "blocker");
        if (ri != null) ri.setDirection(DcMotorSimple.Direction.REVERSE);
        if (blocker != null) blocker.setPosition(BLOCKER_CLOSED);
        boolean canFeed = li != null && ri != null && blocker != null;

        telemetry.addLine("=== Shooter Tuner ===");
        telemetry.addLine("PLAY          = measure feedforward (1-3 min, goes to FULL power), then live tuning");
        telemetry.addLine("Hold X + PLAY = skip to live tuning with the current FlywheelController values");
        telemetry.addLine("Nothing touching the wheel, no balls loaded.");
        telemetry.addData("Feed hardware (li, ri, blocker)", canFeed ? "found" : "MISSING - R2 feed off");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        if (!gamepad1.x) {
            Sweep s = characterize();
            shooter.setPower(0);
            if (s == null || !opModeIsActive()) return; // STOP during step 1: nothing was changed
            String ask = s.wiringProblem ? "Press STOP, fix the wiring, run again."
                    : s.usable ? "Press A to USE these values and start live tuning."
                    : "Press A for live tuning with the OLD values (these are NOT used), or STOP and rerun.";
            // Wheel coasts down while this shows. Wiring problem: shows until STOP.
            while (opModeIsActive() && (s.wiringProblem || !gamepad1.a)) {
                telemetry.addLine("=== FEEDFORWARD RESULT ===");
                telemetry.addLine(s.text.toString());
                telemetry.addLine(ask);
                telemetry.update();
            }
            if (!opModeIsActive()) return;
            if (s.usable) {
                FlywheelController.kS = s.kS;
                FlywheelController.kV = s.kV;
            }
            while (opModeIsActive() && gamepad1.a) idle(); // wait for release so A does not also turn the wheel on
        }

        liveTune(fly, li, ri, blocker, canFeed);
        fly.stop();
        if (canFeed) { li.setPower(0); ri.setPower(0); blocker.setPosition(BLOCKER_CLOSED); }
    }

    /** Step 1. Returns null if STOP was pressed. Never writes FlywheelController itself. */
    private Sweep characterize() {
        Sweep s = new Sweep();
        int n = TEST_POWERS.length;
        double[] vel = new double[n], volts = new double[n];
        int used = 0;
        double topSpeed = 0;
        BlockMean speed = new BlockMean(WINDOW_MS);
        ElapsedTime stepTimer = new ElapsedTime();

        for (int i = 0; i < n; i++) {
            double p = TEST_POWERS[i];
            shooter.setPower(p);
            stepTimer.reset();
            speed.reset();
            double batSum = 0, battery = 0, windowBattery = 0;
            int batCount = 0;
            boolean settled = false;

            while (!settled && stepTimer.milliseconds() < MAX_STEP_MS) {
                if (!opModeIsActive()) {
                    shooter.setPower(0);
                    return null;
                }
                double v = shooter.getVelocity();
                battery = batteryVolts();
                batSum += battery;
                batCount++;
                if (speed.add(v)) {               // a 1 s window just finished
                    windowBattery = batSum / batCount;
                    batSum = 0;
                    batCount = 0;
                    if (speed.last < -MIN_FIT_TPS) {
                        shooter.setPower(0);
                        s.wiringProblem = true;
                        s.text.append("ABORTED: positive power made the velocity NEGATIVE.\n")
                                .append("The motor's power wires and its encoder disagree (for example the two power\n")
                                .append("wires are swapped). Fix the wiring. Changing SHOOTER_DIRECTION will NOT fix it:\n")
                                .append("setDirection flips the power and the encoder reading together.");
                        return s;
                    }
                    settled = speed.flat(SETTLED_TPS);
                }
                showStep(i, p, v, battery, speed, stepTimer.seconds());
            }

            double v = speed.last;
            if (Double.isNaN(v)) v = 0; // cannot happen with MAX_STEP_MS > WINDOW_MS; keeps the text sane
            if (i == n - 1) topSpeed = v;
            boolean spinning = v >= MIN_FIT_TPS;
            s.text.append(String.format("power %.2f -> %5.0f ticks/s at %.2f V%s%n", p, v, windowBattery,
                    !settled ? "  NOT SETTLED (left out)" : !spinning ? "  (not spinning, left out)" : ""));
            if (settled && spinning) {
                vel[used] = v;
                volts[used] = p * windowBattery;
                used++;
            }
        }
        shooter.setPower(0);

        double[] fit = FlywheelController.fitFeedforward(vel, volts, used);
        if (used < MIN_FIT_POINTS || fit == null || fit[1] <= 0) {
            s.text.append("FIT FAILED: fewer than 3 settled steps with the wheel spinning. Values NOT used.");
            return s;
        }
        s.kS = fit[0];
        s.kV = fit[1];
        s.usable = fit[2] >= MIN_R2;
        s.text.append(String.format("kS = %.4f V   kV = %.6f V per tick/s   fit R^2 = %.4f%n", fit[0], fit[1], fit[2]));
        if (!s.usable) s.text.append("R^2 under 0.98: something is rubbing or slipping. Values NOT used. Fix it, then rerun.\n");
        s.text.append(String.format("Top speed seen: %.0f ticks/s. Max holdable at 12.5 V: %.0f ticks/s",
                topSpeed, (12.5 - s.kS) / s.kV));
        return s;
    }

    private void showStep(int i, double power, double velocity, double battery, BlockMean speed, double stepSecs) {
        telemetry.addLine("=== STEP 1: FEEDFORWARD - DO NOT TOUCH ===");
        telemetry.addData("Step", "%d / %d  power %.2f  (%.0f s)", i + 1, TEST_POWERS.length, power, stepSecs);
        telemetry.addData("Velocity", "%.0f ticks/s", velocity);
        telemetry.addData("Change over the last 1 s", Double.isNaN(speed.previous) ? "measuring..."
                : String.format("%+.1f ticks/s (settled when under %.0f)", speed.last - speed.previous, SETTLED_TPS));
        telemetry.addData("Battery", "%.2f V", battery);
        telemetry.addLine("A heavy wheel can take 10-20 s per step. STOP = abort, nothing is changed.");
        telemetry.update();
    }

    /** Step 2. */
    private void liveTune(FlywheelController fly, DcMotorEx li, DcMotorEx ri, Servo blocker, boolean canFeed) {
        double target = START_TARGET;
        boolean on = false;
        boolean lastA = false, lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastRb = false, lastLb = false;

        // A "segment" starts at every ON, target change or gain change. The readouts describe the current one.
        ElapsedTime segTimer = new ElapsedTime();
        boolean fromBelow = false;     // segment started below the READY band = a real spin-up
        boolean reachedSpeed = false;  // been READY at least once in this segment
        double spinUpMs = -1;          // -1 = not measured in this segment
        double peakAbove = -1e9;       // highest 0.25 s average minus target after reaching speed (fromBelow only)
        BlockMean shortSpeed = new BlockMean(OVERSHOOT_AVG_MS);
        BlockMean steadyErr = new BlockMean(1000);  // 1 s averages of the error, wheel on, no balls, no dip

        ElapsedTime dipTimer = new ElapsedTime();
        boolean inDip = false;
        double dipDepth = 0, lastDip = 0, lastRecoveryMs = -1;
        int balls = 0;
        boolean feedOn = false, burstStarted = false;

        while (opModeIsActive()) {
            boolean a = gamepad1.a, up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean newSegment = false;
            if (a && !lastA) { on = !on; newSegment = on; }
            if (up && !lastUp) { target += TARGET_STEP; newSegment = true; }
            if (down && !lastDown) { target = Math.max(0, target - TARGET_STEP); newSegment = true; }
            if (right && !lastRight) { FlywheelController.kP *= 1.25; newSegment = true; }
            if (left && !lastLeft) { FlywheelController.kP /= 1.25; newSegment = true; }
            if (rb && !lastRb) { FlywheelController.kV *= 1.01; newSegment = true; }
            if (lb && !lastLb) { FlywheelController.kV /= 1.01; newSegment = true; }
            lastA = a; lastUp = up; lastDown = down; lastLeft = left; lastRight = right; lastRb = rb; lastLb = lb;

            double battery = batteryVolts();
            fly.setTarget(on ? target : 0);
            fly.update(battery);
            double v = fly.getVelocity();
            double err = fly.getError(); // + = slower than target
            boolean ready = on && Math.abs(err) <= FlywheelController.READY_TPS;

            if (newSegment) {
                segTimer.reset();
                fromBelow = on && err > FlywheelController.READY_TPS;
                reachedSpeed = false;
                spinUpMs = -1;
                peakAbove = -1e9;
                shortSpeed.reset();
                steadyErr.reset();
                inDip = false;
            }

            // Spin-up time (only for a real spin-up from below) and the overshoot peak after it.
            if (on && !reachedSpeed && ready) {
                reachedSpeed = true;
                if (fromBelow) spinUpMs = segTimer.milliseconds();
            }
            if (shortSpeed.add(v) && on && fromBelow && reachedSpeed) {
                peakAbove = Math.max(peakAbove, shortSpeed.last - target);
            }

            // Ball dips: starts DIP_TPS under target, ends back at READY.
            if (on && reachedSpeed) {
                if (!inDip && err > DIP_TPS) { inDip = true; dipDepth = err; dipTimer.reset(); }
                if (inDip) {
                    dipDepth = Math.max(dipDepth, err);
                    if (ready) { inDip = false; lastDip = dipDepth; lastRecoveryMs = dipTimer.milliseconds(); balls++; }
                }
            }

            // Feed gate: starts at READY, stops as soon as a ball's dip shows, restarts back at READY.
            boolean r2 = canFeed && gamepad1.right_trigger > 0.5;
            if (!r2 || !on) {
                feedOn = false;
                burstStarted = false;
            } else if (feedOn) {
                if (inDip) feedOn = false;
            } else if (ready && !inDip) {
                feedOn = true;
                burstStarted = true;
            }
            if (canFeed) {
                li.setPower(feedOn ? INTAKE_POWER : 0);
                ri.setPower(feedOn ? INTAKE_POWER : 0);
                blocker.setPosition(r2 && burstStarted ? BLOCKER_OPEN : BLOCKER_CLOSED); // stays open during the hold
            }

            // Steady error: wheel on, no balls, no dip. Shown once two 1 s averages in a row agree.
            if (on && !r2 && !inDip) steadyErr.add(err);
            else steadyErr.reset();
            boolean steady = steadyErr.flat(SETTLED_TPS);

            telemetry.addLine("=== STEP 2: LIVE TUNING ===");
            telemetry.addData("Flywheel", "%s  target %.0f  actual %.0f  err %+.0f ticks/s %s",
                    on ? "ON" : "OFF", target, v, err, ready ? "(READY)" : "");
            telemetry.addData("Power / battery", "%.3f  /  %.2f V   (max holdable now %.0f ticks/s)",
                    fly.getPower(), battery, FlywheelController.maxReachable(battery));
            if (on && target > FlywheelController.maxReachable(battery)) {
                telemetry.addLine("!! TARGET IS ABOVE WHAT THIS BATTERY CAN HOLD - lower it");
            }
            telemetry.addData("Steady error (no balls)", !on ? "- (wheel off)" : r2 ? "- (feeding)"
                    : steady ? String.format("%+.1f ticks/s  (+ = too slow: RB, - = too fast: LB)", steadyErr.last)
                    : "settling...");
            telemetry.addData("Spin-up to READY", spinUpMs >= 0 ? String.format("%.0f ms", spinUpMs)
                    : on && fromBelow ? "spinning up..." : "- (dpad up to measure)");
            String overshootText;
            if (!on) overshootText = "- (wheel off)";
            else if (!fromBelow || spinUpMs < 0) overshootText = "- (dpad up to measure)";
            else if (r2) overshootText = "- (feeding)";
            else if (!steady || peakAbove < -1e8) overshootText = "measuring...";
            else {
                // Peak above where it settled (velocity offset at steady state = -steady error).
                overshootText = String.format("%.0f ticks/s above where it settled",
                        Math.max(0, peakAbove + steadyErr.last));
            }
            telemetry.addData("Overshoot after spin-up", overshootText);
            telemetry.addData("Last ball", lastRecoveryMs < 0 ? "-"
                    : String.format("dip %.0f ticks/s, back to READY in %.0f ms  (balls %d)", lastDip, lastRecoveryMs, balls));
            telemetry.addData("Feed (R2)", !canFeed ? "no feed hardware" : !r2 ? "hold R2"
                    : !on ? "turn the wheel ON (A)" : feedOn ? "FEEDING" : "waiting for READY");
            telemetry.addLine("--- copy into FlywheelController.java ---");
            telemetry.addData("kS", "%.4f", FlywheelController.kS);
            telemetry.addData("kV", "%.6f", FlywheelController.kV);
            telemetry.addData("kP", "%.5f", FlywheelController.kP);
            telemetry.addLine("These stay active (TeleOp too) until the robot app restarts. Copy them to keep them.");
            telemetry.addLine("A on/off | dpad U/D target | dpad R/L kP | RB/LB kV | R2 feed");
            telemetry.update();
        }
    }

    /** Lowest live reading of all hub voltage sensors (same rule as TeleOp), 12.0 if none reads. */
    private double batteryVolts() {
        double v = -1;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0 && (v < 0 || r < v)) v = r;
        }
        return v > 0 ? v : 12.0;
    }
}
