package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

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
//   Y            = flower UP / DOWN (same positions as TeleOp). Starts UP, like TeleOp.
//   L2 (hold)    = intake balls in to load the robot (blocker CLOSED, li/ri at INTAKE_POWER, like TeleOp's
//                  operator A), max L2_MAX_S per press so the intake does not stall against the closed blocker.
//   R2 (hold)    = SHOOT, the same rules as TeleMainTurret's R2:
//                  - blocker CLOSED until the wheel is READY, then OPEN for the rest of the hold;
//                  - intake feeds at INTAKE_SHOOT_POWER; a ball dropping the wheel more than FEED_PAUSE_TPS
//                    pauses the feed until the wheel is back at READY;
//                  - kicker: once per press, it goes UP for KICK_UP_MS starting the first loop after KICK_DELAY_MS
//                    where the "distance" sensor reads more than KICK_MIN_DIST_IN (rule from AutoPath);
//                  - release R2 = feed stops, blocker CLOSED.
//   Battery is read like TeleOp (every 250 ms, filtered), so the controller acts the same.
//   Readouts after a burst:
//     Ball entry            = per ball, how far UNDER target the wheel was when it hit (+ = slower).
//                             Two balls hitting during one dip show as ONE ball with a bigger dip.
//     Last burst            = balls, time from first feed to last ball, feed pauses, worst drop, recovery.
//     Overshoot after balls = how far ABOVE target the wheel went while recovering. Too high = too much kP.
//     "Power hit 100%"      = the motor was at full power: more kP cannot recover faster.
//     Loop time             = this OpMode's loop. TeleOp's loop is slower (drive, turret, odometry):
//                             a kP right at the edge here can swing there.
//   What to do (one change at a time):
//     1. Wheel ON, no balls. "Steady error" + (too slow) -> RB. - (too fast) -> LB. Get it within about 15
//        (the hub reads speed in 20 ticks/s steps, so closer than that is luck).
//     2. L2 to load a full set. Wait for READY, THEN hold R2 until all balls are out (pressing R2 before
//        READY kicks against the closed blocker, like TeleOp would). Read the burst:
//        - Overshoot after balls over OVERSHOOT_MAX_TPS, or the speed swinging -> dpad left (less kP). Stop.
//        - Otherwise dpad right (more kP) and shoot again. More kP = shorter pauses = faster bursts.
//        - "Power hit 100%" -> more kP no longer helps: keep the last kP without overshoot.
//        Keep the kP with the fastest burst whose overshoot stays under OVERSHOOT_MAX_TPS.
//     3. Ball entry over READY_TPS on some balls with that kP = balls in flight when the feed paused. Fix
//        in TeleMainTurret by lowering FEED_PAUSE_TPS toward READY_TPS (slower bursts), and set it the
//        same here.
// LOG + LAPTOP (TunerLink.java): every run is saved on the hub in /sdcard/FIRST/shooter-logs (no Wi-Fi
//   needed). With the laptop on the robot Wi-Fi, "Shooter Sim Beta" -> Connect to robot shows the live graph,
//   this screen and every ball, records it, and exports one zip with everything.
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
    private static final double START_TARGET = 1150; // ticks/s, TeleOp's SHOOTER_START_VELOCITY
    private static final double TARGET_STEP = 50;
    private static final double DIP_TPS = 1.5 * FlywheelController.READY_TPS; // error jumps this much = a ball hit
    private static final double OVERSHOOT_AVG_MS = 250; // overshoot uses 0.25 s averages (hides the hub's 20 ticks/s steps)
    private static final double SETTLE_AFTER_SHOT_S = 0.5; // keep watching for the last ball this long after release
    private static final double TRACK_MAX_S = 2.0;      // stop watching for balls this long after release, whatever
    private static final double HIT_WINDOW_MS = 150;    // a ball = error rises DIP_TPS within this time
    private static final double QUANTUM_TPS = 20;       // hub velocity step
    private static final double OVERSHOOT_MAX_TPS = 20; // over target after balls more than this = too much kP
    private static final double SMOOTH_MS = 100;        // overshoot is judged on a 0.1 s average
    private static final double L2_MAX_S = 3.0;         // L2 intake runs at most this long per press
    private static final double KICK_MIN_DIST_IN = 3.0; // from AutoPath: kick only if "distance" reads MORE than this
    // Shooting: same values as TeleMainTurret. Change them there AND here.
    private static final double VOLT_READ_MS = 250, VOLT_FILTER = 0.2;
    private static final double FLOWER_UP = 0.68, FLOWER_DOWN = 0.12;
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_SHOOT_POWER = 0.8;
    private static final double FEED_PAUSE_TPS = 50;
    private static final double BLOCKER_CLOSED = 1.0, BLOCKER_OPEN = 0.6;
    private static final double KICKER_DOWN = 0.550, KICKER_UP = 0.850;
    private static final double KICK_DELAY_MS = 250, KICK_UP_MS = 250; // from the R2 press. UP time = servo travel (~200 ms, AutoPath KICK_TRAVEL_S) + 50 ms hold

    private DcMotorEx shooter;
    private DcMotorEx li, ri;          // intake, null = not in the config
    private Servo blocker, kicker;     // null = not in the config
    private DistanceSensor distance;   // "distance", null = not in the config (then the kick is timer only)
    private Servo flowerA, flowerB;    // "linkageright" / "linkageleft", null = not in the config
    private double batteryV = 12.0;
    private final ElapsedTime voltTimer = new ElapsedTime();
    private TunerLink link;
    private final List<String> screenLines = new ArrayList<>();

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
        link = new TunerLink(); // log file on the hub + live view for the laptop (see TunerLink.java)
        try {
            runTuner();
        } finally {
            link.close();
        }
    }

    // ── Driver Hub screen, mirrored to TunerLink so the laptop sees the same thing ──
    private void line(String text) { telemetry.addLine(text); screenLines.add(text); }
    private void data(String caption, Object value) { telemetry.addData(caption, value); screenLines.add(caption + " : " + value); }
    private void data(String caption, String format, Object... args) {
        String text = String.format(format, args);
        telemetry.addData(caption, text);
        screenLines.add(caption + " : " + text);
    }
    private void show() {
        screenLines.add("Laptop link : " + link.status());
        telemetry.addData("Laptop link", link.status());
        telemetry.update();
        link.screen(screenLines);
        screenLines.clear();
    }

    private void runTuner() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(SHOOTER_DIRECTION);
        FlywheelController fly = new FlywheelController(shooter); // sets RUN_WITHOUT_ENCODER + FLOAT

        // Optional feed hardware (step 2 R2). Missing = feeding disabled, tuning still works.
        li = hardwareMap.tryGet(DcMotorEx.class, "li");
        ri = hardwareMap.tryGet(DcMotorEx.class, "ri");
        blocker = hardwareMap.tryGet(Servo.class, "blocker");
        kicker = hardwareMap.tryGet(Servo.class, "kicker");
        distance = hardwareMap.tryGet(DistanceSensor.class, "distance");
        for (DcMotorEx m : new DcMotorEx[] {li, ri}) { // same as AutoPath / TeleOp
            if (m == null) continue;
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (li != null) li.setDirection(DcMotorSimple.Direction.FORWARD);
        if (ri != null) ri.setDirection(DcMotorSimple.Direction.REVERSE);
        flowerA = hardwareMap.tryGet(Servo.class, "linkageright");
        flowerB = hardwareMap.tryGet(Servo.class, "linkageleft");
        if (flowerA != null) flowerA.setDirection(Servo.Direction.FORWARD);
        if (flowerB != null) flowerB.setDirection(Servo.Direction.REVERSE);
        // Turret not driven here: BRAKE + 0 so shots cannot spin it (TeleOp holds it with its controller).
        DcMotorEx turret = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (turret != null) {
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setPower(0);
        }
        if (blocker != null) blocker.setPosition(BLOCKER_CLOSED);
        if (kicker != null) kicker.setPosition(KICKER_DOWN);
        boolean canFeed = li != null && ri != null && blocker != null;

        line("=== Shooter Tuner ===");
        line("PLAY          = measure feedforward (1-3 min, goes to FULL power), then live tuning");
        line("Hold X + PLAY = skip to live tuning with the current FlywheelController values");
        line("Nothing touching the wheel, no balls loaded.");
        data("Feed hardware (li, ri, blocker)", canFeed ? "found" : "MISSING - L2 / R2 off");
        data("Kicker / distance sensor", (kicker != null ? "found" : "MISSING") + " / "
                + (distance != null ? "found" : "MISSING - kick on timer only, like TeleOp"));
        show();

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
                line("=== FEEDFORWARD RESULT ===");
                line(s.text.toString());
                line(ask);
                show();
            }
            if (!opModeIsActive()) return;
            link.event("step1 result " + s.text.toString().replace('\n', ' ') + (s.usable ? " ACCEPTED" : " NOT USED"));
            if (s.usable) {
                FlywheelController.kS = s.kS;
                FlywheelController.kV = s.kV;
            }
            while (opModeIsActive() && gamepad1.a) idle(); // wait for release so A does not also turn the wheel on
        }

        liveTune(fly, canFeed);
        fly.stop();
        if (canFeed) { li.setPower(0); ri.setPower(0); blocker.setPosition(BLOCKER_CLOSED); }
        if (kicker != null) kicker.setPosition(KICKER_DOWN);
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
                link.sample(0, v, 0, p, battery, false, false, false, false, false, false, -1,
                        FlywheelController.kS, FlywheelController.kV, FlywheelController.kP, 0);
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
            String stepLine = String.format("power %.2f -> %5.0f ticks/s at %.2f V%s", p, v, windowBattery,
                    !settled ? "  NOT SETTLED (left out)" : !spinning ? "  (not spinning, left out)" : "");
            s.text.append(stepLine).append('\n');
            link.event("step1 " + stepLine);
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
        line("=== STEP 1: FEEDFORWARD - DO NOT TOUCH ===");
        data("Step", "%d / %d  power %.2f  (%.0f s)", i + 1, TEST_POWERS.length, power, stepSecs);
        data("Velocity", "%.0f ticks/s", velocity);
        data("Change over the last 1 s", Double.isNaN(speed.previous) ? "measuring..."
                : String.format("%+.1f ticks/s (settled when under %.0f)", speed.last - speed.previous, SETTLED_TPS));
        data("Battery", "%.2f V", battery);
        line("A heavy wheel can take 10-20 s per step. STOP = abort, nothing is changed.");
        show();
    }

    /** Step 2. */
    private void liveTune(FlywheelController fly, boolean canFeed) {
        double target = START_TARGET;
        boolean on = false, flowerUp = true;
        boolean lastA = false, lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastRb = false, lastLb = false, lastY = false, lastL2 = false, lastR2 = false;
        setFlower(FLOWER_UP); // TeleOp starts with the flower UP

        // A "segment" starts at every ON, target change or gain change. The readouts describe the current one.
        ElapsedTime segTimer = new ElapsedTime();
        boolean fromBelow = false;     // segment started below the READY band = a real spin-up
        boolean reachedSpeed = false;  // been READY at least once in this segment
        boolean shotInSegment = false; // a shot happened: the spin-up overshoot readout is no longer clean
        double spinUpMs = -1;          // -1 = not measured in this segment
        double peakAbove = -1e9;       // highest 0.25 s average minus target after reaching speed (fromBelow only)
        BlockMean shortSpeed = new BlockMean(OVERSHOOT_AVG_MS);
        BlockMean steadyErr = new BlockMean(1000);  // 1 s averages of the error, wheel on, no shot

        // Shot (R2 hold) = TeleOp's SHOOT, rule for rule.
        ElapsedTime burstTimer = new ElapsedTime();   // from the first feed of this R2 hold
        ElapsedTime afterShotTimer = new ElapsedTime();
        ElapsedTime kickTimer = new ElapsedTime();    // from the R2 press, like TeleOp
        ElapsedTime l2Timer = new ElapsedTime();
        boolean feeding = false;       // intake pushing balls in right now
        boolean burstStarted = false;  // wheel was READY at least once during this R2 hold (blocker open)
        boolean kickFired = false, kickedClosed = false;
        double kickStartMs = 0;        // kickTimer ms when this press's kick started
        boolean tracking = false;      // watching for balls: from the first feed until settled after release
        int pauses = 0;                // feed pauses in this hold (wheel dropped more than FEED_PAUSE_TPS)
        double lastDistIn = -1;        // -1 = not read yet

        // Ball detection: the error rises more than DIP_TPS above its lowest point of the last HIT_WINDOW_MS,
        // two loops in a row = a ball hit. That low point = how far under target the wheel was when it went in.
        // Two balls that hit before the first dip turns around show as ONE ball with a bigger dip.
        ArrayDeque<double[]> recent = new ArrayDeque<>(); // {ms, err} since armed, last HIT_WINDOW_MS only
        ArrayDeque<double[]> smooth = new ArrayDeque<>(); // {ms, err}, last SMOOTH_MS, for the overshoot
        boolean armed = true;          // false = inside a ball's dip, waiting for it to turn around
        int hitLoops = 0;              // loops in a row the rise was over DIP_TPS
        double peakErr = 0;
        StringBuilder entries = new StringBuilder(); // entry error of each ball of the current / last shot
        int balls = 0;
        double worstDrop = 0, lastRecoveryMs = -1, overshootAfterBalls = 0, maxShotPower = 0, lastBallS = 0;
        boolean waitingReady = false, leftBand = false;
        ElapsedTime ballTimer = new ElapsedTime();   // since the last ball hit
        ElapsedTime clock = new ElapsedTime();
        double lastLoopMs = clock.milliseconds(), loopMs = 0;

        readVolts(true);
        while (opModeIsActive()) {
            double nowMs = clock.milliseconds();
            loopMs += 0.1 * ((nowMs - lastLoopMs) - loopMs);
            lastLoopMs = nowMs;

            boolean a = gamepad1.a, up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper, y = gamepad1.y;
            boolean newSegment = false;
            if (a && !lastA) { on = !on; newSegment = on; link.event("wheel " + (on ? "ON" : "OFF")); }
            if (up && !lastUp) { target += TARGET_STEP; newSegment = true; }
            if (down && !lastDown) { target = Math.max(0, target - TARGET_STEP); newSegment = true; }
            if (right && !lastRight) { FlywheelController.kP *= 1.25; newSegment = true; }
            if (left && !lastLeft) { FlywheelController.kP /= 1.25; newSegment = true; }
            if (rb && !lastRb) { FlywheelController.kV *= 1.01; newSegment = true; }
            if (lb && !lastLb) { FlywheelController.kV /= 1.01; newSegment = true; }
            if (up && !lastUp || down && !lastDown || right && !lastRight || left && !lastLeft || rb && !lastRb || lb && !lastLb) {
                link.event(String.format(Locale.US, "settings target %.0f kS %.4f kV %.6f kP %.5f", target,
                        FlywheelController.kS, FlywheelController.kV, FlywheelController.kP));
            }
            if (y && !lastY) { flowerUp = !flowerUp; setFlower(flowerUp ? FLOWER_UP : FLOWER_DOWN); }
            lastA = a; lastUp = up; lastDown = down; lastLeft = left; lastRight = right; lastRb = rb; lastLb = lb;
            lastY = y;

            readVolts(false); // same 250 ms + filter as TeleOp, so the controller acts the same
            fly.setTarget(on ? target : 0);
            fly.update(batteryV);
            double v = fly.getVelocity();
            double err = fly.getError(); // + = slower than target
            boolean ready = on && Math.abs(err) <= FlywheelController.READY_TPS;

            if (newSegment) {
                segTimer.reset();
                fromBelow = on && err > FlywheelController.READY_TPS;
                reachedSpeed = false;
                shotInSegment = false;
                spinUpMs = -1;
                peakAbove = -1e9;
                shortSpeed.reset();
                steadyErr.reset();
                // A target step moves the error by itself: restart the ball detector so it is not taken as a ball.
                armed = true;
                recent.clear(); hitLoops = 0;
            }

            // Spin-up time (only for a real spin-up from below) and the overshoot peak after it.
            if (on && !reachedSpeed && ready) {
                reachedSpeed = true;
                if (fromBelow) spinUpMs = segTimer.milliseconds();
            }
            if (shortSpeed.add(v) && on && fromBelow && reachedSpeed && !shotInSegment) {
                peakAbove = Math.max(peakAbove, shortSpeed.last - target);
            }

            // ── Shot (R2 hold), same rules as TeleMainTurret ──
            boolean r2 = canFeed && gamepad1.right_trigger > 0.5;
            boolean l2 = canFeed && gamepad1.left_trigger > 0.5;
            if (l2 && !lastL2) l2Timer.reset();
            lastL2 = l2;
            if (r2 && !lastR2) { kickTimer.reset(); kickFired = false; kickedClosed = false; link.event("R2 pressed"); }
            if (!r2 && lastR2) link.event("R2 released");
            lastR2 = r2;
            // Feed gate: start only at READY; pause if a ball drops the wheel more than FEED_PAUSE_TPS,
            // go again back at READY. Release R2 = feed stops, blocker closes.
            if (!r2 || !on) {
                if (burstStarted) afterShotTimer.reset();
                feeding = false;
                burstStarted = false;
            } else if (feeding) {
                if (err > FEED_PAUSE_TPS) { feeding = false; pauses++; link.event(String.format(Locale.US, "feed pause err %.0f", err)); }
            } else if (ready) {
                if (!burstStarted) { // new burst: reset the readouts
                    link.event(String.format(Locale.US, "burst start target %.0f kS %.4f kV %.6f kP %.5f",
                            target, FlywheelController.kS, FlywheelController.kV, FlywheelController.kP));
                    burstTimer.reset();
                    shotInSegment = true;
                    tracking = true;
                    armed = true;
                    recent.clear(); hitLoops = 0;
                    entries.setLength(0);
                    balls = 0;
                    pauses = 0;
                    worstDrop = 0;
                    lastRecoveryMs = -1;
                    overshootAfterBalls = 0;
                    maxShotPower = 0;
                    lastBallS = 0;
                    waitingReady = false;
                }
                feeding = true;
                burstStarted = true;
            }
            // Kicker, same as TeleOp: one kick per R2 press. It STARTS the first loop after KICK_DELAY_MS where
            // the "distance" sensor reads more than KICK_MIN_DIST_IN, then stays UP the full KICK_UP_MS whatever
            // the sensor reads. Sensor read only while R2 is held (slow I2C read). No sensor = timer only.
            if (distance != null && r2) lastDistIn = distance.getDistance(DistanceUnit.INCH);
            double kickMs = kickTimer.milliseconds();
            if (r2 && kicker != null && !kickFired && kickMs >= KICK_DELAY_MS
                    && (distance == null || lastDistIn > KICK_MIN_DIST_IN)) {
                kickFired = true;
                kickStartMs = kickMs;
                if (!burstStarted) kickedClosed = true; // wheel was not READY yet: blocker still closed
                link.event(String.format(Locale.US, "kick %.0f ms after R2, distance %.2f in%s", kickMs, lastDistIn,
                        kickedClosed ? ", BLOCKER CLOSED" : ""));
            }
            boolean kickerUp = r2 && kickFired && kickMs < kickStartMs + KICK_UP_MS;
            if (kicker != null) kicker.setPosition(kickerUp ? KICKER_UP : KICKER_DOWN);
            boolean l2Intake = l2 && !r2 && l2Timer.seconds() < L2_MAX_S;
            if (canFeed) {
                double intake = feeding ? INTAKE_SHOOT_POWER : l2Intake ? INTAKE_POWER : 0;
                li.setPower(intake);
                ri.setPower(intake);
                // Closed except during an R2 hold once the wheel was READY; stays open for the rest of the hold.
                blocker.setPosition(burstStarted ? BLOCKER_OPEN : BLOCKER_CLOSED);
            }

            // ── Balls of this burst ──
            if (tracking) {
                worstDrop = Math.max(worstDrop, err);
                maxShotPower = Math.max(maxShotPower, fly.getPower());
                // Overshoot from a SMOOTH_MS average: one raw reading is a 20 ticks/s hub step, which alone
                // would always show 20.
                smooth.addLast(new double[] {nowMs, err});
                while (nowMs - smooth.peekFirst()[0] > SMOOTH_MS) smooth.removeFirst();
                double avgErr = 0;
                for (double[] s : smooth) avgErr += s[1];
                avgErr /= smooth.size();
                if (balls > 0) overshootAfterBalls = Math.max(overshootAfterBalls, -avgErr);
                if (armed) {
                    recent.addLast(new double[] {nowMs, err});
                    while (nowMs - recent.peekFirst()[0] > HIT_WINDOW_MS) recent.removeFirst();
                    double low = err;
                    for (double[] s : recent) low = Math.min(low, s[1]);
                    // Two loops in a row over DIP_TPS, or one loop over DIP_TPS + 1.5 hub steps: one noisy hub
                    // reading alone is not a ball, but on a slow loop a short dip may only show in one reading.
                    hitLoops = err - low > DIP_TPS ? hitLoops + 1 : 0;
                    if (hitLoops >= 2 || err - low > DIP_TPS + 1.5 * QUANTUM_TPS) { // a ball hit the wheel
                        hitLoops = 0;
                        // Entry = average of the readings at the bottom before the hit (within one hub step of
                        // the lowest), not the single lowest one, which is biased low by the 20 ticks/s steps.
                        double sum = 0;
                        int cnt = 0;
                        for (double[] s : recent) if (s[1] <= low + QUANTUM_TPS) { sum += s[1]; cnt++; }
                        entries.append(String.format("%+d ", Math.round(sum / cnt)));
                        balls++;
                        link.event(String.format(Locale.US, "ball %d entry %+d", balls, Math.round(sum / cnt)));
                        lastBallS = burstTimer.seconds();
                        armed = false;
                        peakErr = err;
                        ballTimer.reset();
                        waitingReady = true;
                        leftBand = false;
                        lastRecoveryMs = -1;
                    }
                } else {
                    peakErr = Math.max(peakErr, err);
                    // Dip turned around (one 20 ticks/s hub step down from its peak), or stuck: look for the next ball.
                    if (err <= peakErr - QUANTUM_TPS || ballTimer.milliseconds() > 1000) {
                        armed = true;
                        recent.clear(); hitLoops = 0;
                    }
                }
                if (err > FlywheelController.READY_TPS) leftBand = true;
                if (waitingReady && leftBand && ready) { lastRecoveryMs = ballTimer.milliseconds(); waitingReady = false; }
                // shortcut: fixed settle time to catch a ball still in flight at release; revisit if the
                // last ball is missing from "Last burst" (raise SETTLE_AFTER_SHOT_S).
                if (!burstStarted && ((armed && ready && afterShotTimer.seconds() >= SETTLE_AFTER_SHOT_S)
                        || afterShotTimer.seconds() >= TRACK_MAX_S) || !on) {
                    tracking = false;
                    link.event(String.format(Locale.US, "burst done balls %d time %.2f s pauses %d worst drop %.0f "
                                    + "entries [%s] overshoot %.0f recovery %.0f ms max power %.3f kP %.5f",
                            balls, lastBallS, pauses, worstDrop, entries.toString().trim(), overshootAfterBalls,
                            lastRecoveryMs, maxShotPower, FlywheelController.kP));
                }
            }

            // Steady error: wheel on, no shot. Shown once two 1 s averages in a row agree.
            boolean shotBusy = r2 || burstStarted || tracking;
            if (on && !shotBusy) steadyErr.add(err);
            else steadyErr.reset();
            boolean steady = steadyErr.flat(SETTLED_TPS);

            link.sample(on ? target : 0, v, err, fly.getPower(), batteryV, ready, feeding, burstStarted, kickerUp, r2, l2,
                    distance != null && r2 ? lastDistIn : -1, FlywheelController.kS, FlywheelController.kV,
                    FlywheelController.kP, loopMs);

            line("=== STEP 2: LIVE TUNING (TeleOp shooting) ===");
            data("Flywheel", "%s  target %.0f  actual %.0f  err %+.0f ticks/s %s",
                    on ? "ON" : "OFF", target, v, err, ready ? "(READY)" : "");
            data("Power / battery", "%.3f  /  %.2f V   (max holdable now %.0f ticks/s)",
                    fly.getPower(), batteryV, FlywheelController.maxReachable(batteryV));
            if (on && target > FlywheelController.maxReachable(batteryV)) {
                line("!! TARGET IS ABOVE WHAT THIS BATTERY CAN HOLD - lower it");
            }
            data("Loop time", "%.1f ms  (TeleOp's loop is slower: a kP at the edge here can swing there)", loopMs);
            data("Steady error (no balls)", !on ? "- (wheel off)" : shotBusy ? "- (shot)"
                    : steady ? String.format("%+.1f ticks/s  (+ = too slow: RB, - = too fast: LB)", steadyErr.last)
                    : "settling...");
            data("Spin-up to READY", spinUpMs >= 0 ? String.format("%.0f ms", spinUpMs)
                    : on && fromBelow ? "spinning up..." : "- (dpad up to measure)");
            String overshootText;
            if (!on) overshootText = "- (wheel off)";
            else if (!fromBelow || spinUpMs < 0) overshootText = "- (dpad up to measure)";
            else if (shotInSegment) overshootText = "- (a shot happened: dpad down + up to measure again)";
            else if (!steady || peakAbove < -1e8) overshootText = "measuring...";
            else {
                // Peak above where it settled (velocity offset at steady state = -steady error).
                overshootText = String.format("%.0f ticks/s above where it settled",
                        Math.max(0, peakAbove + steadyErr.last));
            }
            data("Overshoot after spin-up", overshootText);
            String recovery = lastRecoveryMs >= 0
                    ? String.format("back to READY %.0f ms after the last ball", lastRecoveryMs)
                    : tracking ? "recovering..." : "never back to READY";
            data("Last burst", balls > 0
                    ? String.format("%d balls in %.2f s, %d feed pauses, worst drop %.0f, %s",
                    balls, lastBallS, pauses, worstDrop, recovery)
                    : tracking ? "shooting..." : shotInSegment ? "NO BALL SEEN (empty, or dips under "
                    + (int) DIP_TPS + ")" : "-");
            data("Ball entry (under target, ticks/s)", balls == 0 ? "-"
                    : entries + String.format(" (over %.0f = that ball went short)", FlywheelController.READY_TPS));
            data("Overshoot after balls", balls == 0 ? "-"
                    : String.format("%.0f ticks/s over target  (over %.0f = less kP)", overshootAfterBalls, OVERSHOOT_MAX_TPS));
            if (balls > 0 && maxShotPower >= 0.999) {
                line("Power hit 100% during the burst: more kP cannot recover faster.");
            }
            data("Shot (R2 hold)", !canFeed ? "no feed hardware" : !r2
                    ? (l2Intake ? "INTAKING (L2)" : l2 ? "L2 stopped after " + L2_MAX_S + " s - release and press again"
                    : "L2 = load balls, hold R2 = shoot")
                    : !on ? "turn the wheel ON (A)" : feeding ? "FEEDING"
                    : burstStarted ? "PAUSED - waiting for READY" : "waiting for READY (blocker closed)");
            data("Kicker", kicker == null ? "no kicker"
                    : String.format("%s  %s%s", kickerUp ? "UP" : "DOWN",
                    distance == null ? "no distance sensor: timer only"
                            : String.format("distance %.2f in (kicks when > %.1f)", lastDistIn, KICK_MIN_DIST_IN),
                    kickFired ? "  kicked this press" : ""));
            if (kickedClosed) line("!! KICKED WITH THE BLOCKER CLOSED (wheel not READY 250 ms after R2): wait for READY, then press R2");
            data("Flower (Y)", flowerA == null ? "not in config" : flowerUp ? "UP" : "DOWN");
            line("--- copy into FlywheelController.java ---");
            data("kS", "%.4f", FlywheelController.kS);
            data("kV", "%.6f", FlywheelController.kV);
            data("kP", "%.5f", FlywheelController.kP);
            line("These stay active (TeleOp AND AutoPath) until the robot app restarts. Copy them to keep them.");
            line("A on/off | dpad U/D target | dpad R/L kP | RB/LB kV | L2 intake | R2 shoot | Y flower");
            show();
        }
    }

    private void setFlower(double position) {
        if (flowerA != null) flowerA.setPosition(position);
        if (flowerB != null) flowerB.setPosition(position);
    }

    /** Same as AutoPath.readVolts: lowest hub voltage, read every VOLT_READ_MS, filtered. force = read now, no filter. */
    private void readVolts(boolean force) {
        if (!force && voltTimer.milliseconds() < VOLT_READ_MS) return;
        voltTimer.reset();
        double v = -1;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0 && (v < 0 || r < v)) v = r;
        }
        if (v <= 0) return; // no reading: keep last value
        batteryV = force ? v : batteryV + VOLT_FILTER * (v - batteryV);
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