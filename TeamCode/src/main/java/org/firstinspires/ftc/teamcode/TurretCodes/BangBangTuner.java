package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// ═══════════════════════════════════════════════════════════════════════════════
// BangBangTuner.java — test BangBangController with real balls. Shooting, kicker and intake are the same
// as ShooterTuner / TeleMainTurret.
//
// Gamepad 1:
//   A               = flywheel on / off
//   dpad up/down    = target +/- 50 ticks/s
//   dpad right/left = PULSE_MS +/- 10 (how long a full-power burst lasts when a little slow)
//   Y               = flower UP / DOWN
//   L2 (hold)       = intake to load (max 3 s per press)
//   R2 (hold)       = SHOOT (blocker opens at READY, feed never pauses, intake 0.8 -> 0.9, kicks each time
//                     "distance" > 3.1 in + 100 ms while held, like TeleMainTurret)
//
// Copy PULSE_MS from the screen into BangBangController.java to keep it.
// ═══════════════════════════════════════════════════════════════════════════════
@TeleOp(name = "Test: Bang-Bang Shooter", group = "Test")
public class BangBangTuner extends LinearOpMode {

    private static final String SHOOTER_NAME = "ls";
    private static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.FORWARD; // same as TeleOp
    private static final double START_TARGET = 1200;
    private static final double TARGET_STEP = 50;
    private static final double PULSE_STEP = 10; // ms
    private static final double RIPPLE_WINDOW_MS = 1000;
    // Shooting: same values as TeleMainTurret / ShooterTuner. Change them there AND here.
    private static final double VOLT_READ_MS = 250, VOLT_FILTER = 0.2;
    private static final double FLOWER_UP = 0.68, FLOWER_DOWN = 0.12;
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_SHOOT_START = 0.8, INTAKE_SHOOT_END = 0.9, INTAKE_RAMP_S = 1.0;
    private static final double BLOCKER_CLOSED = 1.0, BLOCKER_OPEN = 0.6;
    private static final double KICKER_DOWN = 0.550, KICKER_UP = 0.850;
    private static final double KICK_DELAY_MS = 250, KICK_UP_MS = 250, KICK_DOWN_MS = 250;
    private static final double KICK_MIN_DIST_IN = 3.1, KICK_WAIT_MS = 100; // same as TeleMainTurret
    private static final double L2_MAX_S = 3.0;

    private DcMotorEx li, ri;
    private Servo blocker, kicker, flowerA, flowerB;
    private DistanceSensor distance;
    private double batteryV = 12.0;
    private final ElapsedTime voltTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(SHOOTER_DIRECTION);
        BangBangController fly = new BangBangController(shooter);

        li = hardwareMap.tryGet(DcMotorEx.class, "li");
        ri = hardwareMap.tryGet(DcMotorEx.class, "ri");
        blocker = hardwareMap.tryGet(Servo.class, "blocker");
        kicker = hardwareMap.tryGet(Servo.class, "kicker");
        distance = hardwareMap.tryGet(DistanceSensor.class, "distance");
        for (DcMotorEx m : new DcMotorEx[] {li, ri}) {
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
        DcMotorEx turret = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (turret != null) {
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setPower(0);
        }
        if (blocker != null) blocker.setPosition(BLOCKER_CLOSED);
        if (kicker != null) kicker.setPosition(KICKER_DOWN);
        boolean canFeed = li != null && ri != null && blocker != null;

        telemetry.addLine("=== Bang-Bang Shooter ===");
        telemetry.addData("Feed hardware (li, ri, blocker)", canFeed ? "found" : "MISSING - L2 / R2 off");
        telemetry.addData("Kicker / distance sensor", (kicker != null ? "found" : "MISSING") + " / "
                + (distance != null ? "found" : "MISSING - kick on timer only"));
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        run(fly, canFeed);

        fly.stop();
        if (canFeed) { li.setPower(0); ri.setPower(0); blocker.setPosition(BLOCKER_CLOSED); }
        if (kicker != null) kicker.setPosition(KICKER_DOWN);
    }

    private void run(BangBangController fly, boolean canFeed) {
        double target = START_TARGET;
        boolean on = false, flowerUp = true;
        boolean lastA = false, lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastY = false, lastL2 = false, lastR2 = false;
        setFlower(FLOWER_UP);

        // Ripple: min / max / mean error over 1 s windows, wheel on, no shot.
        ElapsedTime rippleTimer = new ElapsedTime();
        double winMin = 1e9, winMax = -1e9, winErrSum = 0;
        int winCount = 0;
        double ripple = -1, meanErr = 0;

        // Spin-up: from ON (or a target step) to first READY.
        ElapsedTime spinTimer = new ElapsedTime();
        double spinUpMs = -1;
        boolean spinning = false;

        // Shot, same rules as TeleMainTurret.
        ElapsedTime kickTimer = new ElapsedTime(), l2Timer = new ElapsedTime(), burstTimer = new ElapsedTime();
        ElapsedTime outOfBand = new ElapsedTime();
        ElapsedTime kickUpTimer = new ElapsedTime(); // since the last kick started
        boolean feeding = false, burstStarted = false, kickerUp = false;
        int kicksThisPress = 0;
        double kickSeenMs = -1; // kickTimer ms when "distance" went over KICK_MIN_DIST_IN, -1 = not yet
        double lastDistIn = -1;
        double worstDrop = 0, burstS = 0, recoveryMs = -1;
        boolean wasReady = true;

        ElapsedTime clock = new ElapsedTime();
        double lastLoopMs = 0, loopMs = 0;

        readVolts(true);
        while (opModeIsActive()) {
            double nowMs = clock.milliseconds();
            loopMs += 0.1 * ((nowMs - lastLoopMs) - loopMs);
            lastLoopMs = nowMs;

            boolean a = gamepad1.a, up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right, y = gamepad1.y;
            boolean restartSpin = false;
            if (a && !lastA) { on = !on; restartSpin = on; }
            if (up && !lastUp) { target += TARGET_STEP; restartSpin = true; }
            if (down && !lastDown) { target = Math.max(0, target - TARGET_STEP); restartSpin = true; }
            if (right && !lastRight) BangBangController.PULSE_MS += PULSE_STEP;
            if (left && !lastLeft) BangBangController.PULSE_MS = Math.max(PULSE_STEP, BangBangController.PULSE_MS - PULSE_STEP);
            if (y && !lastY) { flowerUp = !flowerUp; setFlower(flowerUp ? FLOWER_UP : FLOWER_DOWN); }
            lastA = a; lastUp = up; lastDown = down; lastLeft = left; lastRight = right; lastY = y;

            readVolts(false);
            fly.setTarget(on ? target : 0);
            fly.setShooting(canFeed && gamepad1.right_trigger > 0.5); // like TeleOp: full power only while R2 held
            fly.update(batteryV);
            double v = fly.getVelocity();
            double err = fly.getError(); // + = slower than target
            boolean ready = on && Math.abs(err) <= BangBangController.READY_TPS;

            if (restartSpin) { spinTimer.reset(); spinUpMs = -1; spinning = true; }
            if (spinning && ready) { spinUpMs = spinTimer.milliseconds(); spinning = false; }

            // ── Shot (R2 hold) ──
            boolean r2 = canFeed && gamepad1.right_trigger > 0.5;
            boolean l2 = canFeed && gamepad1.left_trigger > 0.5;
            if (l2 && !lastL2) l2Timer.reset();
            lastL2 = l2;
            if (r2 && !lastR2) { kickTimer.reset(); kicksThisPress = 0; lastDistIn = -1; kickSeenMs = -1; }
            if (!r2) kickSeenMs = -1; // R2 released: a waiting kick is cancelled
            lastR2 = r2;
            if (!r2 || !on) {
                feeding = false;
                burstStarted = false;
            } else if (!feeding && ready) { // like TeleMainTurret: once feeding, no pause until R2 is released
                if (!burstStarted) { // new burst: reset its readouts
                    burstTimer.reset();
                    worstDrop = 0;
                    recoveryMs = -1;
                }
                feeding = true;
                burstStarted = true;
            }
            if (burstStarted) { worstDrop = Math.max(worstDrop, err); burstS = burstTimer.seconds(); }
            // Recovery: time from leaving the READY band to being back in it (last drop of the burst).
            if (burstStarted || recoveryMs < 0) {
                if (wasReady && !ready && on) outOfBand.reset();
                if (!wasReady && ready && worstDrop > 0) recoveryMs = outOfBand.milliseconds();
            }
            wasReady = ready;

            // Kicker, same as TeleMainTurret (2026-12-02): from KICK_DELAY_MS after the R2 press, kick every
            // time "distance" reads more than KICK_MIN_DIST_IN while R2 is held. A started kick always
            // finishes (UP KICK_UP_MS), then KICK_DOWN_MS back DOWN before the next. No sensor = one timed
            // kick per press. Sensor read only while a kick is allowed (slow I2C read).
            double kickMs = kickTimer.milliseconds();
            if (kickerUp && kickUpTimer.milliseconds() >= KICK_UP_MS) kickerUp = false;
            boolean kickRested = !kickerUp && kickUpTimer.milliseconds() >= KICK_UP_MS + KICK_DOWN_MS;
            boolean kickAllowed = r2 && kicker != null && kickMs >= KICK_DELAY_MS && kickRested;
            if (kickAllowed && distance != null && kickSeenMs < 0) {
                lastDistIn = distance.getDistance(DistanceUnit.INCH);
                if (lastDistIn > KICK_MIN_DIST_IN) kickSeenMs = kickMs; // kick KICK_WAIT_MS from now
            }
            if (kickAllowed && (distance != null ? kickSeenMs >= 0 && kickMs >= kickSeenMs + KICK_WAIT_MS
                    : kicksThisPress == 0)) {
                kickSeenMs = -1;
                kickerUp = true;
                kickUpTimer.reset();
                kicksThisPress++;
            }
            if (kicker != null) kicker.setPosition(kickerUp ? KICKER_UP : KICKER_DOWN);
            boolean l2Intake = l2 && !r2 && l2Timer.seconds() < L2_MAX_S;
            if (canFeed) {
                // Same ramp as TeleMainTurret.shootIntakePower: START -> END over INTAKE_RAMP_S from the first feed.
                double ramp = Math.min(1, burstTimer.seconds() / INTAKE_RAMP_S);
                double intake = feeding ? INTAKE_SHOOT_START + ramp * (INTAKE_SHOOT_END - INTAKE_SHOOT_START)
                        : l2Intake ? INTAKE_POWER : 0;
                li.setPower(intake);
                ri.setPower(intake);
                blocker.setPosition(burstStarted ? BLOCKER_OPEN : BLOCKER_CLOSED);
            }

            // ── Ripple, only while holding speed with no shot ──
            if (on && !r2 && !spinning) {
                winMin = Math.min(winMin, v);
                winMax = Math.max(winMax, v);
                winErrSum += err;
                winCount++;
                if (rippleTimer.milliseconds() >= RIPPLE_WINDOW_MS) {
                    ripple = winMax - winMin;
                    meanErr = winErrSum / winCount;
                    winMin = 1e9; winMax = -1e9; winErrSum = 0; winCount = 0;
                    rippleTimer.reset();
                }
            } else {
                winMin = 1e9; winMax = -1e9; winErrSum = 0; winCount = 0;
                rippleTimer.reset();
            }

            telemetry.addLine("=== BANG-BANG SHOOTER ===");
            telemetry.addData("Flywheel", "%s  target %.0f  actual %.0f  err %+.0f %s",
                    on ? "ON" : "OFF", target, v, err, ready ? "(READY)" : "");
            telemetry.addData("Power / battery", "%.2f  /  %.2f V", fly.getPower(), batteryV);
            telemetry.addData("PULSE_MS (dpad R/L)", "%.0f ms full-power burst  (now: %s)",
                    BangBangController.PULSE_MS, fly.getMode());
            telemetry.addData("Ripple (max - min, 1 s)", ripple < 0 ? "measuring..." : String.format("%.0f ticks/s", ripple));
            telemetry.addData("Mean error", ripple < 0 ? "-" : String.format("%+.0f ticks/s  (- = sitting above target)", meanErr));
            telemetry.addData("Spin-up to READY", spinUpMs >= 0 ? String.format("%.0f ms", spinUpMs) : spinning ? "..." : "-");
            telemetry.addData("Last burst", String.format("R2 held %.2f s, worst drop %.0f, recovery %s",
                    burstS, worstDrop, recoveryMs >= 0 ? String.format("%.0f ms", recoveryMs) : "-"));
            telemetry.addData("Shot", !canFeed ? "no feed hardware" : !r2
                    ? (l2Intake ? "INTAKING (L2)" : "L2 = load, hold R2 = shoot")
                    : !on ? "turn the wheel ON (A)" : feeding ? "FEEDING"
                    : burstStarted ? "PAUSED - waiting for READY" : "waiting for READY");
            telemetry.addData("Kicker", kicker == null ? "no kicker" : String.format("%s  %d kicks this press%s",
                    kickerUp ? "UP" : "DOWN", kicksThisPress,
                    distance == null ? "  (no distance sensor: 1 per press)" : String.format("  distance %.2f in", lastDistIn)));
            telemetry.addData("Loop time", "%.1f ms", loopMs);
            telemetry.addLine("A on/off | dpad U/D target | dpad R/L PULSE_MS | L2 intake | R2 shoot | Y flower");
            telemetry.update();
        }
    }

    private void setFlower(double position) {
        if (flowerA != null) flowerA.setPosition(position);
        if (flowerB != null) flowerB.setPosition(position);
    }

    /** Same as ShooterTuner: lowest hub voltage, every VOLT_READ_MS, filtered. force = read now, no filter. */
    private void readVolts(boolean force) {
        if (!force && voltTimer.milliseconds() < VOLT_READ_MS) return;
        voltTimer.reset();
        double v = -1;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0 && (v < 0 || r < v)) v = r;
        }
        if (v <= 0) return;
        batteryV = force ? v : batteryV + VOLT_FILTER * (v - batteryV);
    }
}
