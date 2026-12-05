package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.TurretCodes.BangBangController;
import org.firstinspires.ftc.teamcode.TurretCodes.FlywheelController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;
import java.util.function.DoubleFunction;

// ═══════════════════════════════════════════════════════════════════════════════
// AutoPath — Pedro Pathing 3 auto with turret homing, shooting and kicker.
//
// FLYWHEEL: PIDF (PidfFlywheel below), NOT the bang-bang TeleMainTurret uses.
//   power = (kS + kV * target + kP * (target - speed)) / battery volts, the same law and the same
//   kS / kV / kP as FlywheelController.java ("Test: Shooter Tuner" values). Tune the gains there, not here.
//   SPEED comes from the REV Through Bore position count, like BangBangController (motor.getVelocity()
//   overflows with that encoder), using BangBangController's encoder constants.
//   SAFETY: speed reads clearly NEGATIVE -> power 0 (FAULT). Near full power for STALL_MS while still under
//   half speed during a READY / SHOOT step -> power 0 (STALL, jammed) until that step ends.
//   Telemetry "Shooter" shows the mode.
//
// START: robot at x=56.263, y=10, facing 180 deg.
//
// THE AUTO, in order (PLAN in init(), edit it there):
//   1. PLAY: blocker OPEN. Shooter spins up AND the turret homes like TeleOp (servo up, turn left to
//      the touch sensor, servo down). Turret goes to TURRET_SHOT1.
//      Flywheel ready + turret there -> SHOOT right away. Blocker CLOSED.
//   2. Intake ON. Path 1 (PATH1_SPEED). Wait PATH1_END_INTAKE_S (1 s) intaking. Blocker OPEN. Path 2. Intake OFF. SHOOT (turret stays).
//      Blocker CLOSED.
//   ALL paths run at PATH_SPEED (80 % of full) except path 1 (PATH1_SPEED) and path 5 (full speed).
//   When path 4 ends, the robot's ACTUAL heading is saved and held: during shot 3 (follower.hold) and
//   on paths 5 and 6 (built at that moment with .constant(that heading)). No turning after path 4.
//   3. Flower DOWN, intake ON. Path 3 (drops to PATH3_SLOW_SPEED 0.6 in its last 10 in). Wait INTAKE_S
//      (2 s), intake OFF.
//   4. Turret -> TURRET_SHOT3, shooter -> SHOOTER_TPS_SHOT3, blocker OPEN, path 4 (ends facing 90 deg). SHOOT.
//      Blocker STAYS OPEN from here to the end.
//   5. Back up BACK_UP_IN (15 in) toward field -y, full speed. Shooter -> SHOOTER_TPS_LAST, intake ON. Path 5 (intake on the whole way). Wait INTAKE_S. SHOOT.
//      Intake OFF. Turret -> TURRET_PARK (-200 ticks). Path 6 = park.
//
// BLOCKER: open/closed is set by the BLOCKER_OPEN / BLOCKER_CLOSE plan steps. While a shot is feeding
// it is always open.
// SHOOT: the intake feeds once the flywheel is within FlywheelController.READY_TPS, the turret is
// within 1 deg of its target AND the robot is stopped at its spot (path done, < 2 in/s, < 5 deg/s).
// The feed runs NONSTOP (no pause when a ball drops the flywheel). Shot ends AFTER_KICK_S (100 ms)
// after the kick; no kick (distance too close) -> ends after SHOOT_S (3 s) of feeding.
// While DRIVING with the blocker open the intake is off, so nothing is shot while moving.
// Exception: paths after path 4 (5 and 6) - there the intake may run with the blocker open.
// Never ready -> gives up after SHOOT_S + READY_WAIT_S and the auto goes on.
// KICKER: DOWN all the time. Each shot: KICK_DELAY_S after the feed starts it goes UP,
// gets KICK_TRAVEL_S to reach UP, stays UP KICK_UP_S (50 ms), then DOWN. Never stops the feed.
// The kicker is only UP while the "distance" sensor reads more than KICK_MIN_DIST_IN (2 in); the sensor
// is read every loop while shooting (and in INIT), never while driving.
// INIT: blocker OPEN, turret held at its INIT spot by the turret controller, distance shown on telemetry.
//
// TURRET TICKS count from the REAL zero, the same number as the TeleOp telemetry line
// "Turret ticks from REAL zero". + = left (the way homing turns).
// Homing never hits the sensor (HOME_TIMEOUT_S) -> the INIT spot is used as zero, like TeleOp.
//
// PATH SPEEDS: Pedro 3 has no setMaxPower. The speed cap is the Foresight setting maxPathSpeed
// (a fraction of the tuned maxAchievableForwardVelocity), attached to a path with .with(); Pedro
// applies it only while that path runs (pedropathing.com/docs/pathing/guide/modifiers). Every path
// gets one (atSpeed()), so TeleOp and other OpModes keep full speed.
// Absolute alternative: maxVelocityConstraint.at(inches per second) - 15 in/s was far too slow.
//
// PATHS came from Turtle Tracer. Regenerating them: paste only the new path lines into Paths,
// keep path 4 as .linear(Math.toRadians(187.1), Math.toRadians(90)), and make each path start where
// the one before it ends.
// ═══════════════════════════════════════════════════════════════════════════════
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends OpMode {

    private static final PoseFactory p = PoseFactory.degrees();
    public static final Pose START_POSE = p.of(56.263, 10.000, -180.000);
    // Where path 6 parks (red side). Heading 90 = what path 4 is built to end with; the robot really holds the
    // heading it had when path 4 ended. TeleMainTurret starts from here (mirrored for blue).
    public static final Pose END_POSE = p.of(10.000, 115.564, 90.0);
    // TURRET HAND-OFF to TeleMainTurret: raw turret encoder count where homing hit the touch sensor.
    // Static = survives from auto to TeleOp (same app run; the hub keeps the encoder count). TeleOp then
    // skips homing and works out its angle from this. Power cycle / app restart -> false -> TeleOp homes.
    public static int turretTouchRaw = 0;
    public static boolean turretTouchValid = false;

    // ── Plan values (tune these) ─────────────────────────────────────────────
    private static final int TURRET_SHOT1 = 3375;         // ticks from real zero, shots 1 and 2
    private static final int TURRET_SHOT3 = 850;          // ticks from real zero, shots 3 and 4
    private static final int TURRET_PARK = -200;          // ticks from real zero, end of auto (set during path 6)
    private static final double SHOOTER_TPS = 1150;       // flywheel ticks/s, shots 1 and 2
    private static final double SHOOTER_TPS_SHOT3 = 1100; // flywheel ticks/s, shot 3 (second last). Tune this
    private static final double SHOOTER_TPS_LAST = 1160;  // flywheel ticks/s, LAST shot (shot 4). Tune this
    private static final double PATH1_END_INTAKE_S = 1.0; // end of path 1: stop and intake this long
    private static final double SHOOT_S = 3.0;            // feed time per shot, from the first feed
    private static final double INTAKE_S = 2.0;           // intake time at the end of paths 3 and 5
    // Drive speeds as a fraction of Pedro's full speed (1.0 = full).
    private static final double PATH_SPEED = 0.8;         // paths 2-6: 20 % slower than full
    private static final double PATH1_SPEED = 0.5;        // path 1
    private static final double PATH5_SPEED = 1.0;        // path 5 and the back-up before it: full speed
    private static final double BACK_UP_IN = 15.0;        // before path 5: drive this far toward field -y
    private static final double PATH3_SLOW_LAST_IN = 10.0; // path 3: within this many inches of its end...
    private static final double PATH3_SLOW_SPEED = 0.6;    // ...drop to this fraction of full speed
    private static final double PATH1_TIMEOUT_S = 10.0;   // path 1 only: slow, so it gets more time
    private static final double READY_TIMEOUT_S = 7.0;    // shot 1: max wait for homing + spin-up
    private static final double READY_WAIT_S = 2.0;       // extra wait for flywheel/turret before skipping a shot
    private static final double PATH_TIMEOUT_S = 6.0;     // other paths: not done by then -> next step (stuck)

    // ── Kicker ───────────────────────────────────────────────────────────────
    private static final double KICKER_DOWN = 0.550;
    private static final double KICKER_UP = 0.850;
    private static final double KICK_DELAY_S = 0.750;     // from the first feed of a shot to kicker UP
    private static final double KICK_UP_S = 0.050;        // kicker stays UP this long once it is there, then DOWN
    private static final double KICK_MIN_DIST_IN = 3.0;   // kick only if the "distance" sensor reads MORE than this
    private static final double AFTER_KICK_S = 0.100;     // kicked -> shot ends this long after the kick is done
    // Shoot only when the robot is stopped at its spot: path finished AND slower than these.
    private static final double SHOOT_MAX_SPEED_IN_S = 2.0;
    private static final double SHOOT_MAX_TURN_DEG_S = 5.0;
    // Servo has no position feedback: time for DOWN -> UP. Kick does not reach the top -> raise to 0.3.
    private static final double KICK_TRAVEL_S = 0.200;

    // ── Shooter / intake / servos (copied from TeleMainTurret) ───────────────
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_SHOOT_POWER = 0.8;
    private static final double BLOCKER_CLOSED = 1.0;
    private static final double BLOCKER_OPENED = 0.6;
    private static final double FLOWER_DOWN = 0.15;
    private static final double FLOWER_UP = 0.68;
    private static final double NOMINAL_VOLTAGE = 14.0;
    private static final double VOLT_READ_MS = 250;
    private static final double VOLT_FILTER = 0.2;

    // ── Turret controller (copied from TeleMainTurret) ───────────────────────
    private static final double TICKS_PER_RAD = 4000.0 * (82.0 / 25.0) / (2 * Math.PI);
    private static final double kP = 3.0, kD = 0.20, kS = 0.08;
    private static final double KS_RAMP_RAD = Math.toRadians(2.0);
    private static final double MIN_POWER = 0.20, MAX_POWER = 0.96;
    private static final double MIN_POWER_ERR_RAD = Math.toRadians(0.4);
    private static final double MIN_POWER_SPEED_RAD = Math.toRadians(20);
    private static final double KICK_POWER = 0.70, KICK_RAMP_PER_S = 1.0;
    // Auto: 1 deg (TeleOp uses 2). Any slip past the hold zone gets the breakaway kick, so the turret
    // always returns to its set position, also while shooting. Turret shakes -> raise to 1.5.
    private static final double KICK_ERR_RAD = Math.toRadians(1.0);
    private static final double KICK_MOVING_RAD = Math.toRadians(5);
    private static final double SHOOT_READY_RAD = Math.toRadians(1.0);
    private static final double HOLD_ENTER_RAD = Math.toRadians(0.5);
    private static final double HOLD_EXIT_RAD = SHOOT_READY_RAD;
    private static final double HOLD_MAX_SPEED_RAD = Math.toRadians(5);
    private static final double SPEED_FILTER = 0.3;

    // ── Homing (copied from TeleMainTurret) ──────────────────────────────────
    private enum HomeStep { SERVO_UP, SEEK_SWITCH, SERVO_DOWN, DONE }
    private static final double HOME_SERVO_UP = 0.394, HOME_SERVO_DOWN = 0.0;
    private static final double HOME_POWER = 0.6;         // + = left
    private static final int REAL_ZERO_TICKS_FROM_HOME = -155; // same as TeleOp
    private static final double HOME_SERVO_MS = 300;
    private static final double HOME_TIMEOUT_S = 5.0;

    // ── Plan steps ───────────────────────────────────────────────────────────
    private enum Do { DRIVE, WAIT, READY, SHOOT, INTAKE_ON, INTAKE_OFF, FLOWER_DOWN, TURRET, BLOCKER_OPEN, BLOCKER_CLOSE, SHOOTER_SPEED }

    private static final class Step {
        final Do what;
        final Path path;      // DRIVE
        final DoubleFunction<Path> atHeading; // DRIVE built when it starts, holding the heading path 4 ended with
        final double value;   // DRIVE: timeout seconds, WAIT: seconds, TURRET: ticks from real zero
        Step(Do what, Path path, double value) { this(what, path, null, value); }
        Step(Do what, Path path, DoubleFunction<Path> atHeading, double value) {
            this.what = what; this.path = path; this.atHeading = atHeading; this.value = value;
        }
    }

    /** DRIVE that keeps the robot's heading from the end of path 4 (read on the robot, not 90 on paper). */
    private static Step driveHeld(DoubleFunction<Path> atHeading) {
        return new Step(Do.DRIVE, null, atHeading, PATH_TIMEOUT_S);
    }

    private static Step drive(Path path) { return new Step(Do.DRIVE, path, PATH_TIMEOUT_S); }
    private static Step drive(Path path, double timeoutS) { return new Step(Do.DRIVE, path, timeoutS); }
    private static Step waitS(double seconds) { return new Step(Do.WAIT, null, seconds); }
    private static Step step(Do what) { return new Step(what, null, 0); }
    private static Step turretTo(int ticks) { return new Step(Do.TURRET, null, ticks); }
    private static Step shooterTo(double tps) { return new Step(Do.SHOOTER_SPEED, null, tps); }

    // ── Hardware / state ─────────────────────────────────────────────────────
    private Follower follower;
    private Foresight foresight;            // Pedro's path algorithm: speed caps and speed telemetry
    private DcMotorEx turret, leftShooter, leftIntake, rightIntake;
    private PidfFlywheel flywheel;          // PIDF (FlywheelController gains), speed from the Through Bore
    private Servo flowerA, flowerB, blocker, kicker, homeServo;
    private TouchSensor homeTouch;
    private DistanceSensor distance;        // "distance": kicker only kicks when it reads > KICK_MIN_DIST_IN
    private GoBildaPinpointDriver pinpoint; // odometry chip Pedro reads, telemetry only (null = none found)

    private Step[] plan;
    private Path path3;                     // kept to spot path 3 in the plan (slow end zone)
    private Path path4;                     // kept to find path 4: after it, intake may run while driving
    private int path4Index = -1;            // plan index of the path 4 DRIVE step
    private double heldHeading = Math.toRadians(90); // robot heading when path 4 ended, held to the end
    private Path currentPath;               // path being driven now
    private int stepIndex;                  // plan.length = finished
    private int timeouts;                   // paths that hit their timeout
    private boolean intakeOn = false;
    private boolean blockerPlanOpen = false; // set by BLOCKER_OPEN / BLOCKER_CLOSE steps
    private boolean burstStarted = false;   // feed running in this shot (nonstop once started)
    private double lastDistIn = -1;         // last distance reading, inches (-1 = none yet)
    private double shooterTps = SHOOTER_TPS; // current flywheel target, changed by SHOOTER_SPEED steps
    private boolean kickFired = false;      // kicker went UP in this shot -> shot ends AFTER_KICK_S after the kick
    private double batteryVolts = NOMINAL_VOLTAGE;

    private HomeStep homeStep = HomeStep.DONE;
    private boolean homeFailed = false;
    private int zeroRaw = 0;                // raw turret ticks at the REAL zero
    private int turretTarget = 0;           // ticks from real zero
    private double speedF = 0;              // filtered turret speed, rad/s
    private boolean holding = false;
    private double stuckSinceSec = -1;

    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime burstTimer = new ElapsedTime();
    private final ElapsedTime homeTimer = new ElapsedTime();
    private final ElapsedTime voltTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    // ═════════════════════════════════════════════════════════════════════════
    // OpMode
    // ═════════════════════════════════════════════════════════════════════════
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        if (!(follower.algorithm() instanceof Foresight)) {
            throw new IllegalStateException("AutoPath: follower is not using Foresight, cannot slow path 1");
        }
        foresight = (Foresight) follower.algorithm();

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setPower(0);
        zeroRaw = turret.getCurrentPosition(); // fallback only (homing failed): INIT spot = 0
        turretTouchValid = false;              // new auto: nothing to hand to TeleOp until homing hits the sensor
        homeServo = hardwareMap.get(Servo.class, "homeservo");
        homeTouch = hardwareMap.get(TouchSensor.class, "touch");

        // Same Pinpoint object Pedro's localizer uses. Only its cached values are read (no extra I2C).
        List<GoBildaPinpointDriver> pinpoints = hardwareMap.getAll(GoBildaPinpointDriver.class);
        pinpoint = pinpoints.isEmpty() ? null : pinpoints.get(0);

        leftShooter = hardwareMap.get(DcMotorEx.class, "ls");
        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE); // same as TeleOp (2026-12-04: FORWARD spun backwards)
        flywheel = new PidfFlywheel(leftShooter); // RUN_WITHOUT_ENCODER + FLOAT, power 0

        leftIntake = hardwareMap.get(DcMotorEx.class, "li");
        rightIntake = hardwareMap.get(DcMotorEx.class, "ri");
        leftIntake.setDirection(DcMotorSimple.Direction.FORWARD);
        rightIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        leftIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flowerA = hardwareMap.get(Servo.class, "linkageright");
        flowerB = hardwareMap.get(Servo.class, "linkageleft");
        flowerA.setDirection(Servo.Direction.FORWARD);
        flowerB.setDirection(Servo.Direction.REVERSE);
        setFlower(FLOWER_UP);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(BLOCKER_OPENED); // open through INIT and the first shot

        distance = hardwareMap.get(DistanceSensor.class, "distance");

        kicker = hardwareMap.get(Servo.class, "kicker");
        kicker.setPosition(KICKER_DOWN);

        Paths paths = new Paths();
        path3 = atSpeed(paths.line3, PATH_SPEED);
        path4 = atSpeed(paths.line4, PATH_SPEED);
        // Speeds: maxPathSpeed = fraction of Pedro's full speed, attached to each path with .with(), so it
        // only applies while that path runs (TeleOp and other OpModes keep full speed).
        plan = new Step[] {
                // 1. blocker open, home + spin up, turret to shot 1, shoot, blocker closed
                step(Do.BLOCKER_OPEN), turretTo(TURRET_SHOT1), step(Do.READY), step(Do.SHOOT),
                step(Do.BLOCKER_CLOSE),
                // 2. intake through path 1 (slowest), blocker open after path 1, path 2, shoot, blocker closed
                step(Do.INTAKE_ON), drive(atSpeed(paths.line1, PATH1_SPEED), PATH1_TIMEOUT_S),
                waitS(PATH1_END_INTAKE_S), // stopped at the end of path 1, intake still on
                step(Do.BLOCKER_OPEN), drive(atSpeed(paths.line2, PATH_SPEED)), step(Do.INTAKE_OFF),
                step(Do.SHOOT), step(Do.BLOCKER_CLOSE),
                // 3. flower down, intake ON through path 3 (slows near its end) and the wait, intake OFF
                step(Do.FLOWER_DOWN), step(Do.INTAKE_ON), drive(path3),
                waitS(INTAKE_S), step(Do.INTAKE_OFF),
                // 4. turret to shot 3, blocker open from the start of path 4 to the end, shoot
                turretTo(TURRET_SHOT3), shooterTo(SHOOTER_TPS_SHOT3), step(Do.BLOCKER_OPEN), drive(path4),
                step(Do.SHOOT),
                // 5. 15 in toward field -y (full speed), path 5, intake, shoot, park
                driveHeld(h -> atSpeed(paths.backUp(h), PATH5_SPEED)),
                shooterTo(SHOOTER_TPS_LAST), step(Do.INTAKE_ON), driveHeld(h -> atSpeed(paths.line5(h), PATH5_SPEED)),
                waitS(INTAKE_S), step(Do.SHOOT),
                // 6. turret to its end-of-auto spot, then park (turret turns while the robot drives)
                step(Do.INTAKE_OFF), turretTo(TURRET_PARK), driveHeld(h -> atSpeed(paths.line6(h), PATH_SPEED)),
        };
        for (int i = 0; i < plan.length; i++) if (plan[i].path == path4) path4Index = i;
    }

    @Override
    public void init_loop() {
        follower.localizer.update(); // read odometry only, the drive motors get no power during INIT
        readVolts(false);
        // Turret: held where it was at INIT (target 0 = INIT spot, not homed yet) by the normal controller.
        turret.setPower(clamp(turretPower() * NOMINAL_VOLTAGE / batteryVolts, -1, 1));
        blocker.setPosition(BLOCKER_OPENED);
        lastDistIn = distance.getDistance(DistanceUnit.INCH);
        addPosition(follower.pose());
        telemetry.addData("Distance sensor", "%.2f in  (kicker kicks when > %.1f)", lastDistIn, KICK_MIN_DIST_IN);
        telemetry.addData("Turret ticks from INIT spot", "%d  %s", turretTicks(), holding ? "(HOLD)" : "");
        telemetry.addData("Place robot at", "x=%.1f y=%.1f h=%.0f deg",
                START_POSE.x(), START_POSE.y(), Math.toDegrees(START_POSE.heading()));
        telemetry.addData("Touch sensor", homeTouch.isPressed() ? "PRESSED" : "not pressed");
        telemetry.addData("Pedro max forward velocity", "%.1f in/s (tuned value)",
                foresight.config.maxAchievableForwardVelocity.get());
        telemetry.addLine("Turret homes on PLAY while the shooter spins up.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(START_POSE); // re-set in case the robot was bumped during INIT
        readVolts(true);
        matchTimer.reset();
        nextHomeStep(HomeStep.SERVO_UP);
        stepIndex = 0;
        timeouts = 0;
        beginStep();
    }

    @Override
    public void loop() {
        follower.update();
        readVolts(false);

        // Advance through the plan. Instant steps (intake / flower / turret / blocker) finish in the same loop.
        while (stepIndex < plan.length && stepDone(plan[stepIndex])) {
            // Path 4 done: keep the heading the robot has RIGHT NOW (not the path's 90 on paper), so it
            // does not turn while shooting or on paths 5 and 6.
            if (stepIndex == path4Index) {
                Pose here = follower.pose();
                heldHeading = here.heading();
                follower.hold(here);
            }
            stepIndex++;
            if (stepIndex < plan.length) beginStep();
        }
        Do now = stepIndex < plan.length ? plan[stepIndex].what : null;
        boolean shooting = now == Do.SHOOT;

        // Path 3 slow end: within PATH3_SLOW_LAST_IN of its end, cap speed at PATH3_SLOW_SPEED.
        // Straight-line distance to the end (not Pedro's remainingDistance: it still holds the
        // previous path's value on a new path's first loop). Pedro puts the cap back when path 3 ends.
        if (now == Do.DRIVE && plan[stepIndex].path == path3) {
            Pose pose = follower.pose(), end = path3.endPose();
            if (Math.hypot(end.x() - pose.x(), end.y() - pose.y()) <= PATH3_SLOW_LAST_IN) {
                foresight.config.maxPathSpeed.set(PATH3_SLOW_SPEED);
            }
        }

        // Flywheel: on from PLAY until the end.
        flywheel.setTarget(now != null ? shooterTps : 0);
        // Full power only on the first spin-up (READY) and while a shot step runs; capped while driving.
        flywheel.setShooting(now == Do.READY || shooting);
        flywheel.update(batteryVolts);
        double flyErr = flywheel.getError(); // + = slower than target

        // Feed: starts once the flywheel is at speed and the turret is on target, then runs NONSTOP
        // for SHOOT_S. (TeleOp pauses the feed when a shot drops the flywheel; the auto does not.)
        if (shooting && !burstStarted && flywheelReady() && turretOnTarget() && robotStopped()) {
            burstTimer.reset();
            burstStarted = true;
        }

        turret.setPower(clamp(turretPower() * NOMINAL_VOLTAGE / batteryVolts, -1, 1));

        boolean blockerOpen = blockerPlanOpen || (shooting && burstStarted);
        double intakePower = shooting ? (burstStarted ? INTAKE_SHOOT_POWER : 0) : (intakeOn ? INTAKE_POWER : 0);
        // Never shoot while moving: blocker open + driving -> intake off, so no ball reaches the flywheel.
        // Exception: the paths AFTER path 4 (5 and 6), where the intake may run with the blocker open.
        if (blockerOpen && now == Do.DRIVE && stepIndex <= path4Index) intakePower = 0;
        leftIntake.setPower(intakePower);
        rightIntake.setPower(intakePower);
        blocker.setPosition(blockerOpen ? BLOCKER_OPENED : BLOCKER_CLOSED);

        // Kicker: DOWN except once per shot: UP from KICK_DELAY_S after the first feed, for travel + KICK_UP_S.
        // Distance is read EVERY loop while shooting (only then: reads are slow). Kicker is UP only while
        // in the kick window AND the reading is > KICK_MIN_DIST_IN; drops to that or less -> DOWN at once.
        if (shooting) lastDistIn = distance.getDistance(DistanceUnit.INCH);
        double sinceFeed = burstTimer.seconds();
        boolean kickWindow = shooting && burstStarted
                && sinceFeed >= KICK_DELAY_S && sinceFeed < KICK_DELAY_S + KICK_TRAVEL_S + KICK_UP_S;
        boolean kickerUp = kickWindow && lastDistIn > KICK_MIN_DIST_IN;
        if (kickerUp) kickFired = true;
        kicker.setPosition(kickerUp ? KICKER_UP : KICKER_DOWN);

        addPosition(follower.pose());
        if (now == Do.DRIVE) {
            Pose end = currentPath.endPose();
            telemetry.addData("Driving to", "x=%.1f y=%.1f h=%.0f deg",
                    end.x(), end.y(), Math.toDegrees(end.heading()));
        }
        telemetry.addData("Step", now != null ? (stepIndex + 1) + " / " + plan.length + "  " + now : "DONE");
        telemetry.addData("Shooter", "target=%.0f actual=%.0f err=%+.0f power=%.2f %s %s",
                flywheel.getTarget(), flywheel.getVelocity(), flyErr, flywheel.getPower(),
                flywheel.getMode(), flywheelReady() ? "(READY)" : "");
        telemetry.addData("Turret ticks from REAL zero", "%d  target %d  %s%s", turretTicks(), turretTarget,
                homeStep != HomeStep.DONE ? "HOMING " + homeStep : holding ? "(HOLD)" : "",
                homeFailed ? "  HOMING FAILED - INIT spot is 0" : "");
        telemetry.addData("Intake / blocker / kicker", "%.1f / %s / %s", intakePower,
                blockerOpen ? "OPEN" : "CLOSED", kickerUp ? "UP" : "DOWN");
        telemetry.addData("Distance", "%.2f in  %s", lastDistIn,
                shooting ? (lastDistIn > KICK_MIN_DIST_IN ? "(kick allowed)" : "(too close, no kick)")
                        : "(not read: only while shooting)");
        // While driving: "cap" reads PATH1_SPEED / PATH_SPEED (Infinity when stopped) and "target" = cap x the INIT
        // "Pedro max forward velocity". Target far above actual -> that tuned max is too high, so the
        // fraction cannot slow the robot: tell me the INIT number and the actual speed.
        // Actual = robot speed from the localizer. Not follower.tangentialVelocity(): that needs a path
        // and crashes (null Vector2D) before the first path starts.
        telemetry.addData("Path speed", "target %.1f  actual %.1f in/s  (cap %.2f of full)",
                foresight.targetVelocity(), follower.velocity().toVector2D().magnitude(),
                foresight.config.maxPathSpeed.get());
        telemetry.addData("Time", "%.1f s (paths timed out: %d)", matchTimer.seconds(), timeouts);
        telemetry.addData("Battery", "%.2f V", batteryVolts);
        telemetry.update();

        if (now == null) requestOpModeStop();
    }

    @Override
    public void stop() {
        // Ends the path and puts Pedro's speed caps back to normal, so TeleOp is not left slowed down.
        if (follower != null) follower.stop();
        if (flywheel != null) flywheel.stop();
        if (leftIntake != null) leftIntake.setPower(0);
        if (rightIntake != null) rightIntake.setPower(0);
        if (turret != null) turret.setPower(0);
        if (homeServo != null) homeServo.setPosition(HOME_SERVO_DOWN);
        if (blocker != null) blocker.setPosition(BLOCKER_CLOSED);
        if (kicker != null) kicker.setPosition(KICKER_DOWN);
    }

    // ═════════════════════════════════════════════════════════════════════════
    // Plan
    // ═════════════════════════════════════════════════════════════════════════
    private void beginStep() {
        Step s = plan[stepIndex];
        stepTimer.reset();
        switch (s.what) {
            case DRIVE:
                currentPath = s.atHeading != null ? s.atHeading.apply(heldHeading) : s.path;
                follower.follow(currentPath);
                break;
            case SHOOT: burstStarted = false; kickFired = false; break;
            case INTAKE_ON: intakeOn = true; break;
            case INTAKE_OFF: intakeOn = false; break;
            case FLOWER_DOWN: setFlower(FLOWER_DOWN); break;
            case TURRET: turretTarget = (int) s.value; break;
            case SHOOTER_SPEED: shooterTps = s.value; break;
            case BLOCKER_OPEN: blockerPlanOpen = true; break;
            case BLOCKER_CLOSE: blockerPlanOpen = false; break;
            default: break;
        }
    }

    private boolean stepDone(Step s) {
        switch (s.what) {
            case DRIVE:
                if (!follower.isBusy()) return true;
                if (stepTimer.seconds() > s.value) { timeouts++; return true; }
                return false;
            case WAIT:
                return stepTimer.seconds() >= s.value;
            case READY:
                return (homeStep == HomeStep.DONE && turretOnTarget() && flywheelReady())
                        || stepTimer.seconds() >= READY_TIMEOUT_S;
            case SHOOT:
                // Kicked -> done AFTER_KICK_S after the kick ends. No kick -> the SHOOT_S time rule.
                if (kickFired) {
                    return burstTimer.seconds() >= KICK_DELAY_S + KICK_TRAVEL_S + KICK_UP_S + AFTER_KICK_S;
                }
                return (burstStarted && burstTimer.seconds() >= SHOOT_S)
                        || stepTimer.seconds() >= SHOOT_S + READY_WAIT_S;
            default:
                return true; // INTAKE_ON/OFF, FLOWER_DOWN, TURRET, BLOCKER_OPEN/CLOSE, SHOOTER_SPEED: done when started
        }
    }

    // ═════════════════════════════════════════════════════════════════════════
    // Turret
    // ═════════════════════════════════════════════════════════════════════════
    private int turretTicks() {
        return turret.getCurrentPosition() - zeroRaw;
    }

    private boolean turretOnTarget() {
        return homeStep == HomeStep.DONE
                && Math.abs(turretTarget - turretTicks()) / TICKS_PER_RAD <= SHOOT_READY_RAD;
    }

    /** Path finished and the robot has (almost) stopped moving and turning. */
    private boolean robotStopped() {
        Velocity v = follower.velocity();
        return !follower.isBusy()
                && Math.hypot(v.vx, v.vy) < SHOOT_MAX_SPEED_IN_S
                && Math.abs(Math.toDegrees(v.omega)) < SHOOT_MAX_TURN_DEG_S;
    }

    private boolean flywheelReady() {
        return Math.abs(flywheel.getError()) <= FlywheelController.READY_TPS;
    }

    /**
     * TeleOp turret controller without goal tracking: kP + kD + kS, min power, breakaway kick, hold zone.
     * Same rules while shooting (TeleOp loosens the hold to 2 deg and turns the kick off during shots;
     * here that let ball hits push the turret off and the last balls missed).
     */
    private double turretPower() {
        if (homeStep != HomeStep.DONE) return homingPower();

        double err = (turretTarget - turretTicks()) / TICKS_PER_RAD;
        speedF += SPEED_FILTER * (turret.getVelocity() / TICKS_PER_RAD - speedF);
        double speed = speedF;

        // HOLD ZONE: settled on target -> power 0, BRAKE holds. Corrects again past the exit angle.
        if (holding) {
            if (Math.abs(err) > HOLD_EXIT_RAD) holding = false;
        } else if (Math.abs(err) < HOLD_ENTER_RAD && Math.abs(speed) < HOLD_MAX_SPEED_RAD) {
            holding = true;
        }
        if (holding) {
            stuckSinceSec = -1;
            return 0;
        }

        double power = kP * err - kD * speed + clamp(err / KS_RAMP_RAD, -1, 1) * kS;
        if (Math.abs(err) > MIN_POWER_ERR_RAD && Math.abs(speed) < MIN_POWER_SPEED_RAD
                && Math.abs(power) < MIN_POWER) {
            power = Math.signum(err) * MIN_POWER;
        }
        power = clamp(power, -MAX_POWER, MAX_POWER);

        // Breakaway kick: stuck off target -> ramp power up until it moves (from standstill the turret
        // needs ~0.7, MIN_POWER alone cannot move it). On while shooting too.
        boolean stuck = Math.abs(err) > KICK_ERR_RAD && Math.abs(speed) < KICK_MOVING_RAD;
        if (!stuck) {
            stuckSinceSec = -1;
        } else {
            double t = matchTimer.seconds();
            if (stuckSinceSec < 0) stuckSinceSec = t;
            double kick = Math.min(KICK_POWER, MIN_POWER + KICK_RAMP_PER_S * (t - stuckSinceSec));
            if (kick > Math.abs(power)) power = Math.signum(err) * kick;
        }
        return power;
    }

    private void nextHomeStep(HomeStep step) {
        homeStep = step;
        homeTimer.reset();
    }

    /** Same as TeleOp: servo up -> left until the touch sensor -> servo down -> DONE. */
    private double homingPower() {
        switch (homeStep) {
            case SERVO_UP:
                homeServo.setPosition(HOME_SERVO_UP);
                if (homeTimer.milliseconds() >= HOME_SERVO_MS) nextHomeStep(HomeStep.SEEK_SWITCH);
                return 0;
            case SEEK_SWITCH:
                if (homeTouch.isPressed()) {
                    zeroRaw = turret.getCurrentPosition() + REAL_ZERO_TICKS_FROM_HOME; // sensor spot = 404 from real zero
                    turretTouchRaw = turret.getCurrentPosition(); // handed to TeleOp (no re-homing there)
                    turretTouchValid = true;
                    nextHomeStep(HomeStep.SERVO_DOWN);
                    return 0;
                }
                if (homeTimer.seconds() > HOME_TIMEOUT_S) { // never hit: keep INIT zero
                    homeFailed = true;
                    nextHomeStep(HomeStep.SERVO_DOWN);
                    return 0;
                }
                return HOME_POWER;
            case SERVO_DOWN: // turret held still until the sensor arm is clear
                homeServo.setPosition(HOME_SERVO_DOWN);
                if (homeTimer.milliseconds() >= HOME_SERVO_MS) homeStep = HomeStep.DONE;
                return 0;
            default:
                return 0;
        }
    }

    // ═════════════════════════════════════════════════════════════════════════
    // Helpers
    // ═════════════════════════════════════════════════════════════════════════
    /**
     * Robot position from Pedro's localizer (field inches, heading degrees), plus the Pinpoint's own
     * status and raw pod counts. Push the robot by hand in INIT: X pod / Y pod counts must change.
     * Counts stay the same -> pods unplugged or in the wrong ports. Status not READY -> see the line.
     */
    private void addPosition(Pose pose) {
        telemetry.addData("Robot position", "x=%.1f in  y=%.1f in  heading=%.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (pinpoint == null) {
            telemetry.addLine("Odometry: no goBILDA Pinpoint in the Robot Configuration");
        } else {
            telemetry.addData("Odometry", "Pinpoint %s  X pod %d  Y pod %d  (%.0f Hz)",
                    pinpoint.getDeviceStatus(), pinpoint.getEncoderX(), pinpoint.getEncoderY(),
                    pinpoint.getFrequency());
        }
    }

    /**
     * Shooter PIDF for the auto: FlywheelController.computePower (kS / kV / kP from FlywheelController.java)
     * on the speed from the Through Bore position count. Same methods the auto used on BangBangController.
     */
    static final class PidfFlywheel {
        static final double FAULT_TPS = 100;       // speed below -this = reading is backwards: power 0
        static final double STALL_MS = 1500;       // near full power this long ...
        static final double STALL_FRACTION = 0.5;  // ... and still under this x target = jammed: power 0
        static final double STALL_POWER = 0.95;    // "near full power"

        private final DcMotorEx motor;
        private double target = 0, velocity = 0, power = 0;
        private int lastPos = 0;
        private long lastNs = -1;          // -1 = no read yet
        private boolean shooting = false;  // READY / SHOOT step running: the stall check is armed
        private boolean stalled = false;
        private long fullSinceNs = -1;     // when power went near full, -1 = not near full
        private String mode = "OFF";

        PidfFlywheel(DcMotorEx motor) {
            this.motor = motor;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, no braking shock
            motor.setPower(0);
        }

        void setTarget(double ticksPerSec) { target = Math.max(0, ticksPerSec); }

        /** true during READY / SHOOT steps. false clears a stall (the jammed shot is over). */
        void setShooting(boolean shooting) {
            this.shooting = shooting;
            if (!shooting) { stalled = false; fullSinceNs = -1; }
        }

        /** Reads the speed and sends the new power. Call once per loop. */
        void update(double batteryVolts) {
            long now = System.nanoTime();
            int pos = motor.getCurrentPosition();
            if (lastNs >= 0 && now > lastNs) { // old motor-encoder units (28 / turn): the tuned numbers stay valid
                velocity = BangBangController.ENCODER_SIGN * (pos - lastPos) / ((now - lastNs) / 1e9)
                        * BangBangController.OLD_TICKS_PER_REV / BangBangController.SENSOR_COUNTS_PER_REV;
            }
            lastPos = pos;
            lastNs = now;

            if (target <= 0 || batteryVolts <= 0) { power = 0; stalled = false; fullSinceNs = -1; mode = "OFF"; }
            else if (velocity < -FAULT_TPS) { power = 0; fullSinceNs = -1; mode = "FAULT: SPEED READS NEGATIVE"; }
            else if (stalled) { power = 0; mode = "STALL: JAMMED?"; }
            else {
                power = FlywheelController.computePower(target, velocity, batteryVolts);
                mode = "PIDF";
                if (power >= STALL_POWER && shooting) {
                    if (fullSinceNs < 0) fullSinceNs = now;
                    if ((now - fullSinceNs) / 1e6 > STALL_MS && velocity < STALL_FRACTION * target) {
                        stalled = true; power = 0; mode = "STALL: JAMMED?";
                    }
                } else {
                    fullSinceNs = -1;
                }
            }
            motor.setPower(power);
        }

        void stop() { target = 0; power = 0; mode = "OFF"; motor.setPower(0); }

        double getTarget() { return target; }
        double getVelocity() { return velocity; }
        double getPower() { return power; }
        /** + = slower than target. */
        double getError() { return target - velocity; }
        String getMode() { return mode; }
    }

    /** This path with Pedro's speed cap at this fraction of full speed, only while it runs. */
    private Path atSpeed(Path path, double fraction) {
        return path.with(foresight.config.maxPathSpeed.at(fraction));
    }

    private void setFlower(double position) {
        flowerA.setPosition(position);
        flowerB.setPosition(position);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Lowest hub voltage, filtered, read every VOLT_READ_MS. force = read now, no filter. */
    private void readVolts(boolean force) {
        if (!force && voltTimer.milliseconds() < VOLT_READ_MS) return;
        voltTimer.reset();
        double v = -1;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0 && (v < 0 || r < v)) v = r;
        }
        if (v <= 0) return; // no reading: keep last value
        batteryVolts = force ? v : batteryVolts + VOLT_FILTER * (v - batteryVolts);
    }

    // ═════════════════════════════════════════════════════════════════════════
    // Paths (Turtle Tracer; path 4 heading edited to end at 90 deg, path 6 starts where path 5 ends)
    // ═════════════════════════════════════════════════════════════════════════
    public static class Paths {

        private static final PoseFactory p = PoseFactory.degrees();
        public final Path line1, line2, line3, line4;

        /** Paths 5 and 6 hold heading h (radians): the robot's heading when path 4 ended. */
        /** Before path 5: 15 in toward field -y (away from the wall) from where path 4 ends. */
        public Path backUp(double h) {
            return line(p.of(52.000, 127.566, 0.0), p.of(52.000, 127.566 - BACK_UP_IN, 0.0)).constant(h);
        }

        public Path line5(double h) { // starts where backUp ends
            return line(p.of(52.000, 127.566 - BACK_UP_IN, 0.0), p.of(52.000, 130.000, 0.0)).constant(h);
        }

        public Path line6(double h) {
            return line(p.of(52.000, 130.000, 0.0), p.of(END_POSE.x(), END_POSE.y(), 0.0)).constant(h);
        }

        public Paths() {
            line1 = curve(
                    p.of(56.263, 8.000, 0.0),
                    p.of(17.306, 16.306, 0.0),
                    p.of(27.464, 12.102, 0.0),
                    p.of(11.234, 10.000, 0.0)
            ).tangent();
            line2 = line(p.of(11.234, 10.000, 0.0), p.of(56.263, 12.000, 0.0)).constant(Math.toRadians(180));
            line3 = curve(
                    p.of(56.263, 12.000, 0.0), // starts where path 2 now ends (y=12)
                    p.of(39.281, 52.000, 0.0),
                    p.of(16.000, 51.351, 0.0)
            ).tangent();
            line4 = line(p.of(16.000, 51.351, 0.0), p.of(52.000, 127.566, 0.0))
                    .linear(Math.toRadians(187.1), Math.toRadians(90));
        }
    }
}
