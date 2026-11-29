package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

// ═══════════════════════════════════════════════════════════════════════════════
// Localizer Test — checks Pedro's odometry. The robot is assumed to start DEAD CENTER of the field,
// x=72 y=72, heading 90 deg (facing +y).
//
// INIT: push the robot by hand. The position updates, the motors never get power.
// PLAY: gamepad 1 drives (left stick = drive/strafe, right stick X = turn), same as TeleOp.
//       A = reset the position back to center (72, 72, 90).
//
// WHAT GOOD LOOKS LIKE (robot facing 90 = +y):
//   Push FORWARD 24 in  -> y goes UP by ~24, x stays the same,  X pod count changes.
//   Push LEFT 24 in     -> x goes DOWN by ~24, y stays the same, Y pod count changes.
//   Turn LEFT 90 deg    -> heading goes UP to ~180.
//   Status must say READY. Wrong direction -> that pod's direction in Constants needs flipping.
//   Distance off (e.g. 20 instead of 24) -> pod type / encoder resolution in Constants is wrong.
// ═══════════════════════════════════════════════════════════════════════════════
@TeleOp(name = "Localizer Test", group = "Test")
public class LocalizerTest extends OpMode {

    private static final PoseFactory p = PoseFactory.degrees();
    public static final Pose CENTER = p.of(72, 72, 90);
    private static final double DEADZONE = 0.05;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint; // telemetry only (null = none in the configuration)
    private boolean lastA;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(CENTER);
        List<GoBildaPinpointDriver> pinpoints = hardwareMap.getAll(GoBildaPinpointDriver.class);
        pinpoint = pinpoints.isEmpty() ? null : pinpoints.get(0);
    }

    @Override
    public void init_loop() {
        follower.localizer.update(); // odometry only, no motor power during INIT
        show("INIT: push the robot by hand");
    }

    @Override
    public void start() {
        follower.setPose(CENTER);
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a;
        if (a && !lastA) follower.setPose(CENTER);
        lastA = a;

        // Pedro: +lateral = left, +turn = CCW. Sticks are + to the right, so negate (same as TeleOp).
        follower.manual(deadzone(-gamepad1.left_stick_y),
                -deadzone(gamepad1.left_stick_x),
                -deadzone(gamepad1.right_stick_x));
        follower.update();
        show("Driving: gamepad 1 sticks, A = reset to center");
    }

    private void show(String header) {
        Pose pose = follower.pose();
        telemetry.addLine(header);
        telemetry.addData("Position", "x=%.1f  y=%.1f in  heading=%.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Moved from center", "dx=%+.1f  dy=%+.1f in  dheading=%+.1f deg",
                pose.x() - CENTER.x(), pose.y() - CENTER.y(),
                Math.toDegrees(pose.heading() - CENTER.heading()));
        if (pinpoint == null) {
            telemetry.addLine("Odometry: no goBILDA Pinpoint in the Robot Configuration");
        } else {
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("Pod counts", "X pod %d   Y pod %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.addData("Pinpoint rate", "%.0f Hz", pinpoint.getFrequency());
        }
        telemetry.update();
    }

    private static double deadzone(double v) {
        return Math.abs(v) < DEADZONE ? 0 : v;
    }
}
