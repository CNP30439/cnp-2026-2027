package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

// ═══════════════════════════════════════════════════════════════════════════════
// FlywheelController.java — one velocity controller for the shooter flywheel.
// Used by BOTH ShooterTuner and TeleMainTurret, so the gains the tuner finds behave the same in TeleOp.
//
//   volts = kS + kV * target + kP * (target - velocity)
//   power = volts / battery volts          (clamped 0..1, never drives the wheel backwards)
//
// kS and kV are in VOLTS, so the same numbers work on a 12.5 V or a 14 V battery.
// The motor runs RUN_WITHOUT_ENCODER (the encoder still reads velocity): the hub's built-in
// velocity PIDF is not used, so there is no setPIDFCoefficients and no NOMINAL_VOLTAGE guess.
//
// HOW TO GET THE NUMBERS: run "Test: Shooter Tuner", copy kS / kV / kP from its screen into the
// three lines below, rebuild. The tuner starts from these values when you skip characterization.
// The tuner changes these fields while it runs, and the changed values stay active (TeleOp too)
// until the Robot Controller app restarts. Only what is written here survives a restart.
// ═══════════════════════════════════════════════════════════════════════════════
public class FlywheelController {

    // Seed values: kV = the OLD hub feedforward (F 13.0149 at "14 V nominal") written in volts,
    // 13.0149 * 14 / 32767 = 0.00556 V per tick/s, no kS. kP is a starting guess and is about 35x stronger
    // than the old hub P (1.5 = about 0.0006 V per tick/s). So even before tuning, the real wheel speed at
    // the same target can differ from the old code: re-check where shots land. Run the tuner, replace all three.
    public static double kS = 0.4796;    // volts that just overcome friction
    public static double kV = 0.004853;  // volts per tick/s of target
    public static double kP = 0.12;      // volts per tick/s of error (spin-up and recovery after a shot)

    // "At speed": within this many ticks/s of target. TeleOp only feeds balls inside it; the tuner times
    // spin-up and recovery against it. Shots still vary a lot -> lower it. Waits too long -> raise it.
    public static final double READY_TPS = 40;

    private final DcMotorEx motor;
    private double target = 0;      // ticks/s
    private double velocity = 0;    // ticks/s, read in update()
    private double power = 0;

    public FlywheelController(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, no braking shock
        motor.setPower(0);
    }

    public void setTarget(double ticksPerSec) {
        target = Math.max(0, ticksPerSec);
    }

    /** Reads the velocity and sends the new power. Call once per loop. */
    public void update(double batteryVolts) {
        velocity = motor.getVelocity();
        power = computePower(target, velocity, batteryVolts);
        motor.setPower(power);
    }

    /** The control law, kept pure so it can be checked without hardware. */
    public static double computePower(double target, double velocity, double batteryVolts) {
        if (target <= 0 || batteryVolts <= 0) return 0;
        double volts = kS + kV * target + kP * (target - velocity);
        return Math.max(0, Math.min(1, volts / batteryVolts));
    }

    /** Fastest target this battery can hold (full power, no error). */
    public static double maxReachable(double batteryVolts) {
        return kV > 0 ? Math.max(0, (batteryVolts - kS) / kV) : 0;
    }

    public void stop() {
        target = 0;
        power = 0;
        motor.setPower(0);
    }

    public double getTarget() { return target; }
    public double getVelocity() { return velocity; }
    public double getPower() { return power; }
    /** + = slower than target. */
    public double getError() { return target - velocity; }

    /**
     * Least-squares line volts = kS + kV * velocity through the (velocity, volts) points.
     * Returns {kS, kV, r2}, or null if there are fewer than 2 points or all velocities are equal.
     */
    public static double[] fitFeedforward(double[] velocity, double[] volts, int n) {
        if (n < 2) return null;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sx += velocity[i]; sy += volts[i];
            sxx += velocity[i] * velocity[i]; sxy += velocity[i] * volts[i];
        }
        double den = n * sxx - sx * sx;
        if (Math.abs(den) < 1e-9) return null;
        double slope = (n * sxy - sx * sy) / den;
        double intercept = (sy - slope * sx) / n;

        double mean = sy / n, ssTot = 0, ssRes = 0;
        for (int i = 0; i < n; i++) {
            double fit = intercept + slope * velocity[i];
            ssRes += (volts[i] - fit) * (volts[i] - fit);
            ssTot += (volts[i] - mean) * (volts[i] - mean);
        }
        double r2 = ssTot > 0 ? 1 - ssRes / ssTot : 1;
        return new double[]{intercept, slope, r2};
    }
}
