package org.firstinspires.ftc.teamcode.Programs;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * New_PID - A standalone TeleOp for shooter testing using PIDF control.
 *
 * <p>Controls a single flywheel motor (DcMotorEx) with a full PIDF loop.
 * Use the D-pad to adjust the target RPM up/down.</p>
 *
 * <b>Controls:</b>
 * <ul>
 *   <li>D-pad Up   - Increase target RPM by 50</li>
 *   <li>D-pad Down - Decrease target RPM by 50</li>
 *   <li>X / A      - Stop motor (set target to 0)</li>
 * </ul>
 *
 * <b>Telemetry:</b>
 * <ul>
 *   <li>Target RPM</li>
 *   <li>Actual RPM</li>
 *   <li>Motor Power</li>
 *   <li>Error (TPS)</li>
 *   <li>Battery Voltage</li>
 * </ul>
 *
 * <p>PIDF equation: output = kP·error + kI·integral + kD·derivative + kF·target</p>
 */
@TeleOp(name = "New_PID Shooter Test", group = "Programs")
public class New_PID extends OpMode {

    // ---------- Hardware ----------
    private DcMotorEx shooterMotor;

    // ---------- PIDF Gains (test values - tune these for your flywheel) ----------
    // Start with kF only to get close, then add kP to reduce steady-state error.
    // kI and kD are usually small or zero for velocity control.
    private static final double KP = 0.0002;   // Proportional gain
    private static final double KI = 0.00000;   // Integral gain
    private static final double KD = 0.00000;   // Derivative gain
    private static final double KF = 0.00038;   // Feedforward gain (dominant term)

    // ---------- Constants ----------
    private static final double TICKS_PER_REV = 28.0;  // Encoder ticks per revolution
    private static final double RPM_STEP = 50.0;       // RPM change per D-pad press
    private static final double MAX_RPM = 6000.0;      // Safety cap

    // ---------- State ----------
    private double targetRPM = 3000;
    private double previousError = 0.0;
    private double integral = 0.0;
    private double lastTime = 0.0;

    // D-pad debounce
    private boolean lastUp = false;
    private boolean lastDown = false;

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        // Get hardware
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");


        // Configure motor
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        timer.reset();
        lastTime = timer.time();

        telemetry.addLine("New_PID Shooter Test initialized");
        telemetry.addLine("Use D-pad Up/Down to adjust RPM");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---------- D-pad RPM control ----------
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        if (up && !lastUp) {
            targetRPM = Math.min(MAX_RPM, targetRPM + RPM_STEP);
        }
        if (down && !lastDown) {
            targetRPM = Math.max(0.0, targetRPM - RPM_STEP);
        }

        lastUp = up;
        lastDown = down;

        // Quick stop
        if (gamepad1.x || gamepad1.a) {
            targetRPM = 0.0;
            integral = 0.0;  // clear integral windup on stop
        }

        // ---------- PIDF calculation ----------
        double now = timer.time();
        double dt = now - lastTime;
        if (dt <= 0.0001) {
            dt = 0.0001;
        }

        // Convert target RPM to TPS (ticks per second)
        double targetTPS = targetRPM / 60.0 * TICKS_PER_REV;

        // Read current velocity in TPS
        double currentTPS = shooterMotor.getVelocity();
        double currentRPM = (currentTPS / TICKS_PER_REV) * 60.0;

        // Error in TPS
        double error = targetTPS - currentTPS;

        // Proportional term
        double proportional = KP * error;

        // Integral term (accumulate error over time)
        integral += error * dt;
        double integralTerm = KI * integral;

        // Derivative term (rate of change of error)
        double derivative = (error - previousError) / dt;
        double derivativeTerm = KD * derivative;

        // Feedforward term (based on target, not error)
        double feedForward = KF * targetTPS;

        // Total output power
        double output = proportional + integralTerm + derivativeTerm + feedForward;

        // Clamp output to [0, 1] (prevent reverse)
        output = Range.clip(output, 0.0, 1.0);

        // Set motor power
        shooterMotor.setPower(output);

        // Save state
        previousError = error;
        lastTime = now;

        // ---------- Telemetry ----------
        telemetry.addData("Status", "Running");
        telemetry.addData("Target RPM", "%.0f", targetRPM);
        telemetry.addData("Actual RPM", "%.0f", currentRPM);
        telemetry.addData("Motor Power", "%.3f", output);
        telemetry.addData("Output (raw)", "%.3f", output);
        telemetry.addData("Error (TPS)", "%.1f", error);

        telemetry.addLine();
        telemetry.addData("PIDF Gains", "kP=%.5f kI=%.5f kD=%.5f kF=%.5f", KP, KI, KD, KF);
        telemetry.addData("D-pad Up/Down", "Adjust RPM +/- %.0f", RPM_STEP);
        telemetry.addData("X / A", "Stop motor");
        telemetry.update();
    }

    @Override
    public void stop() {
        // Turn off motor when op mode ends
        if (shooterMotor != null) {
            shooterMotor.setPower(0.0);
        }
    }
}
