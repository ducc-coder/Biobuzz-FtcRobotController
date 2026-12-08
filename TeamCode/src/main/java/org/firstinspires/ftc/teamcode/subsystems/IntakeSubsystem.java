package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;

import java.util.Locale;

/**
 * Subsystem controlling the single-motor front game-piece intake (1 REV {@link DcMotorEx}).
 *
 * <h3>Mechanism Overview</h3>
 * <ul>
 *   <li>Drives compliant wheels / rollers in {@link DcMotor.RunMode#RUN_WITHOUT_ENCODER} mode to
 *       collect BIOBUZZ game pieces (Pollen &amp; Nectar) from the floor or eject jammed/wrong-color pieces.</li>
 *   <li>Exposes live motor current draw in Amps via {@link #getCurrentAmps()} so TeleOp or Autonomous
 *       commands can detect stalls or multi-ball jams.</li>
 *   <li>Gracefully handles missing hardware during build season: if {@link RobotConstants#INTAKE_MOTOR_NAME}
 *       is not yet wired or configured on the Robot Controller, {@link #isHardwarePresent()} returns
 *       {@code false}, all commands safely no-op, and {@link #addTelemetry(Telemetry)} reports a clear warning.</li>
 * </ul>
 *
 * <h3>Student Setup &amp; Direction Verification ({@code // CUSTOMIZE:})</h3>
 * <ol>
 *   <li>Verify the Robot Controller configuration name matches {@link RobotConstants#INTAKE_MOTOR_NAME}.</li>
 *   <li>Command {@link #intake()} at low power in FTControl Panels Configurables: game pieces should be
 *       pulled <b>into</b> the robot. If the rollers push pieces out instead, flip
 *       {@link RobotConstants#INTAKE_MOTOR_REVERSED} (keep {@link RobotConstants#INTAKE_IN_POWER} positive
 *       and {@link RobotConstants#INTAKE_OUT_POWER} negative).</li>
 * </ol>
 */
public class IntakeSubsystem implements Subsystem {

    /** Operating state of the intake rollers. */
    public enum State {
        IDLE,
        INTAKING,
        OUTTAKING
    }

    private static final double POWER_EPSILON = 1e-4;

    private DcMotorEx motor = null;
    private String hardwareError = null;

    private State state = State.IDLE;
    private double currentPower = 0.0;
    private double lastSentPower = Double.NaN;
    private boolean appliedReversed = false;
    private boolean usingPresetPower = false;

    @Override
    public void init(HardwareMap hardwareMap) {
        motor = null;
        hardwareError = null;
        state = State.IDLE;
        currentPower = 0.0;
        lastSentPower = Double.NaN;
        usingPresetPower = false;

        if (hardwareMap == null) {
            hardwareError = "HardwareMap is null";
            return;
        }

        // CUSTOMIZE: Ensure RobotConstants.INTAKE_MOTOR_NAME matches your RC Expansion/Control Hub motor port name.
        try {
            motor = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE_MOTOR_NAME);
            appliedReversed = RobotConstants.INTAKE_MOTOR_REVERSED;
            motor.setDirection(appliedReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0.0);
            lastSentPower = 0.0;
        } catch (Exception e) {
            motor = null;
            hardwareError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }
    }

    /**
     * Runs the intake inward at {@link RobotConstants#INTAKE_IN_POWER} to collect game pieces.
     */
    public void intake() {
        usingPresetPower = true;
        applyCommand(clampPower(RobotConstants.INTAKE_IN_POWER), State.INTAKING);
    }

    /**
     * Runs the intake outward at {@link RobotConstants#INTAKE_OUT_POWER} to eject game pieces or clear jams.
     */
    public void outtake() {
        usingPresetPower = true;
        applyCommand(clampPower(RobotConstants.INTAKE_OUT_POWER), State.OUTTAKING);
    }

    /**
     * Directly sets the open-loop intake motor power in {@code [-1.0, 1.0]} and updates {@link State}.
     *
     * @param power signed motor power ({@code > 0} intakes, {@code < 0} outtakes, {@code 0} stops)
     */
    public void setPower(double power) {
        usingPresetPower = false;
        double clamped = clampPower(power);
        if (Math.abs(clamped) <= POWER_EPSILON) {
            applyCommand(0.0, State.IDLE);
        } else if (clamped > 0.0) {
            applyCommand(clamped, State.INTAKING);
        } else {
            applyCommand(clamped, State.OUTTAKING);
        }
    }

    /**
     * Stops the intake motor immediately and transitions to {@link State#IDLE}.
     */
    @Override
    public void stop() {
        usingPresetPower = false;
        applyCommand(0.0, State.IDLE);
    }

    /**
     * @return current logical {@link State} of the intake
     */
    public State getState() {
        return state;
    }

    /**
     * @return last commanded intake motor power in {@code [-1.0, 1.0]}
     */
    public double getCurrentPower() {
        return currentPower;
    }

    /**
     * Safely reads live motor current draw in Amps for stall / jam detection.
     *
     * @return motor current in Amps, or {@code 0.0} if the motor is not wired or unavailable
     */
    public double getCurrentAmps() {
        if (motor == null) {
            return 0.0;
        }
        try {
            double amps = motor.getCurrent(CurrentUnit.AMPS);
            return Double.isFinite(amps) ? amps : 0.0;
        } catch (Exception e) {
            return 0.0;
        }
    }

    @Override
    public void periodic() {
        if (motor != null && RobotConstants.INTAKE_MOTOR_REVERSED != appliedReversed) {
            // CUSTOMIZE: Live-updates motor direction when toggled in FTControl Panels Configurables.
            appliedReversed = RobotConstants.INTAKE_MOTOR_REVERSED;
            try {
                motor.setDirection(appliedReversed
                        ? DcMotorSimple.Direction.REVERSE
                        : DcMotorSimple.Direction.FORWARD);
                lastSentPower = Double.NaN;
            } catch (Exception ignored) {
            }
        }

        if (usingPresetPower) {
            if (state == State.INTAKING) {
                applyCommand(clampPower(RobotConstants.INTAKE_IN_POWER), State.INTAKING);
            } else if (state == State.OUTTAKING) {
                applyCommand(clampPower(RobotConstants.INTAKE_OUT_POWER), State.OUTTAKING);
            }
        }
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }
        if (!isHardwarePresent()) {
            telemetry.addData("Intake Hardware", "MISSING (" + RobotConstants.INTAKE_MOTOR_NAME + ")");
            if (hardwareError != null) {
                telemetry.addData("Intake Warning", hardwareError);
            }
        } else {
            telemetry.addData("Intake Hardware", "OK");
        }
        telemetry.addData("Intake State", state.name());
        telemetry.addData("Intake Power", String.format(Locale.US, "%.2f", currentPower));
        telemetry.addData("Intake Current (A)", String.format(Locale.US, "%.2f", getCurrentAmps()));
    }

    @Override
    public boolean isHardwarePresent() {
        return motor != null;
    }

    private void applyCommand(double clampedPower, State nextState) {
        this.currentPower = clampedPower;
        this.state = nextState;

        if (motor == null) {
            return;
        }
        if (Double.isNaN(lastSentPower) || Math.abs(clampedPower - lastSentPower) > 1e-6) {
            try {
                motor.setPower(clampedPower);
                lastSentPower = clampedPower;
            } catch (Exception ignored) {
            }
        }
    }

    private static double clampPower(double power) {
        if (!Double.isFinite(power)) {
            return 0.0;
        }
        return Math.max(-1.0, Math.min(1.0, power));
    }
}
