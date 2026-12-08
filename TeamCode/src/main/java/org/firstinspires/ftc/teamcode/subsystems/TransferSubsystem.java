package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;

import java.util.Locale;

/**
 * Subsystem controlling the internal game-piece transfer / indexer stage between the intake and
 * the turret/flywheel shooter (1 REV {@link DcMotorEx} + 1 continuous Axon Mini {@link CRServo}).
 *
 * <h3>CRITICAL HARDWARE REQUIREMENT — AXON MINI PROGRAMMER</h3>
 * <p><b>The Axon Mini servo ({@link RobotConstants#TRANSFER_SERVO_NAME}) MUST be programmed to
 * Continuous Rotation (CR) mode using the Axon Programmer before running on the robot!</b>
 * In default positional mode, a {@code CRServo} PWM signal commands a fixed angle rather than
 * continuous roller rotation, which can stall the servo against game pieces.</p>
 *
 * <h3>Student Setup &amp; Direction Verification ({@code // CUSTOMIZE:})</h3>
 * <ol>
 *   <li>Confirm RC hardware configuration names match {@link RobotConstants#TRANSFER_MOTOR_NAME}
 *       (Motor port) and {@link RobotConstants#TRANSFER_SERVO_NAME} (Continuous Rotation Servo port).</li>
 *   <li>Test motor and CRServo directions <b>independently</b> using {@link #setPowers(double, double)}:
 *     <ul>
 *       <li>Call {@code setPowers(0.3, 0.0)}: verify the REV transfer motor moves a game piece
 *           <b>toward the flywheel</b>. If backwards, flip {@link RobotConstants#TRANSFER_MOTOR_REVERSED}.</li>
 *       <li>Call {@code setPowers(0.0, 0.3)}: verify the Axon Mini kicker/feeder roller also pushes
 *           the game piece <b>into the flywheel</b> (not fighting the transfer motor!). If backwards,
 *           flip {@link RobotConstants#TRANSFER_SERVO_REVERSED}.</li>
 *     </ul>
 *   </li>
 *   <li>Each device is looked up in its own {@code try/catch}, so you can bench-test with only the
 *       motor or only the Axon Mini plugged in without crashing the OpMode.</li>
 * </ol>
 */
public class TransferSubsystem implements Subsystem {

    /** Operating state of the transfer motor and Axon Mini feeder CRServo. */
    public enum State {
        IDLE,
        FEEDING,
        REVERSING,
        CUSTOM
    }

    private static final double POWER_EPSILON = 1e-4;

    private DcMotorEx transferMotor = null;
    private CRServo transferServo = null;

    private String motorError = null;
    private String servoError = null;

    private State state = State.IDLE;
    private double currentMotorPower = 0.0;
    private double currentServoPower = 0.0;
    private double lastSentMotorPower = Double.NaN;
    private double lastSentServoPower = Double.NaN;

    private boolean appliedMotorReversed = false;
    private boolean appliedServoReversed = false;

    @Override
    public void init(HardwareMap hardwareMap) {
        transferMotor = null;
        transferServo = null;
        motorError = null;
        servoError = null;
        state = State.IDLE;
        currentMotorPower = 0.0;
        currentServoPower = 0.0;
        lastSentMotorPower = Double.NaN;
        lastSentServoPower = Double.NaN;

        if (hardwareMap == null) {
            motorError = "HardwareMap is null";
            servoError = "HardwareMap is null";
            return;
        }

        // CUSTOMIZE: Check RobotConstants.TRANSFER_MOTOR_NAME and TRANSFER_MOTOR_REVERSED on your robot.
        try {
            transferMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.TRANSFER_MOTOR_NAME);
            appliedMotorReversed = RobotConstants.TRANSFER_MOTOR_REVERSED;
            transferMotor.setDirection(appliedMotorReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // BRAKE prevents staged game pieces from creeping into the spinning flywheel prematurely.
            transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            transferMotor.setPower(0.0);
            lastSentMotorPower = 0.0;
        } catch (Exception e) {
            transferMotor = null;
            motorError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }

        // CUSTOMIZE: Program Axon Mini to Continuous mode in Axon Programmer, and verify TRANSFER_SERVO_REVERSED.
        try {
            transferServo = hardwareMap.get(CRServo.class, RobotConstants.TRANSFER_SERVO_NAME);
            appliedServoReversed = RobotConstants.TRANSFER_SERVO_REVERSED;
            transferServo.setDirection(appliedServoReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            transferServo.setPower(0.0);
            lastSentServoPower = 0.0;
        } catch (Exception e) {
            transferServo = null;
            servoError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }
    }

    /**
     * Feeds game pieces upward into the flywheel using {@link RobotConstants#TRANSFER_FEED_MOTOR_POWER}
     * and {@link RobotConstants#TRANSFER_FEED_SERVO_POWER}.
     */
    public void feed() {
        applyPowers(
                clampPower(RobotConstants.TRANSFER_FEED_MOTOR_POWER),
                clampPower(RobotConstants.TRANSFER_FEED_SERVO_POWER),
                State.FEEDING
        );
    }

    /**
     * Reverses both the transfer motor and Axon Mini CRServo using
     * {@link RobotConstants#TRANSFER_REVERSE_MOTOR_POWER} and
     * {@link RobotConstants#TRANSFER_REVERSE_SERVO_POWER} to clear jams or back a ball out of the shooter.
     */
    public void reverse() {
        applyPowers(
                clampPower(RobotConstants.TRANSFER_REVERSE_MOTOR_POWER),
                clampPower(RobotConstants.TRANSFER_REVERSE_SERVO_POWER),
                State.REVERSING
        );
    }

    /**
     * Commands independent open-loop powers to the transfer motor and continuous Axon Mini servo.
     *
     * @param motorPower signed power in {@code [-1.0, 1.0]} for the REV transfer motor
     * @param servoPower signed power in {@code [-1.0, 1.0]} for the continuous Axon Mini CRServo
     */
    public void setPowers(double motorPower, double servoPower) {
        double clampedMotor = clampPower(motorPower);
        double clampedServo = clampPower(servoPower);
        if (Math.abs(clampedMotor) <= POWER_EPSILON && Math.abs(clampedServo) <= POWER_EPSILON) {
            applyPowers(0.0, 0.0, State.IDLE);
        } else {
            applyPowers(clampedMotor, clampedServo, State.CUSTOM);
        }
    }

    /**
     * Stops both the transfer motor and Axon Mini CRServo and transitions to {@link State#IDLE}.
     */
    @Override
    public void stop() {
        applyPowers(0.0, 0.0, State.IDLE);
    }

    /**
     * @return current logical {@link State} of the transfer mechanism
     */
    public State getState() {
        return state;
    }

    /**
     * @return last commanded transfer motor power in {@code [-1.0, 1.0]}
     */
    public double getMotorPower() {
        return currentMotorPower;
    }

    /**
     * @return last commanded transfer CRServo power in {@code [-1.0, 1.0]}
     */
    public double getServoPower() {
        return currentServoPower;
    }

    /**
     * @return {@code true} if the REV transfer motor was found in the {@link HardwareMap}
     */
    public boolean isMotorPresent() {
        return transferMotor != null;
    }

    /**
     * @return {@code true} if the Axon Mini transfer CRServo was found in the {@link HardwareMap}
     */
    public boolean isServoPresent() {
        return transferServo != null;
    }

    /**
     * @return {@code true} only when BOTH the REV transfer motor and Axon Mini CRServo are present
     */
    @Override
    public boolean isHardwarePresent() {
        return isMotorPresent() && isServoPresent();
    }

    @Override
    public void periodic() {
        if (transferMotor != null && RobotConstants.TRANSFER_MOTOR_REVERSED != appliedMotorReversed) {
            appliedMotorReversed = RobotConstants.TRANSFER_MOTOR_REVERSED;
            try {
                transferMotor.setDirection(appliedMotorReversed
                        ? DcMotorSimple.Direction.REVERSE
                        : DcMotorSimple.Direction.FORWARD);
                lastSentMotorPower = Double.NaN;
            } catch (Exception ignored) {
            }
        }

        if (transferServo != null && RobotConstants.TRANSFER_SERVO_REVERSED != appliedServoReversed) {
            appliedServoReversed = RobotConstants.TRANSFER_SERVO_REVERSED;
            try {
                transferServo.setDirection(appliedServoReversed
                        ? DcMotorSimple.Direction.REVERSE
                        : DcMotorSimple.Direction.FORWARD);
                lastSentServoPower = Double.NaN;
            } catch (Exception ignored) {
            }
        }

        // Live-refresh preset powers if edited on the fly in FTControl Panels Configurables.
        if (state == State.FEEDING) {
            applyPowers(
                    clampPower(RobotConstants.TRANSFER_FEED_MOTOR_POWER),
                    clampPower(RobotConstants.TRANSFER_FEED_SERVO_POWER),
                    State.FEEDING
            );
        } else if (state == State.REVERSING) {
            applyPowers(
                    clampPower(RobotConstants.TRANSFER_REVERSE_MOTOR_POWER),
                    clampPower(RobotConstants.TRANSFER_REVERSE_SERVO_POWER),
                    State.REVERSING
            );
        }
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }
        if (isHardwarePresent()) {
            telemetry.addData("Transfer Hardware", "OK");
        } else {
            StringBuilder missing = new StringBuilder("MISSING (");
            if (!isMotorPresent()) {
                missing.append(RobotConstants.TRANSFER_MOTOR_NAME);
                if (!isServoPresent()) {
                    missing.append(", ");
                }
            }
            if (!isServoPresent()) {
                missing.append(RobotConstants.TRANSFER_SERVO_NAME);
            }
            missing.append(")");
            telemetry.addData("Transfer Hardware", missing.toString());
            if (motorError != null) {
                telemetry.addData("Transfer Motor Warning", motorError);
            }
            if (servoError != null) {
                telemetry.addData("Transfer Servo Warning", servoError);
            }
        }

        telemetry.addData("Transfer State", state.name());
        telemetry.addData("Transfer Motor Power", String.format(Locale.US, "%.2f", currentMotorPower));
        telemetry.addData("Transfer Servo Power", String.format(Locale.US, "%.2f", currentServoPower));
    }

    private void applyPowers(double clampedMotorPower, double clampedServoPower, State nextState) {
        this.currentMotorPower = clampedMotorPower;
        this.currentServoPower = clampedServoPower;
        this.state = nextState;

        if (transferMotor != null) {
            if (Double.isNaN(lastSentMotorPower) || Math.abs(clampedMotorPower - lastSentMotorPower) > 1e-6) {
                try {
                    transferMotor.setPower(clampedMotorPower);
                    lastSentMotorPower = clampedMotorPower;
                } catch (Exception ignored) {
                }
            }
        }

        if (transferServo != null) {
            if (Double.isNaN(lastSentServoPower) || Math.abs(clampedServoPower - lastSentServoPower) > 1e-6) {
                try {
                    transferServo.setPower(clampedServoPower);
                    lastSentServoPower = clampedServoPower;
                } catch (Exception ignored) {
                }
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
