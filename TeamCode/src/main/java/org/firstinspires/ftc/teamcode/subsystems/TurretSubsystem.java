package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;

import java.util.Locale;

/**
 * Continuous-rotation 360-degree infinite turret subsystem driven by dual Axon Max {@link CRServo}s
 * through a 70T-to-110T gear reduction with single-wire Axon Max {@link AnalogInput} absolute shaft
 * unwrapping, shortest-arc PD+kS position control, field-centric aiming, and Limelight {@code tx} auto-aim.
 *
 * <h3>Mechanical &amp; Mathematical Architecture</h3>
 * <ul>
 *   <li><b>Actuation (70T &rarr; 110T Infinite Rotation):</b> Two Axon Max servos (programmed to
 *       <b>Continuous Rotation</b> mode via the Axon Programmer) drive a 70-tooth gear
 *       ({@link RobotConstants#TURRET_DRIVE_GEAR_TEETH}) meshed to a 110-tooth turret ring gear
 *       ({@link RobotConstants#TURRET_DRIVEN_GEAR_TEETH}). There are <b>no hard stops or soft limits</b>:
 *       the turret can spin infinitely in either direction.</li>
 *   <li><b>Non-Integer 70:110 Multi-Turn Unwrapping:</b> Because the 0&ndash;3.3V analog feedback wire
 *       measures the 70T Axon Max servo shaft rather than the 110T turret directly, one full {@code 2*pi}
 *       servo revolution rotates the turret by {@code (70.0 / 110.0) * 2*pi} radians. Each loop unwraps
 *       the shortest signed servo shaft delta {@code deltaServo} in {@code (-pi, pi]}, scales it by
 *       {@code 70 / 110} into {@code unwrappedTurretRad}, and wraps the reported turret angle strictly to
 *       {@code (-pi, pi]} ({@code (-180 deg, +180 deg]}) via {@link #wrapAngleRad(double)}.</li>
 *   <li><b>Coordinate &amp; Sign Convention (Matches Pedro Pathing Right-Hand Rule):</b>
 *     <ul>
 *       <li>{@code 0.0 rad} ({@code 0 deg}): Turret pointing straight forward along robot {@code +X}.</li>
 *       <li>{@code +angle} / {@code +power}: <b>Counter-Clockwise (+CCW)</b> viewed from above (toward robot left {@code +Y}).</li>
 *       <li>{@code -angle} / {@code -power}: <b>Clockwise (-CW)</b> viewed from above (toward robot right {@code -Y}).</li>
 *       <li>Limelight {@code txDeg > 0} (target to the right of crosshair) commands negative ({@code -CW}) power.</li>
 *     </ul>
 *   </li>
 * </ul>
 *
 * <h3>Student Setup &amp; Calibration Guide ({@code // CUSTOMIZE:})</h3>
 * <ol>
 *   <li><b>Program Both Axon Max Servos to Continuous Mode:</b> Use the Axon Programmer before mounting!</li>
 *   <li><b>Verify Co-Rotation Before Meshing Both Servos (CRITICAL):</b> Both servos drive the same ring gear.
 *       Test {@code turret_left} and {@code turret_right} at low manual power (e.g. {@code +0.20}) so BOTH
 *       rotate the turret <b>Counter-Clockwise (+CCW)</b> when viewed from above. Flip
 *       {@link RobotConstants#TURRET_LEFT_REVERSED} or {@link RobotConstants#TURRET_RIGHT_REVERSED} as needed
 *       so they NEVER oppose each other.</li>
 *   <li><b>Zero Voltage &amp; Analog Direction Calibration:</b>
 *     <ul>
 *       <li>Align the turret dead-ahead ({@code 0 deg}) before pressing {@code INIT}.</li>
 *       <li>Read {@code Turret Analog (V)} in Driver Station / Panels telemetry and enter that voltage into
 *           {@link RobotConstants#TURRET_ZERO_VOLTAGE} (or call {@link #zeroHere()} for temporary bench testing).</li>
 *       <li>Rotate the turret slightly <b>CCW (left)</b> by hand: {@code Turret Angle (deg)} must increase
 *           positively. Because an external 70T spur gear driving an external 110T turret gear reverses shaft
 *           direction, {@link RobotConstants#TURRET_ANALOG_INVERTED} defaults to {@code true}; flip it if
 *           {@code Turret Angle (deg)} decreases when turned CCW.</li>
 *     </ul>
 *   </li>
 * </ol>
 */
public class TurretSubsystem implements Subsystem {

    /** Active control mode of the turret subsystem. */
    public enum ControlMode {
        MANUAL,
        TARGET_ANGLE,
        VISION_AIM
    }

    private static final double POWER_EPSILON = 1e-6;
    private static final double MIN_VOLTAGE_SPAN = 0.1;
    private static final double MAX_SERVO_SLEW_RAD_PER_SEC = 16.0;
    private static final double SETPOINT_STEP_RESET_RAD = 0.25;

    private CRServo turretLeft = null;
    private CRServo turretRight = null;
    private AnalogInput turretAnalog = null;

    private String leftServoError = null;
    private String rightServoError = null;
    private String analogError = null;

    private ControlMode controlMode = ControlMode.MANUAL;

    // Analog unwrapping state
    private double rawAnalogVoltage = 0.0;
    private double lastServoAngleRad = 0.0;
    private double unwrappedTurretRad = 0.0;
    private double wrappedTurretRad = 0.0;
    private double turretVelocityRadPerSec = 0.0;
    private boolean analogInitialized = false;
    private boolean skippedSeamFrame = false;

    // Closed-loop & mode setpoints
    private double manualCommandPower = 0.0;
    private double targetAngleRad = 0.0;
    private Double latestVisionTxDeg = null;

    private double prevErrorRad = 0.0;
    private boolean hasPrevError = false;
    private long lastUpdateTimeNs = 0L;

    // Cached actuator & config state to avoid redundant hardware bus writes
    private double currentPower = 0.0;
    private double lastSentLeftPower = Double.NaN;
    private double lastSentRightPower = Double.NaN;
    private boolean appliedLeftReversed = false;
    private boolean appliedRightReversed = false;
    private double appliedZeroVoltage = Double.NaN;
    private boolean appliedAnalogInverted = true;

    @Override
    public void init(HardwareMap hardwareMap) {
        turretLeft = null;
        turretRight = null;
        turretAnalog = null;

        leftServoError = null;
        rightServoError = null;
        analogError = null;

        controlMode = ControlMode.MANUAL;
        rawAnalogVoltage = 0.0;
        lastServoAngleRad = 0.0;
        unwrappedTurretRad = 0.0;
        wrappedTurretRad = 0.0;
        turretVelocityRadPerSec = 0.0;
        analogInitialized = false;
        skippedSeamFrame = false;

        manualCommandPower = 0.0;
        targetAngleRad = 0.0;
        latestVisionTxDeg = null;
        prevErrorRad = 0.0;
        hasPrevError = false;
        lastUpdateTimeNs = System.nanoTime();

        currentPower = 0.0;
        lastSentLeftPower = Double.NaN;
        lastSentRightPower = Double.NaN;
        appliedZeroVoltage = RobotConstants.TURRET_ZERO_VOLTAGE;
        appliedAnalogInverted = RobotConstants.TURRET_ANALOG_INVERTED;

        if (hardwareMap == null) {
            leftServoError = "HardwareMap is null";
            rightServoError = "HardwareMap is null";
            analogError = "HardwareMap is null";
            return;
        }

        // CUSTOMIZE: Verify TURRET_LEFT_SERVO_NAME and TURRET_LEFT_REVERSED (+power must rotate turret +CCW!).
        try {
            turretLeft = hardwareMap.get(CRServo.class, RobotConstants.TURRET_LEFT_SERVO_NAME);
            appliedLeftReversed = RobotConstants.TURRET_LEFT_REVERSED;
            turretLeft.setDirection(appliedLeftReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            turretLeft.setPower(0.0);
            lastSentLeftPower = 0.0;
        } catch (Exception e) {
            turretLeft = null;
            leftServoError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }

        // CUSTOMIZE: Verify TURRET_RIGHT_SERVO_NAME and TURRET_RIGHT_REVERSED (must co-rotate +CCW with left servo!).
        try {
            turretRight = hardwareMap.get(CRServo.class, RobotConstants.TURRET_RIGHT_SERVO_NAME);
            appliedRightReversed = RobotConstants.TURRET_RIGHT_REVERSED;
            turretRight.setDirection(appliedRightReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            turretRight.setPower(0.0);
            lastSentRightPower = 0.0;
        } catch (Exception e) {
            turretRight = null;
            rightServoError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }

        // CUSTOMIZE: Connect 3-pin analog feedback signal wire from one Axon Max to TURRET_ANALOG_NAME AnalogInput port.
        try {
            turretAnalog = hardwareMap.get(AnalogInput.class, RobotConstants.TURRET_ANALOG_NAME);
            seedInitialAnalogAngle();
        } catch (Exception e) {
            turretAnalog = null;
            analogError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }
    }

    /**
     * Wraps any finite angle in radians strictly into the half-open interval {@code (-Math.PI, Math.PI]}
     * (so {@code -Math.PI} wraps to {@code +Math.PI}). Non-finite inputs safely return {@code 0.0}.
     *
     * @param angleRad input angle in radians
     * @return equivalent wrapped angle strictly in {@code (-Math.PI, Math.PI]}
     */
    public static double wrapAngleRad(double angleRad) {
        if (!Double.isFinite(angleRad)) {
            return 0.0;
        }
        double twoPi = 2.0 * Math.PI;
        double wrapped = angleRad % twoPi;
        if (wrapped <= -Math.PI) {
            wrapped += twoPi;
        } else if (wrapped > Math.PI) {
            wrapped -= twoPi;
        }
        if (wrapped <= -Math.PI || wrapped > Math.PI) {
            wrapped = Math.PI;
        }
        if (wrapped == 0.0) {
            wrapped = 0.0;
        }
        return wrapped;
    }

    /**
     * Switches to {@link ControlMode#MANUAL} and drives both Axon Max turret CRServos in tandem,
     * scaled by {@link RobotConstants#TURRET_MANUAL_SCALE} and clamped to
     * {@code [-TURRET_MAX_POWER, +TURRET_MAX_POWER]}.
     *
     * @param power operator stick command in {@code [-1.0, 1.0]} ({@code +power} = {@code +CCW} left)
     */
    public void setManualPower(double power) {
        controlMode = ControlMode.MANUAL;
        hasPrevError = false;
        double sanitized = Double.isFinite(power) ? power : 0.0;
        double maxPower = getClampedMaxPower();
        manualCommandPower = clamp(sanitized * RobotConstants.TURRET_MANUAL_SCALE, -maxPower, maxPower);
        if (Math.abs(manualCommandPower) <= 1e-4) {
            manualCommandPower = 0.0;
        }
        applyServoPower(manualCommandPower);
    }

    /**
     * Switches to {@link ControlMode#MANUAL} and drives both Axon Max turret CRServos directly
     * without applying {@link RobotConstants#TURRET_MANUAL_SCALE}, clamped to
     * {@code [-TURRET_MAX_POWER, +TURRET_MAX_POWER]}. Used by system identification and auto-tuning.
     *
     * @param rawPower direct CRServo power command in {@code [-1.0, 1.0]} ({@code +power} = {@code +CCW})
     */
    public void setRawPower(double rawPower) {
        controlMode = ControlMode.MANUAL;
        hasPrevError = false;
        double sanitized = Double.isFinite(rawPower) ? rawPower : 0.0;
        double maxPower = getClampedMaxPower();
        manualCommandPower = clamp(sanitized, -maxPower, maxPower);
        if (Math.abs(manualCommandPower) <= POWER_EPSILON) {
            manualCommandPower = 0.0;
        }
        applyServoPower(manualCommandPower);
    }

    /**
     * Switches to {@link ControlMode#TARGET_ANGLE} (when analog feedback is present and
     * {@link RobotConstants#TURRET_USE_ANALOG_FEEDBACK} is enabled) and tracks the requested
     * robot-relative turret angle via shortest-arc PD+kS control across {@code +/-pi}.
     *
     * <p>If the analog wire is unplugged or {@link RobotConstants#TURRET_USE_ANALOG_FEEDBACK} is
     * {@code false}, safely stops the turret rather than running open-loop without feedback.
     *
     * @param targetRad desired robot-relative turret angle in radians ({@code 0} = forward, {@code +} = CCW)
     */
    public void setTargetAngleRad(double targetRad) {
        double wrappedTarget = wrapAngleRad(targetRad);
        if (Math.abs(wrapAngleRad(wrappedTarget - this.targetAngleRad)) > SETPOINT_STEP_RESET_RAD
                || controlMode != ControlMode.TARGET_ANGLE) {
            hasPrevError = false;
        }
        this.targetAngleRad = wrappedTarget;

        if (!isFeedbackAvailable()) {
            manualCommandPower = 0.0;
            controlMode = ControlMode.MANUAL;
            applyServoPower(0.0);
            return;
        }

        controlMode = ControlMode.TARGET_ANGLE;
    }

    /**
     * Convenience degree wrapper for {@link #setTargetAngleRad(double)}.
     *
     * @param targetDeg desired robot-relative turret angle in degrees ({@code 0} = forward, {@code +} = CCW)
     */
    public void setTargetAngleDeg(double targetDeg) {
        setTargetAngleRad(Math.toRadians(targetDeg));
    }

    /**
     * Commands the turret to hold a field-centric heading in radians while the drivetrain translates
     * or rotates, converting to robot-relative target angle {@code wrapAngleRad(fieldAngleRad - robotHeadingRad)}.
     *
     * @param fieldAngleRad   desired field-space turret heading in radians (Pedro coordinates, {@code +CCW} from {@code +X})
     * @param robotHeadingRad current localized robot heading in radians from {@code DriveSubsystem.getPose().heading()}
     */
    public void setFieldCentricTargetAngleRad(double fieldAngleRad, double robotHeadingRad) {
        if (!Double.isFinite(fieldAngleRad) || !Double.isFinite(robotHeadingRad)) {
            return;
        }
        setTargetAngleRad(wrapAngleRad(fieldAngleRad - robotHeadingRad));
    }

    /**
     * Aims the turret continuously at a 2D field coordinate (such as the alliance BIOBUZZ Hive goal)
     * using Pedro Pathing field coordinates ({@code Math.atan2(dy, dx)}) and the robot's current {@link Pose}.
     *
     * @param targetFieldPoint target {@code (x, y)} position on the field in inches
     * @param robotPose        current localized robot {@link Pose}
     */
    public void aimAtFieldPoint(Vector2D targetFieldPoint, Pose robotPose) {
        if (targetFieldPoint == null || robotPose == null) {
            return;
        }
        double dx = targetFieldPoint.x() - robotPose.x();
        double dy = targetFieldPoint.y() - robotPose.y();
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 1e-6) {
            return;
        }
        double fieldBearingRad = Math.atan2(dy, dx);
        setFieldCentricTargetAngleRad(fieldBearingRad, robotPose.heading());
    }

    /**
     * Switches to {@link ControlMode#VISION_AIM} and visually servos the turret toward a Limelight 3A
     * horizontal target offset {@code txDeg}.
     *
     * <p>Sign convention: Limelight reports {@code txDeg > 0} when the target is to the <b>right</b> of
     * the camera crosshair, requiring clockwise ({@code -power}) turret rotation; {@code txDeg < 0}
     * (target to the left) commands counter-clockwise ({@code +power}) turret rotation. When
     * {@code txDeg == null}, safely commands {@code 0.0} power.
     *
     * @param txDeg horizontal target offset in degrees from {@code LimelightHiveVisionSubsystem.getAimTxDeg()},
     *              or {@code null} when no valid target is visible
     */
    public void aimWithVisionTx(Double txDeg) {
        controlMode = ControlMode.VISION_AIM;
        hasPrevError = false;
        this.latestVisionTxDeg = (txDeg != null && Double.isFinite(txDeg)) ? txDeg : null;
        applyServoPower(computeVisionAimPower(this.latestVisionTxDeg));
    }

    /**
     * Re-zeros the current physical turret orientation to {@code 0.0 rad} ({@code 0.0 deg}) immediately.
     *
     * <p>Note: To persist the zero point across power cycles, read {@code Turret Analog (V)} in telemetry
     * while the turret points straight ahead and copy that voltage into {@link RobotConstants#TURRET_ZERO_VOLTAGE}.
     */
    public void zeroHere() {
        Double servoRad = readServoAngleRad();
        if (servoRad != null) {
            lastServoAngleRad = servoRad;
            analogInitialized = true;
        }
        unwrappedTurretRad = 0.0;
        wrappedTurretRad = 0.0;
        turretVelocityRadPerSec = 0.0;
        skippedSeamFrame = false;
        hasPrevError = false;
    }

    /**
     * Stops both turret CRServos immediately and returns to idle {@link ControlMode#MANUAL}.
     */
    @Override
    public void stop() {
        controlMode = ControlMode.MANUAL;
        manualCommandPower = 0.0;
        latestVisionTxDeg = null;
        hasPrevError = false;
        applyServoPower(0.0);
    }

    /**
     * Returns the current robot-relative turret angle in radians, <b>strictly wrapped to
     * {@code (-Math.PI, Math.PI]}</b> at all times regardless of how many full turns the turret has spun.
     *
     * @return wrapped turret angle in radians in {@code (-Math.PI, Math.PI]}
     */
    public double getAngleRad() {
        return wrappedTurretRad;
    }

    /**
     * Returns the current robot-relative turret angle in degrees, <b>strictly wrapped to
     * {@code (-180.0, 180.0]}</b>.
     *
     * @return wrapped turret angle in degrees in {@code (-180.0, 180.0]}
     */
    public double getAngleDeg() {
        double deg = Math.toDegrees(wrappedTurretRad);
        if (deg <= -180.0) {
            deg += 360.0;
        } else if (deg > 180.0) {
            deg -= 360.0;
        }
        if (deg == 0.0) {
            deg = 0.0;
        }
        return deg;
    }

    /**
     * Returns the continuous multi-turn unwrapped turret angle in radians (unbounded across multiple revolutions).
     *
     * @return continuous unwrapped turret angle in radians
     */
    public double getUnwrappedAngleRad() {
        return unwrappedTurretRad;
    }

    /**
     * @return wrapped target turret angle in radians in {@code (-Math.PI, Math.PI]}
     */
    public double getTargetAngleRad() {
        return targetAngleRad;
    }

    /**
     * @return wrapped target turret angle in degrees in {@code (-180.0, 180.0]}
     */
    public double getTargetAngleDeg() {
        return Math.toDegrees(targetAngleRad);
    }

    /**
     * @return shortest-arc signed angular error {@code wrapAngleRad(targetAngleRad - getAngleRad())} in radians
     */
    public double getAngleErrorRad() {
        return wrapAngleRad(targetAngleRad - wrappedTurretRad);
    }

    /**
     * @return latest raw {@link AnalogInput} voltage in Volts (0.0&ndash;3.3V), or {@code 0.0} if absent
     */
    public double getRawAnalogVoltage() {
        if (turretAnalog == null) {
            return 0.0;
        }
        return rawAnalogVoltage;
    }

    /**
     * @return last commanded turret CRServo power in {@code [-1.0, 1.0]}
     */
    public double getCurrentPower() {
        return currentPower;
    }

    /**
     * @return estimated filtered turret angular velocity in radians per second
     */
    public double getVelocityRadPerSec() {
        return turretVelocityRadPerSec;
    }

    /**
     * Returns whether the turret is aligned within {@link RobotConstants#TURRET_TOLERANCE_RAD}
     * in {@link ControlMode#TARGET_ANGLE} or {@link ControlMode#VISION_AIM} mode.
     *
     * @return {@code true} if on-target and ready for transfer feed
     */
    public boolean isAtTarget() {
        double tolRad = Math.max(0.0, RobotConstants.TURRET_TOLERANCE_RAD);
        if (controlMode == ControlMode.TARGET_ANGLE) {
            return isFeedbackAvailable() && Math.abs(getAngleErrorRad()) <= tolRad;
        } else if (controlMode == ControlMode.VISION_AIM) {
            return latestVisionTxDeg != null
                    && Math.abs(latestVisionTxDeg) <= Math.toDegrees(tolRad);
        }
        return false;
    }

    /**
     * @return {@code true} if the Axon Max analog feedback wire was found in the {@link HardwareMap}
     */
    public boolean isAnalogPresent() {
        return turretAnalog != null;
    }

    /**
     * @return {@code true} if the left Axon Max turret CRServo was found in the {@link HardwareMap}
     */
    public boolean isLeftServoPresent() {
        return turretLeft != null;
    }

    /**
     * @return {@code true} if the right Axon Max turret CRServo was found in the {@link HardwareMap}
     */
    public boolean isRightServoPresent() {
        return turretRight != null;
    }

    /**
     * @return {@code true} if analog feedback hardware is present AND enabled via {@link RobotConstants#TURRET_USE_ANALOG_FEEDBACK}
     */
    public boolean isFeedbackAvailable() {
        return turretAnalog != null && RobotConstants.TURRET_USE_ANALOG_FEEDBACK;
    }

    /**
     * @return active {@link ControlMode} ({@code MANUAL}, {@code TARGET_ANGLE}, or {@code VISION_AIM})
     */
    public ControlMode getControlMode() {
        return controlMode;
    }

    /**
     * @return {@code true} when both turret CRServos (and the analog wire, when analog feedback is enabled) are present
     */
    @Override
    public boolean isHardwarePresent() {
        return turretLeft != null
                && turretRight != null
                && (!RobotConstants.TURRET_USE_ANALOG_FEEDBACK || turretAnalog != null);
    }

    @Override
    public void periodic() {
        long nowNs = System.nanoTime();
        double dtSec = (lastUpdateTimeNs > 0L) ? ((nowNs - lastUpdateTimeNs) * 1e-9) : 0.0;
        if (!Double.isFinite(dtSec) || dtSec < 0.0) {
            dtSec = 0.0;
        }
        lastUpdateTimeNs = nowNs;

        syncServoDirectionsIfChanged();
        updateAnalogUnwrap(dtSec);

        if (controlMode == ControlMode.MANUAL) {
            applyServoPower(manualCommandPower);
        } else if (controlMode == ControlMode.VISION_AIM) {
            applyServoPower(computeVisionAimPower(latestVisionTxDeg));
        } else if (controlMode == ControlMode.TARGET_ANGLE) {
            if (!isFeedbackAvailable()) {
                applyServoPower(0.0);
                hasPrevError = false;
                return;
            }

            // Shortest-arc error in (-pi, pi] allows seamless infinite rotation across +/-pi!
            double error = wrapAngleRad(targetAngleRad - wrappedTurretRad);
            double tolRad = Math.max(0.0, RobotConstants.TURRET_TOLERANCE_RAD);

            double dErrorDt = 0.0;
            if (hasPrevError && dtSec > 1e-4 && dtSec < 0.25) {
                dErrorDt = wrapAngleRad(error - prevErrorRad) / dtSec;
            } else if (dtSec > 1e-4) {
                dErrorDt = -turretVelocityRadPerSec;
            }
            prevErrorRad = error;
            hasPrevError = true;

            double output;
            if (Math.abs(error) <= tolRad) {
                output = 0.0;
            } else {
                double kpTerm = sanitizeFinite(RobotConstants.TURRET_KP, 0.0) * error;
                double kdTerm = sanitizeFinite(RobotConstants.TURRET_KD, 0.0) * dErrorDt;
                double ksTerm = Math.copySign(Math.abs(sanitizeFinite(RobotConstants.TURRET_KS, 0.0)), error);
                double maxPower = getClampedMaxPower();
                output = clamp(kpTerm + kdTerm + ksTerm, -maxPower, maxPower);
            }
            applyServoPower(output);
        }
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }

        if (isHardwarePresent()) {
            telemetry.addData("Turret Hardware", "OK");
        } else {
            StringBuilder missing = new StringBuilder("MISSING (");
            boolean first = true;
            if (turretLeft == null) {
                missing.append(RobotConstants.TURRET_LEFT_SERVO_NAME);
                first = false;
            }
            if (turretRight == null) {
                if (!first) {
                    missing.append(", ");
                }
                missing.append(RobotConstants.TURRET_RIGHT_SERVO_NAME);
                first = false;
            }
            if (turretAnalog == null && RobotConstants.TURRET_USE_ANALOG_FEEDBACK) {
                if (!first) {
                    missing.append(", ");
                }
                missing.append(RobotConstants.TURRET_ANALOG_NAME);
            }
            missing.append(")");
            telemetry.addData("Turret Hardware", missing.toString());
            if (leftServoError != null) {
                telemetry.addData("Turret Left Warning", leftServoError);
            }
            if (rightServoError != null) {
                telemetry.addData("Turret Right Warning", rightServoError);
            }
            if (analogError != null) {
                telemetry.addData("Turret Analog Warning", analogError);
            }
        }

        telemetry.addData("Turret Mode", controlMode.name());
        telemetry.addData("Turret Angle (deg)", String.format(Locale.US, "%.2f", getAngleDeg()));
        telemetry.addData("Turret Angle (rad)", String.format(Locale.US, "%.2f", getAngleRad()));
        telemetry.addData("Turret Unwrapped (rad)", String.format(Locale.US, "%.2f", unwrappedTurretRad));
        telemetry.addData("Turret Target (deg)", String.format(Locale.US, "%.2f", getTargetAngleDeg()));
        telemetry.addData("Turret Error (deg)", String.format(Locale.US, "%.2f", Math.toDegrees(getAngleErrorRad())));
        telemetry.addData("Turret Analog (V)", String.format(Locale.US, "%.2f", getRawAnalogVoltage()));
        telemetry.addData("Turret Power", String.format(Locale.US, "%.2f", currentPower));
        telemetry.addData("Turret At Target", isAtTarget());
        if (controlMode == ControlMode.VISION_AIM && latestVisionTxDeg != null) {
            telemetry.addData("Turret Vision Tx (deg)", String.format(Locale.US, "%.2f", latestVisionTxDeg));
        }
    }

    private void seedInitialAnalogAngle() {
        Double servoAngleRad = readServoAngleRad();
        if (servoAngleRad == null) {
            return;
        }
        appliedZeroVoltage = RobotConstants.TURRET_ZERO_VOLTAGE;
        appliedAnalogInverted = RobotConstants.TURRET_ANALOG_INVERTED;
        lastServoAngleRad = servoAngleRad;
        // Assumes turret boots within +/-(70/110)*pi (~+/-114.5 deg) of the forward 0.0 mark.
        unwrappedTurretRad = getGearRatio() * servoAngleRad;
        wrappedTurretRad = wrapAngleRad(unwrappedTurretRad);
        turretVelocityRadPerSec = 0.0;
        analogInitialized = true;
        skippedSeamFrame = false;
    }

    private void updateAnalogUnwrap(double dtSec) {
        if (turretAnalog == null) {
            return;
        }

        // If user live-edits TURRET_ZERO_VOLTAGE or TURRET_ANALOG_INVERTED in Panels Configurables,
        // re-seed the boot reference cleanly instead of treating the calibration edit as physical motion.
        if (Double.isNaN(appliedZeroVoltage)
                || Math.abs(RobotConstants.TURRET_ZERO_VOLTAGE - appliedZeroVoltage) > 1e-6
                || RobotConstants.TURRET_ANALOG_INVERTED != appliedAnalogInverted
                || !analogInitialized) {
            seedInitialAnalogAngle();
            return;
        }

        Double servoAngleRad = readServoAngleRad();
        if (servoAngleRad == null) {
            return;
        }

        double deltaServo = wrapAngleRad(servoAngleRad - lastServoAngleRad);

        // Single-frame seam glitch guard: when the Axon Max analog output transitions across 3.3V <-> 0.0V,
        // an ADC read mid-slew can briefly report an intermediate voltage for 1 sample. Skip at most 1
        // physically implausible jump so a subsequent genuine fast move is ALWAYS accepted on the next frame.
        double guardRad = sanitizeFinite(RobotConstants.TURRET_SEAM_JUMP_GUARD_RAD, 0.0);
        if (guardRad > 0.0 && dtSec > 0.0 && dtSec < 0.20) {
            double maxPlausibleJump = Math.max(guardRad, MAX_SERVO_SLEW_RAD_PER_SEC * dtSec);
            if (Math.abs(deltaServo) > maxPlausibleJump && !skippedSeamFrame) {
                skippedSeamFrame = true;
                return;
            }
        }

        skippedSeamFrame = false;
        lastServoAngleRad = servoAngleRad;

        double deltaTurret = getGearRatio() * deltaServo;
        unwrappedTurretRad += deltaTurret;
        wrappedTurretRad = wrapAngleRad(unwrappedTurretRad);

        if (dtSec > 1e-4 && dtSec < 0.25) {
            double instVel = deltaTurret / dtSec;
            turretVelocityRadPerSec = 0.5 * turretVelocityRadPerSec + 0.5 * instVel;
        } else {
            turretVelocityRadPerSec = 0.0;
        }
    }

    private Double readServoAngleRad() {
        if (turretAnalog == null) {
            return null;
        }
        try {
            double v = turretAnalog.getVoltage();
            if (!Double.isFinite(v)) {
                return null;
            }
            rawAnalogVoltage = v;

            double v1 = sanitizeFinite(RobotConstants.TURRET_ANALOG_MIN_VOLTAGE, 0.0);
            double v2 = sanitizeFinite(RobotConstants.TURRET_ANALOG_MAX_VOLTAGE, 3.3);
            double minV = Math.min(v1, v2);
            double maxV = Math.max(v1, v2);
            double spanV = Math.max(MIN_VOLTAGE_SPAN, maxV - minV);

            double clampedV = clamp(v, minV, maxV);
            double zeroV = sanitizeFinite(RobotConstants.TURRET_ZERO_VOLTAGE, 0.5 * (minV + maxV));

            double rawServoRad = ((clampedV - zeroV) / spanV) * (2.0 * Math.PI);
            if (RobotConstants.TURRET_ANALOG_INVERTED) {
                rawServoRad = -rawServoRad;
            }
            return wrapAngleRad(rawServoRad);
        } catch (Exception e) {
            return null;
        }
    }

    private double computeVisionAimPower(Double txDeg) {
        if (txDeg == null || !Double.isFinite(txDeg)) {
            return 0.0;
        }
        double tolDeg = Math.toDegrees(Math.max(0.0, RobotConstants.TURRET_TOLERANCE_RAD));
        if (Math.abs(txDeg) <= tolDeg) {
            return 0.0;
        }
        // Positive txDeg means target is to the right -> rotate turret CW (-power).
        double visionKp = sanitizeFinite(RobotConstants.TURRET_VISION_KP, 0.0);
        double ks = Math.abs(sanitizeFinite(RobotConstants.TURRET_KS, 0.0));
        double signedDirection = -txDeg;
        double raw = (-txDeg * visionKp) + Math.copySign(ks, signedDirection);
        double maxPower = getClampedMaxPower();
        return clamp(raw, -maxPower, maxPower);
    }

    private void syncServoDirectionsIfChanged() {
        if (turretLeft != null && RobotConstants.TURRET_LEFT_REVERSED != appliedLeftReversed) {
            appliedLeftReversed = RobotConstants.TURRET_LEFT_REVERSED;
            try {
                turretLeft.setDirection(appliedLeftReversed
                        ? DcMotorSimple.Direction.REVERSE
                        : DcMotorSimple.Direction.FORWARD);
                lastSentLeftPower = Double.NaN;
            } catch (Exception ignored) {
            }
        }

        if (turretRight != null && RobotConstants.TURRET_RIGHT_REVERSED != appliedRightReversed) {
            appliedRightReversed = RobotConstants.TURRET_RIGHT_REVERSED;
            try {
                turretRight.setDirection(appliedRightReversed
                        ? DcMotorSimple.Direction.REVERSE
                        : DcMotorSimple.Direction.FORWARD);
                lastSentRightPower = Double.NaN;
            } catch (Exception ignored) {
            }
        }
    }

    private void applyServoPower(double power) {
        double maxPower = getClampedMaxPower();
        double clamped = clamp(power, -maxPower, maxPower);
        if (Math.abs(clamped) <= POWER_EPSILON) {
            clamped = 0.0;
        }
        this.currentPower = clamped;

        if (turretLeft != null) {
            if (Double.isNaN(lastSentLeftPower) || Math.abs(clamped - lastSentLeftPower) > POWER_EPSILON) {
                try {
                    turretLeft.setPower(clamped);
                    lastSentLeftPower = clamped;
                } catch (Exception ignored) {
                }
            }
        }

        if (turretRight != null) {
            if (Double.isNaN(lastSentRightPower) || Math.abs(clamped - lastSentRightPower) > POWER_EPSILON) {
                try {
                    turretRight.setPower(clamped);
                    lastSentRightPower = clamped;
                } catch (Exception ignored) {
                }
            }
        }
    }

    private static double getGearRatio() {
        double driveTeeth = Math.max(1.0, Math.abs(sanitizeFinite(RobotConstants.TURRET_DRIVE_GEAR_TEETH, 70.0)));
        double drivenTeeth = Math.max(1.0, Math.abs(sanitizeFinite(RobotConstants.TURRET_DRIVEN_GEAR_TEETH, 110.0)));
        return driveTeeth / drivenTeeth;
    }

    private static double getClampedMaxPower() {
        double maxP = Math.abs(sanitizeFinite(RobotConstants.TURRET_MAX_POWER, 0.85));
        return clamp(maxP, 0.0, 1.0);
    }

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double clamp(double value, double min, double max) {
        if (!Double.isFinite(value)) {
            return 0.0;
        }
        return Math.max(min, Math.min(max, value));
    }
}
