package org.firstinspires.ftc.teamcode.tuning;

import java.util.Locale;

/**
 * Pure-Java automated PD+kS tuner for the dual Axon Max continuous-rotation BioBuzz turret
 * ({@code 70T:110T} gearing with {@code 0-3.3V} analog unwrapping).
 *
 * <h3>Safety &amp; Tuning Stages</h3>
 * <ol>
 *   <li><b>Positive &amp; Negative Static Friction ({@code kS}) Ramp + Polarity Guard</b>: Slowly
 *       ramps raw CRServo power until the unwrapped analog angle crosses {@code moveThresholdRad}.
 *       Immediately aborts on polarity inversion or excessive travel beyond {@code swingLimitRad}.</li>
 *   <li><b>Return to Origin</b>: Gently centers the turret before oscillating.</li>
 *   <li><b>Bounded &Aring;str&ouml;m&ndash;H&auml;gglund Relay Oscillation</b>: Switches capped relay
 *       power across {@code +-relayHysteresisRad}, discards the first startup cycle, computes ultimate
 *       gain {@code K_u} and ultimate period {@code T_u}, and derives damped PD gains.</li>
 *   <li><b>Dual Closed-Loop Verification Steps</b>: Executes a forward step ({@code +verifyStepRad},
 *       crossing the {@code +/-pi} wrap seam automatically if needed), auto-trims {@code kP/kD} if
 *       overshoot exceeds bounds, and verifies return settling performance back to origin.</li>
 * </ol>
 */
public class TurretAutoTuner {

    public enum State {
        IDLE,
        KS_RAMP_POS,
        SETTLE_AFTER_KS_POS,
        KS_RAMP_NEG,
        RETURN_TO_ORIGIN,
        RELAY_OSC,
        STEP_VERIFY_1,
        STEP_VERIFY_2,
        COMPLETE,
        ABORTED
    }

    public enum CommandMode {
        STOP,
        RAW_POWER,
        CLOSED_LOOP_TARGET_ANGLE
    }

    public static final class Config {
        public final double maxTunePower;
        public final double ksRampRate;
        public final double ksMaxPower;
        public final double ksMoveThresholdRad;
        public final double relayAmplitude;
        public final double relayHysteresisRad;
        public final double swingLimitRad;
        public final int requiredRelayCycles;
        public final double verifyStepRad;
        public final double toleranceRad;

        public Config(
                double maxTunePower,
                double ksRampRate,
                double ksMaxPower,
                double ksMoveThresholdRad,
                double relayAmplitude,
                double relayHysteresisRad,
                double swingLimitRad,
                int requiredRelayCycles,
                double verifyStepRad,
                double toleranceRad) {
            this.maxTunePower = clamp(sanitizeFinite(maxTunePower, 0.45), 0.15, 0.70);
            this.ksRampRate = clamp(sanitizeFinite(ksRampRate, 0.06), 0.01, 0.25);
            this.ksMaxPower = clamp(sanitizeFinite(ksMaxPower, 0.30), 0.08, this.maxTunePower);
            this.ksMoveThresholdRad = clamp(sanitizeFinite(ksMoveThresholdRad, Math.toRadians(2.5)),
                    Math.toRadians(0.5), Math.toRadians(15.0));
            this.relayAmplitude = clamp(sanitizeFinite(relayAmplitude, 0.30), 0.12, this.maxTunePower);
            this.relayHysteresisRad = clamp(sanitizeFinite(relayHysteresisRad, Math.toRadians(2.0)),
                    Math.toRadians(0.5), Math.toRadians(15.0));
            this.swingLimitRad = clamp(sanitizeFinite(swingLimitRad, Math.toRadians(75.0)),
                    Math.toRadians(25.0), Math.toRadians(170.0));
            this.requiredRelayCycles = Math.max(3, Math.min(10, requiredRelayCycles));
            this.verifyStepRad = clamp(sanitizeFinite(verifyStepRad, Math.toRadians(60.0)),
                    Math.toRadians(15.0), Math.toRadians(150.0));
            this.toleranceRad = clamp(sanitizeFinite(toleranceRad, 0.035),
                    Math.toRadians(0.5), Math.toRadians(10.0));
        }
    }

    public static final class Output {
        public final State state;
        public final CommandMode commandMode;
        public final double rawPower;
        public final double targetAngleRad;
        public final double candidateKp;
        public final double candidateKd;
        public final double candidateKs;
        public final double powerCap;
        public final boolean applyGains;
        public final double progressPct;
        public final String statusMessage;

        public Output(
                State state,
                CommandMode commandMode,
                double rawPower,
                double targetAngleRad,
                double candidateKp,
                double candidateKd,
                double candidateKs,
                double powerCap,
                boolean applyGains,
                double progressPct,
                String statusMessage) {
            this.state = state;
            this.commandMode = commandMode;
            this.rawPower = rawPower;
            this.targetAngleRad = targetAngleRad;
            this.candidateKp = candidateKp;
            this.candidateKd = candidateKd;
            this.candidateKs = candidateKs;
            this.powerCap = powerCap;
            this.applyGains = applyGains;
            this.progressPct = clamp(progressPct, 0.0, 100.0);
            this.statusMessage = statusMessage != null ? statusMessage : "";
        }
    }

    public static final class Result {
        public final double kP;
        public final double kD;
        public final double kS;
        public final double suggestedVisionKp;
        public final double ksPos;
        public final double ksNeg;
        public final double relayKu;
        public final double relayTuSec;
        public final double relayAmplitudeDeg;
        public final double verifyRiseTimeSec;
        public final double verifyOvershootDeg;
        public final double verifySettlingSec;
        public final double verifyFinalErrorDeg;

        public Result(
                double kP,
                double kD,
                double kS,
                double suggestedVisionKp,
                double ksPos,
                double ksNeg,
                double relayKu,
                double relayTuSec,
                double relayAmplitudeDeg,
                double verifyRiseTimeSec,
                double verifyOvershootDeg,
                double verifySettlingSec,
                double verifyFinalErrorDeg) {
            this.kP = kP;
            this.kD = kD;
            this.kS = kS;
            this.suggestedVisionKp = suggestedVisionKp;
            this.ksPos = ksPos;
            this.ksNeg = ksNeg;
            this.relayKu = relayKu;
            this.relayTuSec = relayTuSec;
            this.relayAmplitudeDeg = relayAmplitudeDeg;
            this.verifyRiseTimeSec = verifyRiseTimeSec;
            this.verifyOvershootDeg = verifyOvershootDeg;
            this.verifySettlingSec = verifySettlingSec;
            this.verifyFinalErrorDeg = verifyFinalErrorDeg;
        }
    }

    private static final double SETTLE_KS_PAUSE_SEC = 0.30;
    private static final double RETURN_TIMEOUT_SEC = 2.50;
    private static final double RELAY_TIMEOUT_SEC = 12.0;
    private static final double RELAY_STALL_TIMEOUT_SEC = 3.5;
    private static final double STEP_VERIFY_TIMEOUT_SEC = 2.30;

    private State state = State.IDLE;
    private Config config;
    private Result result;
    private String statusMessage = "Idle — Hold A to start Turret Auto-Tune";

    private double stateStartSec = 0.0;
    private double originUnwrappedRad = 0.0;
    private double originWrappedRad = 0.0;
    private double phaseStartUnwrappedRad = 0.0;

    private double currentRawCommand = 0.0;
    private double currentTargetWrappedRad = 0.0;
    private boolean pendingApplyGains = false;

    private double ksPos = 0.0;
    private double ksNeg = 0.0;
    private double ksOnsetCandidate = -1.0;
    private int ksOnsetFrames = 0;
    private double ksMaxReachedSec = -1.0;

    private double returnInBandStartSec = -1.0;

    // Relay state
    private double relayCenterUnwrappedRad = 0.0;
    private double relayPowerMag = 0.0;
    private double relayEffectiveAmp = 0.0;
    private int relaySign = 1;
    private double relayLastSwitchSec = 0.0;
    private double relayCycleStartSec = 0.0;
    private double relayCycleMaxRel = 0.0;
    private double relayCycleMinRel = 0.0;
    private int relayCompletedCycles = 0;
    private int relayMeasuredCycles = 0;
    private double relayPeriodSum = 0.0;
    private double relayAmpSum = 0.0;
    private double relayKu = 0.0;
    private double relayTuSec = 0.0;
    private double relayAmplitudeDeg = 0.0;

    // Gains
    private double tunedKs = 0.03;
    private double tunedKp = 0.90;
    private double tunedKd = 0.04;

    // Verification step tracking
    private double stepStartUnwrappedRad = 0.0;
    private double stepTargetUnwrappedRad = 0.0;
    private double stepSignedDir = 1.0;
    private double stepMagnitudeRad = 0.0;
    private double stepRiseTimeSec = -1.0;
    private double stepMaxOvershootRad = 0.0;
    private double stepInBandStartSec = -1.0;
    private double stepSettledTimeSec = -1.0;

    public void reset() {
        state = State.IDLE;
        config = null;
        result = null;
        statusMessage = "Idle — Hold A to start Turret Auto-Tune";
        currentRawCommand = 0.0;
        pendingApplyGains = false;
    }

    public void start(
            double nowSec,
            Config config,
            boolean servosPresent,
            boolean feedbackAvailable,
            double originUnwrappedRad,
            double originWrappedRad) {
        this.config = (config != null)
                ? config
                : new Config(0.45, 0.06, 0.30, Math.toRadians(2.5), 0.30, Math.toRadians(2.0),
                Math.toRadians(75.0), 4, Math.toRadians(60.0), 0.035);
        this.result = null;
        this.originUnwrappedRad = sanitizeFinite(originUnwrappedRad, 0.0);
        this.originWrappedRad = wrapAngleRad(originWrappedRad);
        this.phaseStartUnwrappedRad = this.originUnwrappedRad;
        this.ksPos = 0.0;
        this.ksNeg = 0.0;
        this.ksOnsetCandidate = -1.0;
        this.ksOnsetFrames = 0;
        this.ksMaxReachedSec = -1.0;
        this.tunedKs = 0.0;
        this.tunedKp = 0.0;
        this.tunedKd = 0.0;
        this.pendingApplyGains = false;

        if (!servosPresent) {
            abort("Turret CRServos missing in HardwareMap");
            return;
        }
        if (!feedbackAvailable) {
            abort("Analog feedback unavailable or TURRET_USE_ANALOG_FEEDBACK is false");
            return;
        }

        enterState(State.KS_RAMP_POS, nowSec, "kS Ramp (+CCW): slowly ramping power");
    }

    public void abort(String reason) {
        state = State.ABORTED;
        currentRawCommand = 0.0;
        pendingApplyGains = false;
        statusMessage = (reason != null && !reason.isEmpty()) ? ("ABORTED: " + reason) : "ABORTED";
    }

    public State getState() {
        return state;
    }

    public Result getResult() {
        return result;
    }

    public String getStatusMessage() {
        return statusMessage;
    }

    public boolean isRunning() {
        return state != State.IDLE && state != State.COMPLETE && state != State.ABORTED;
    }

    public Output update(double nowSec, double unwrappedRad, double wrappedRad, double velocityRadPerSec) {
        if (state == State.IDLE || state == State.COMPLETE || state == State.ABORTED) {
            return makeStopOutput();
        }
        if (!Double.isFinite(unwrappedRad) || !Double.isFinite(wrappedRad)) {
            abort("Non-finite turret angle reading");
            return makeStopOutput();
        }

        double vel = Double.isFinite(velocityRadPerSec) ? velocityRadPerSec : 0.0;
        double elapsed = Math.max(0.0, nowSec - stateStartSec);

        // Enforce continuous swing-limit guardrail in every active moving state.
        double excursion = Math.abs(unwrappedRad - originUnwrappedRad);
        double activeLimit = (state == State.STEP_VERIFY_1 || state == State.STEP_VERIFY_2)
                ? Math.max(config.swingLimitRad, config.verifyStepRad + Math.toRadians(30.0))
                : config.swingLimitRad;
        if (excursion > activeLimit) {
            abort(String.format(
                    Locale.US,
                    "Turret exceeded +/-%.0f deg safety guard! (%.1f deg)",
                    Math.toDegrees(activeLimit),
                    Math.toDegrees(excursion)));
            return makeStopOutput();
        }

        switch (state) {
            case KS_RAMP_POS:
                handleKsRampPos(nowSec, elapsed, unwrappedRad);
                break;

            case SETTLE_AFTER_KS_POS:
                handleSettleAfterKsPos(nowSec, elapsed, unwrappedRad, vel);
                break;

            case KS_RAMP_NEG:
                handleKsRampNeg(nowSec, elapsed, unwrappedRad);
                break;

            case RETURN_TO_ORIGIN:
                handleReturnToOrigin(nowSec, elapsed, unwrappedRad);
                break;

            case RELAY_OSC:
                handleRelayOsc(nowSec, elapsed, unwrappedRad);
                break;

            case STEP_VERIFY_1:
                handleStepVerify1(nowSec, elapsed, unwrappedRad, vel);
                break;

            case STEP_VERIFY_2:
                handleStepVerify2(nowSec, elapsed, unwrappedRad, vel);
                break;

            default:
                break;
        }

        return buildCurrentOutput(nowSec);
    }

    private void handleKsRampPos(double nowSec, double elapsed, double unwrappedRad) {
        double pwr = Math.min(config.ksMaxPower, elapsed * config.ksRampRate);
        currentRawCommand = pwr;

        double delta = unwrappedRad - phaseStartUnwrappedRad;
        if (delta <= -config.ksMoveThresholdRad) {
            abort("POLARITY MISMATCH: +power rotated turret negatively! Flip TURRET_ANALOG_INVERTED or servo directions");
            return;
        }

        double onsetThresh = 0.45 * config.ksMoveThresholdRad;
        if (delta >= onsetThresh) {
            ksOnsetFrames++;
            if (ksOnsetFrames == 3 && ksOnsetCandidate < 0.0) {
                ksOnsetCandidate = pwr;
            }
        } else {
            ksOnsetFrames = 0;
            ksOnsetCandidate = -1.0;
        }

        if (delta >= config.ksMoveThresholdRad) {
            ksPos = (ksOnsetCandidate >= 0.0) ? ksOnsetCandidate : pwr;
            currentRawCommand = 0.0;
            enterState(State.SETTLE_AFTER_KS_POS, nowSec, String.format(
                    Locale.US,
                    "Measured +kS=%.3f; settling before reverse ramp",
                    ksPos));
            return;
        }
        if (pwr >= config.ksMaxPower - 1e-6) {
            if (ksMaxReachedSec < 0.0) {
                ksMaxReachedSec = nowSec;
            } else if (nowSec - ksMaxReachedSec >= 0.50) {
                abort("Turret did not move up to kS max power. Check servo wiring, CR mode, or analog wire");
            }
        }
    }

    private void handleSettleAfterKsPos(double nowSec, double elapsed, double unwrappedRad, double vel) {
        currentRawCommand = 0.0;
        if (elapsed >= SETTLE_KS_PAUSE_SEC && (Math.abs(vel) <= 0.15 || elapsed >= 0.60)) {
            phaseStartUnwrappedRad = unwrappedRad;
            ksOnsetCandidate = -1.0;
            ksOnsetFrames = 0;
            ksMaxReachedSec = -1.0;
            enterState(State.KS_RAMP_NEG, nowSec, "kS Ramp (-CW): slowly ramping reverse power");
        }
    }

    private void handleKsRampNeg(double nowSec, double elapsed, double unwrappedRad) {
        double mag = Math.min(config.ksMaxPower, elapsed * config.ksRampRate);
        currentRawCommand = -mag;

        double delta = unwrappedRad - phaseStartUnwrappedRad;
        if (delta >= config.ksMoveThresholdRad) {
            abort("POLARITY MISMATCH on reverse ramp! +power rotated opposite to -power");
            return;
        }

        double onsetThresh = 0.45 * config.ksMoveThresholdRad;
        if (delta <= -onsetThresh) {
            ksOnsetFrames++;
            if (ksOnsetFrames == 3 && ksOnsetCandidate < 0.0) {
                ksOnsetCandidate = mag;
            }
        } else {
            ksOnsetFrames = 0;
            ksOnsetCandidate = -1.0;
        }

        if (delta <= -config.ksMoveThresholdRad) {
            ksNeg = (ksOnsetCandidate >= 0.0) ? ksOnsetCandidate : mag;
            tunedKs = clamp(0.85 * 0.5 * (ksPos + ksNeg), 0.005, 0.20);
            returnInBandStartSec = -1.0;
            enterState(State.RETURN_TO_ORIGIN, nowSec, String.format(
                    Locale.US,
                    "kS=%.3f (+%.3f / -%.3f); returning to origin",
                    tunedKs,
                    ksPos,
                    ksNeg));
            return;
        }
        if (mag >= config.ksMaxPower - 1e-6) {
            if (ksMaxReachedSec < 0.0) {
                ksMaxReachedSec = nowSec;
            } else if (nowSec - ksMaxReachedSec >= 0.50) {
                abort("Turret did not reverse up to kS max power");
            }
        }
    }

    private void handleReturnToOrigin(double nowSec, double elapsed, double unwrappedRad) {
        double err = originUnwrappedRad - unwrappedRad;
        double band = Math.max(config.toleranceRad, Math.toRadians(2.0));
        if (Math.abs(err) <= band) {
            currentRawCommand = 0.0;
            if (returnInBandStartSec < 0.0) {
                returnInBandStartSec = nowSec;
            } else if (nowSec - returnInBandStartSec >= 0.25) {
                startRelayPhase(nowSec, originUnwrappedRad, unwrappedRad);
                return;
            }
        } else {
            returnInBandStartSec = -1.0;
            double cap = Math.min(0.25, config.maxTunePower);
            currentRawCommand = clamp(0.55 * err + Math.copySign(tunedKs, err), -cap, cap);
        }

        if (elapsed >= RETURN_TIMEOUT_SEC) {
            if (Math.abs(err) <= 0.5 * config.swingLimitRad) {
                startRelayPhase(nowSec, unwrappedRad, unwrappedRad);
            } else {
                abort("Timed out returning to origin before relay oscillation");
            }
        }
    }

    private void startRelayPhase(double nowSec, double centerUnwrappedRad, double currentUnwrappedRad) {
        relayCenterUnwrappedRad = centerUnwrappedRad;
        double rawAmp = Math.min(config.relayAmplitude, config.maxTunePower);
        relayEffectiveAmp = Math.max(0.08, rawAmp - tunedKs);
        relayPowerMag = Math.min(config.maxTunePower, tunedKs + relayEffectiveAmp);
        relayEffectiveAmp = Math.max(0.05, relayPowerMag - tunedKs);

        relaySign = 1;
        currentRawCommand = relayPowerMag;
        relayLastSwitchSec = nowSec;
        relayCycleStartSec = nowSec;
        double rel = currentUnwrappedRad - relayCenterUnwrappedRad;
        relayCycleMaxRel = rel;
        relayCycleMinRel = rel;
        relayCompletedCycles = 0;
        relayMeasuredCycles = 0;
        relayPeriodSum = 0.0;
        relayAmpSum = 0.0;

        enterState(State.RELAY_OSC, nowSec, String.format(
                Locale.US,
                "Relay Oscillation (0/%d): measuring Ku and Tu",
                config.requiredRelayCycles));
    }

    private void handleRelayOsc(double nowSec, double elapsed, double unwrappedRad) {
        if (elapsed >= RELAY_TIMEOUT_SEC) {
            abort("Relay oscillation timed out");
            return;
        }
        if ((nowSec - relayLastSwitchSec) > RELAY_STALL_TIMEOUT_SEC) {
            abort("Relay oscillation stalled — increase TURRET_RELAY_AMPLITUDE or check friction");
            return;
        }

        double rel = unwrappedRad - relayCenterUnwrappedRad;
        if (rel > relayCycleMaxRel) {
            relayCycleMaxRel = rel;
        }
        if (rel < relayCycleMinRel) {
            relayCycleMinRel = rel;
        }

        if (relaySign > 0 && rel >= config.relayHysteresisRad) {
            relaySign = -1;
            relayLastSwitchSec = nowSec;
        } else if (relaySign < 0 && rel <= -config.relayHysteresisRad) {
            relaySign = 1;
            relayLastSwitchSec = nowSec;
            relayCompletedCycles++;

            if (relayCompletedCycles >= 2) {
                double period = nowSec - relayCycleStartSec;
                double amp = 0.5 * (relayCycleMaxRel - relayCycleMinRel);
                if (period >= 0.05 && amp >= 1e-4) {
                    relayPeriodSum += period;
                    relayAmpSum += amp;
                    relayMeasuredCycles++;
                }
            }

            relayCycleStartSec = nowSec;
            relayCycleMaxRel = rel;
            relayCycleMinRel = rel;

            statusMessage = String.format(
                    Locale.US,
                    "Relay Oscillation (%d/%d): measuring Ku and Tu",
                    relayCompletedCycles,
                    config.requiredRelayCycles);

            int targetMeasured = Math.max(2, config.requiredRelayCycles - 1);
            if (relayCompletedCycles >= config.requiredRelayCycles && relayMeasuredCycles >= targetMeasured) {
                double meanTu = Math.max(0.12, relayPeriodSum / relayMeasuredCycles);
                double meanAmp = relayAmpSum / relayMeasuredCycles;
                if (meanAmp < 1e-4) {
                    abort("Measured relay oscillation amplitude is too small");
                    return;
                }

                double eps = config.relayHysteresisRad;
                double denomSq = Math.max(0.0, meanAmp * meanAmp - eps * eps);
                double denom = Math.max(Math.sqrt(denomSq), 0.35 * meanAmp);
                relayKu = (4.0 * relayEffectiveAmp) / (Math.PI * denom);
                relayTuSec = meanTu;
                relayAmplitudeDeg = Math.toDegrees(meanAmp);

                tunedKp = clamp(0.32 * relayKu, 0.15, 3.5);
                tunedKd = clamp(0.12 * tunedKp * relayTuSec, 0.0, 0.35);
                pendingApplyGains = true;

                beginVerifyStep(
                        State.STEP_VERIFY_1,
                        nowSec,
                        unwrappedRad,
                        originUnwrappedRad + config.verifyStepRad,
                        wrapAngleRad(originWrappedRad + config.verifyStepRad),
                        String.format(
                                Locale.US,
                                "Verify Step 1/2 (+%.0f deg): kP=%.3f, kD=%.3f, kS=%.3f",
                                Math.toDegrees(config.verifyStepRad),
                                tunedKp,
                                tunedKd,
                                tunedKs));
                return;
            }
        }

        currentRawCommand = relaySign * relayPowerMag;
    }

    private void beginVerifyStep(
            State stepState,
            double nowSec,
            double startUnwrapped,
            double targetUnwrapped,
            double targetWrapped,
            String message) {
        stepStartUnwrappedRad = startUnwrapped;
        stepTargetUnwrappedRad = targetUnwrapped;
        currentTargetWrappedRad = targetWrapped;
        stepSignedDir = (targetUnwrapped >= startUnwrapped) ? 1.0 : -1.0;
        stepMagnitudeRad = Math.max(Math.toRadians(5.0), Math.abs(targetUnwrapped - startUnwrapped));
        stepRiseTimeSec = -1.0;
        stepMaxOvershootRad = 0.0;
        stepInBandStartSec = -1.0;
        stepSettledTimeSec = -1.0;
        enterState(stepState, nowSec, message);
    }

    private void trackVerifyMetrics(double elapsed, double unwrappedRad, double vel) {
        double progressRad = (unwrappedRad - stepStartUnwrappedRad) * stepSignedDir;
        if (stepRiseTimeSec < 0.0 && progressRad >= 0.90 * stepMagnitudeRad) {
            stepRiseTimeSec = elapsed;
        }
        double overshootRad = Math.max(0.0, progressRad - stepMagnitudeRad);
        if (overshootRad > stepMaxOvershootRad) {
            stepMaxOvershootRad = overshootRad;
        }

        double errRad = stepTargetUnwrappedRad - unwrappedRad;
        double settleBand = Math.max(config.toleranceRad, Math.toRadians(2.5));
        if (Math.abs(errRad) <= settleBand && Math.abs(vel) <= 0.30) {
            if (stepInBandStartSec < 0.0) {
                stepInBandStartSec = elapsed;
                stepSettledTimeSec = elapsed;
            }
        } else {
            stepInBandStartSec = -1.0;
            stepSettledTimeSec = -1.0;
        }
    }

    private boolean isVerifyStepDone(double elapsed) {
        boolean settledEnough = elapsed >= 0.50
                && stepInBandStartSec >= 0.0
                && (elapsed - stepInBandStartSec) >= 0.40;
        return settledEnough || elapsed >= STEP_VERIFY_TIMEOUT_SEC;
    }

    private void handleStepVerify1(double nowSec, double elapsed, double unwrappedRad, double vel) {
        trackVerifyMetrics(elapsed, unwrappedRad, vel);
        if (!isVerifyStepDone(elapsed)) {
            return;
        }

        double ovDeg = Math.toDegrees(stepMaxOvershootRad);
        double settledSec = (stepSettledTimeSec >= 0.0) ? stepSettledTimeSec : elapsed;
        if (ovDeg > 6.0) {
            tunedKp = clamp(tunedKp * 0.80, 0.15, 3.5);
            tunedKd = clamp(Math.max(tunedKd * 1.25, 0.015), 0.0, 0.35);
            pendingApplyGains = true;
        } else if (ovDeg > 3.0) {
            tunedKd = clamp(Math.max(tunedKd * 1.15, 0.010), 0.0, 0.35);
            pendingApplyGains = true;
        } else if (ovDeg < 0.8 && settledSec > 1.30) {
            tunedKp = clamp(tunedKp * 1.15, 0.15, 3.5);
            pendingApplyGains = true;
        }

        beginVerifyStep(
                State.STEP_VERIFY_2,
                nowSec,
                unwrappedRad,
                originUnwrappedRad,
                originWrappedRad,
                String.format(
                        Locale.US,
                        "Verify Step 2/2 (return): kP=%.3f, kD=%.3f, kS=%.3f",
                        tunedKp,
                        tunedKd,
                        tunedKs));
    }

    private void handleStepVerify2(double nowSec, double elapsed, double unwrappedRad, double vel) {
        trackVerifyMetrics(elapsed, unwrappedRad, vel);
        if (!isVerifyStepDone(elapsed)) {
            return;
        }

        double riseSec = (stepRiseTimeSec >= 0.0) ? stepRiseTimeSec : elapsed;
        double ovDeg = Math.toDegrees(stepMaxOvershootRad);
        double settleSec = (stepSettledTimeSec >= 0.0) ? stepSettledTimeSec : elapsed;
        double finalErrDeg = Math.toDegrees(Math.abs(stepTargetUnwrappedRad - unwrappedRad));
        double suggestedVisionKp = clamp(tunedKp * Math.toRadians(1.0) * 0.75, 0.005, 0.06);

        result = new Result(
                tunedKp,
                tunedKd,
                tunedKs,
                suggestedVisionKp,
                ksPos,
                ksNeg,
                relayKu,
                relayTuSec,
                relayAmplitudeDeg,
                riseSec,
                ovDeg,
                settleSec,
                finalErrDeg);

        pendingApplyGains = true;
        currentRawCommand = 0.0;
        state = State.COMPLETE;
        statusMessage = String.format(
                Locale.US,
                "COMPLETE: kP=%.3f, kD=%.3f, kS=%.3f (Ov %.1f deg, Err %.1f deg)",
                tunedKp,
                tunedKd,
                tunedKs,
                ovDeg,
                finalErrDeg);
    }

    private void enterState(State nextState, double nowSec, String message) {
        state = nextState;
        stateStartSec = nowSec;
        statusMessage = message;
    }

    private Output buildCurrentOutput(double nowSec) {
        if (state == State.IDLE || state == State.COMPLETE || state == State.ABORTED) {
            return makeStopOutput();
        }

        boolean applyFlag = pendingApplyGains;
        pendingApplyGains = false;
        double progress = computeProgressPct(nowSec);

        switch (state) {
            case SETTLE_AFTER_KS_POS:
                return new Output(
                        state,
                        CommandMode.STOP,
                        0.0,
                        currentTargetWrappedRad,
                        tunedKp,
                        tunedKd,
                        tunedKs,
                        config.maxTunePower,
                        false,
                        progress,
                        statusMessage);

            case KS_RAMP_POS:
            case KS_RAMP_NEG:
            case RETURN_TO_ORIGIN:
            case RELAY_OSC:
                return new Output(
                        state,
                        CommandMode.RAW_POWER,
                        currentRawCommand,
                        currentTargetWrappedRad,
                        tunedKp,
                        tunedKd,
                        tunedKs,
                        config.maxTunePower,
                        false,
                        progress,
                        statusMessage);

            case STEP_VERIFY_1:
            case STEP_VERIFY_2:
                return new Output(
                        state,
                        CommandMode.CLOSED_LOOP_TARGET_ANGLE,
                        0.0,
                        currentTargetWrappedRad,
                        tunedKp,
                        tunedKd,
                        tunedKs,
                        config.maxTunePower,
                        applyFlag,
                        progress,
                        statusMessage);

            default:
                return makeStopOutput();
        }
    }

    private Output makeStopOutput() {
        boolean applyFlag = pendingApplyGains;
        pendingApplyGains = false;
        double progress = (state == State.COMPLETE) ? 100.0 : 0.0;
        double cap = (config != null) ? config.maxTunePower : 0.45;
        return new Output(
                state,
                CommandMode.STOP,
                0.0,
                originWrappedRad,
                tunedKp,
                tunedKd,
                tunedKs,
                cap,
                applyFlag,
                progress,
                statusMessage);
    }

    private double computeProgressPct(double nowSec) {
        double elapsed = Math.max(0.0, nowSec - stateStartSec);
        switch (state) {
            case IDLE:
                return 0.0;
            case KS_RAMP_POS:
                return 10.0 * clamp((elapsed * config.ksRampRate) / config.ksMaxPower, 0.0, 1.0);
            case SETTLE_AFTER_KS_POS:
                return 10.0 + 3.0 * clamp(elapsed / SETTLE_KS_PAUSE_SEC, 0.0, 1.0);
            case KS_RAMP_NEG:
                return 13.0 + 10.0 * clamp((elapsed * config.ksRampRate) / config.ksMaxPower, 0.0, 1.0);
            case RETURN_TO_ORIGIN:
                return 23.0 + 10.0 * clamp(elapsed / RETURN_TIMEOUT_SEC, 0.0, 1.0);
            case RELAY_OSC:
                return 33.0 + 37.0 * clamp((double) relayCompletedCycles / Math.max(1, config.requiredRelayCycles), 0.0, 1.0);
            case STEP_VERIFY_1:
                return 70.0 + 15.0 * clamp(elapsed / STEP_VERIFY_TIMEOUT_SEC, 0.0, 1.0);
            case STEP_VERIFY_2:
                return 85.0 + 15.0 * clamp(elapsed / STEP_VERIFY_TIMEOUT_SEC, 0.0, 1.0);
            case COMPLETE:
                return 100.0;
            default:
                return 0.0;
        }
    }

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

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double clamp(double value, double min, double max) {
        if (!Double.isFinite(value)) {
            return min;
        }
        return Math.max(min, Math.min(max, value));
    }
}
