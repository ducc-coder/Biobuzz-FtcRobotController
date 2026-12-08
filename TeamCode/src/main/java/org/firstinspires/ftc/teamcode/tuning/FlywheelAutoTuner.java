package org.firstinspires.ftc.teamcode.tuning;

import java.util.Arrays;
import java.util.Locale;

/**
 * Pure-Java automated velocity PIDF tuner for the dual-motor BioBuzz flywheel.
 *
 * <h3>Tuning Stages</h3>
 * <ol>
 *   <li><b>Sanity Check</b>: Drives gentle positive open-loop power and aborts on missing hardware,
 *       unplugged encoder wires, reversed motor directions, or opposing dual-motor encoders.</li>
 *   <li><b>Two-Point Open-Loop Step ID</b>: Steps through low and high open-loop duty cycles to
 *       measure steady-state velocities, time constant &tau;, left/right motor symmetry, maximum
 *       free speed {@code V_max}, and initial REV Hub feedforward {@code kF = 32767 / V_max}.</li>
 *   <li><b>Closed-Loop {@code kF} Trim</b>: Runs {@code RUN_USING_ENCODER} with {@code kP = 0.1 * kF}
 *       at the effective scoring target and solves steady-state error to refine {@code kF}.</li>
 *   <li><b>Closed-Loop {@code kP} Optimization</b>: Executes up to {@code maxKpTrials} steps from
 *       low-to-high velocity, scoring rise time, overshoot, steady-state error, and ripple to pick
 *       the crispest non-oscillatory proportional gain.</li>
 * </ol>
 */
public class FlywheelAutoTuner {

    public enum State {
        IDLE,
        SANITY_CHECK,
        OPEN_LOOP_LOW,
        OPEN_LOOP_HIGH,
        KF_TRIM,
        KP_DROP_TO_LOW,
        KP_STEP_HIGH,
        COMPLETE,
        ABORTED
    }

    public enum CommandMode {
        STOP,
        OPEN_LOOP_POWER,
        CLOSED_LOOP_VELOCITY
    }

    public static final class Config {
        public final double sanityPower;
        public final double lowStepPower;
        public final double highStepPower;
        public final double settleSec;
        public final double requestedTargetTps;
        public final double requestedLowTps;
        public final int maxKpTrials;
        public final double targetOvershootPct;
        public final double maxSymmetryDiffPct;

        public Config(
                double sanityPower,
                double lowStepPower,
                double highStepPower,
                double settleSec,
                double requestedTargetTps,
                double requestedLowTps,
                int maxKpTrials,
                double targetOvershootPct,
                double maxSymmetryDiffPct) {
            this.sanityPower = clamp(sanitizeFinite(sanityPower, 0.35), 0.15, 0.60);
            double clampedLow = clamp(sanitizeFinite(lowStepPower, 0.50), 0.25, 0.70);
            double clampedHigh = clamp(sanitizeFinite(highStepPower, 0.90), Math.min(0.95, clampedLow + 0.15), 1.0);
            this.lowStepPower = clampedLow;
            this.highStepPower = clampedHigh;
            this.settleSec = clamp(sanitizeFinite(settleSec, 2.0), 1.0, 5.0);
            this.requestedTargetTps = Math.max(200.0, sanitizeFinite(requestedTargetTps, 1600.0));
            this.requestedLowTps = Math.max(100.0, sanitizeFinite(requestedLowTps, 700.0));
            this.maxKpTrials = Math.max(1, Math.min(12, maxKpTrials));
            this.targetOvershootPct = clamp(sanitizeFinite(targetOvershootPct, 5.0), 0.5, 25.0);
            this.maxSymmetryDiffPct = clamp(sanitizeFinite(maxSymmetryDiffPct, 25.0), 5.0, 100.0);
        }
    }

    public static final class Output {
        public final State state;
        public final CommandMode commandMode;
        public final double openLoopPower;
        public final double targetVelocityTps;
        public final double candidateKp;
        public final double candidateKi;
        public final double candidateKd;
        public final double candidateKf;
        public final boolean applyPidf;
        public final double progressPct;
        public final String statusMessage;

        public Output(
                State state,
                CommandMode commandMode,
                double openLoopPower,
                double targetVelocityTps,
                double candidateKp,
                double candidateKi,
                double candidateKd,
                double candidateKf,
                boolean applyPidf,
                double progressPct,
                String statusMessage) {
            this.state = state;
            this.commandMode = commandMode;
            this.openLoopPower = openLoopPower;
            this.targetVelocityTps = targetVelocityTps;
            this.candidateKp = candidateKp;
            this.candidateKi = candidateKi;
            this.candidateKd = candidateKd;
            this.candidateKf = candidateKf;
            this.applyPidf = applyPidf;
            this.progressPct = clamp(progressPct, 0.0, 100.0);
            this.statusMessage = statusMessage != null ? statusMessage : "";
        }
    }

    public static final class Result {
        public final double kP;
        public final double kI;
        public final double kD;
        public final double kF;
        public final double measuredVMaxTps;
        public final double measuredTauSec;
        public final double effectiveTargetTps;
        public final double bestRiseTimeSec;
        public final double bestOvershootPct;
        public final double bestSteadyStateErrorTps;
        public final double bestRippleTps;
        public final double leftRightSymmetryDiffPct;
        public final boolean symmetryWarning;
        public final boolean targetClampedWarning;

        public Result(
                double kP,
                double kI,
                double kD,
                double kF,
                double measuredVMaxTps,
                double measuredTauSec,
                double effectiveTargetTps,
                double bestRiseTimeSec,
                double bestOvershootPct,
                double bestSteadyStateErrorTps,
                double bestRippleTps,
                double leftRightSymmetryDiffPct,
                boolean symmetryWarning,
                boolean targetClampedWarning) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
            this.measuredVMaxTps = measuredVMaxTps;
            this.measuredTauSec = measuredTauSec;
            this.effectiveTargetTps = effectiveTargetTps;
            this.bestRiseTimeSec = bestRiseTimeSec;
            this.bestOvershootPct = bestOvershootPct;
            this.bestSteadyStateErrorTps = bestSteadyStateErrorTps;
            this.bestRippleTps = bestRippleTps;
            this.leftRightSymmetryDiffPct = leftRightSymmetryDiffPct;
            this.symmetryWarning = symmetryWarning;
            this.targetClampedWarning = targetClampedWarning;
        }
    }

    private static final double KP_STEP_DURATION_SEC = 1.35;
    private static final double KP_DROP_TIMEOUT_SEC = 1.50;
    private static final double KF_TRIM_MIN_SEC = 1.25;
    private static final double KF_TRIM_MAX_SEC = 1.80;

    private State state = State.IDLE;
    private Config config;
    private Result result;
    private String statusMessage = "Idle — Hold A to start Flywheel Auto-Tune";

    private double stateStartSec = 0.0;
    private double dropInBandStartSec = -1.0;

    private double vLow = 0.0;
    private double vHigh = 0.0;
    private double measuredVMaxTps = 0.0;
    private double measuredTauSec = 0.0;
    private double effectiveTargetTps = 0.0;
    private double effectiveLowTps = 0.0;
    private double kfInit = 0.0;
    private double tunedKf = 0.0;

    private double leftRightSymmetryDiffPct = 0.0;
    private boolean symmetryWarning = false;
    private boolean targetClampedWarning = false;

    private double candidateKp = 0.0;
    private double candidateKi = 0.0;
    private double candidateKd = 0.0;
    private double candidateKf = 0.0;
    private boolean pendingPidfApply = false;

    private int trialIndex = 0;
    private double kpLowBound = 0.0;
    private double kpHighBound = 0.0;
    private double startStepVel = 0.0;

    private double bestScore = Double.POSITIVE_INFINITY;
    private double bestKp = 0.0;
    private double bestRiseTimeSec = 0.0;
    private double bestOvershootPct = 0.0;
    private double bestSteadyStateErrorTps = 0.0;
    private double bestRippleTps = 0.0;

    private final SampleSeries series = new SampleSeries();

    public void reset() {
        state = State.IDLE;
        config = null;
        result = null;
        statusMessage = "Idle — Hold A to start Flywheel Auto-Tune";
        series.clear();
        pendingPidfApply = false;
    }

    public void start(double nowSec, Config config, boolean leftPresent, boolean rightPresent) {
        this.config = (config != null) ? config : new Config(0.35, 0.50, 0.90, 2.0, 1600.0, 700.0, 5, 5.0, 25.0);
        this.result = null;
        this.vLow = 0.0;
        this.vHigh = 0.0;
        this.measuredVMaxTps = 0.0;
        this.measuredTauSec = 0.0;
        this.effectiveTargetTps = 0.0;
        this.effectiveLowTps = 0.0;
        this.kfInit = 0.0;
        this.tunedKf = 0.0;
        this.leftRightSymmetryDiffPct = 0.0;
        this.symmetryWarning = false;
        this.targetClampedWarning = false;
        this.candidateKp = 0.0;
        this.candidateKi = 0.0;
        this.candidateKd = 0.0;
        this.candidateKf = 0.0;
        this.pendingPidfApply = false;
        this.trialIndex = 0;
        this.kpLowBound = 0.0;
        this.kpHighBound = 0.0;
        this.startStepVel = 0.0;
        this.bestScore = Double.POSITIVE_INFINITY;
        this.bestKp = 0.0;
        this.bestRiseTimeSec = 0.0;
        this.bestOvershootPct = 0.0;
        this.bestSteadyStateErrorTps = 0.0;
        this.bestRippleTps = 0.0;

        if (!leftPresent && !rightPresent) {
            abort("No flywheel motors found in HardwareMap");
            return;
        }

        enterState(State.SANITY_CHECK, nowSec, "Sanity Check: spinning open-loop at "
                + String.format(Locale.US, "%.0f%%", this.config.sanityPower * 100.0));
    }

    public void abort(String reason) {
        state = State.ABORTED;
        pendingPidfApply = false;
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

    public Output update(double nowSec, boolean leftPresent, boolean rightPresent, double leftVelTps, double rightVelTps) {
        if (state == State.IDLE || state == State.COMPLETE || state == State.ABORTED) {
            return makeStopOutput();
        }
        if (!leftPresent && !rightPresent) {
            abort("Flywheel motors missing");
            return makeStopOutput();
        }

        double lVel = Double.isFinite(leftVelTps) ? leftVelTps : 0.0;
        double rVel = Double.isFinite(rightVelTps) ? rightVelTps : 0.0;
        double avgVel;
        if (leftPresent && rightPresent) {
            avgVel = 0.5 * (lVel + rVel);
        } else if (leftPresent) {
            avgVel = lVel;
        } else {
            avgVel = rVel;
        }

        double elapsed = Math.max(0.0, nowSec - stateStartSec);

        switch (state) {
            case SANITY_CHECK:
                handleSanityCheck(nowSec, elapsed, leftPresent, rightPresent, lVel, rVel, avgVel);
                break;

            case OPEN_LOOP_LOW:
                handleOpenLoopLow(nowSec, elapsed, avgVel, lVel, rVel);
                break;

            case OPEN_LOOP_HIGH:
                handleOpenLoopHigh(nowSec, elapsed, leftPresent, rightPresent, avgVel, lVel, rVel);
                break;

            case KF_TRIM:
                handleKfTrim(nowSec, elapsed, avgVel, lVel, rVel);
                break;

            case KP_DROP_TO_LOW:
                handleKpDropToLow(nowSec, elapsed, avgVel);
                break;

            case KP_STEP_HIGH:
                handleKpStepHigh(nowSec, elapsed, avgVel, lVel, rVel);
                break;

            default:
                break;
        }

        return buildCurrentOutput(nowSec);
    }

    private void handleSanityCheck(
            double nowSec,
            double elapsed,
            boolean leftPresent,
            boolean rightPresent,
            double lVel,
            double rVel,
            double avgVel) {
        if (elapsed >= 0.60) {
            if (leftPresent && rightPresent) {
                if ((lVel > 100.0 && rVel < -100.0) || (lVel < -100.0 && rVel > 100.0)) {
                    abort("Opposite flywheel encoder signs! Check FLYWHEEL_LEFT_REVERSED / FLYWHEEL_RIGHT_REVERSED");
                    return;
                }
                if ((lVel > 200.0 && Math.abs(rVel) < 40.0) || (rVel > 200.0 && Math.abs(lVel) < 40.0)) {
                    abort("One flywheel encoder reads ~0 tps while other spins! Check encoder cable");
                    return;
                }
            }
            if (avgVel < -50.0) {
                abort("Negative flywheel velocity! Flip FLYWHEEL_*_REVERSED");
                return;
            }
        }

        if (elapsed >= 1.10) {
            if (avgVel < 80.0) {
                abort("No positive velocity detected (<80 tps). Check motor & encoder wiring");
                return;
            }
            enterState(State.OPEN_LOOP_LOW, nowSec, "Open-Loop Step 1/2: measuring low-power steady speed");
        } else if (elapsed >= 1.40) {
            abort("Sanity check timeout");
        }
    }

    private void handleOpenLoopLow(double nowSec, double elapsed, double avgVel, double lVel, double rVel) {
        series.add(elapsed, avgVel, lVel, rVel);
        boolean settled = elapsed >= 0.70 && series.isTailSettled(elapsed, 0.35, 25.0, 0.02);
        if (settled || elapsed >= config.settleSec) {
            vLow = series.tailMean(elapsed, 0.35);
            if (!Double.isFinite(vLow) || vLow < 50.0) {
                vLow = avgVel;
            }
            enterState(State.OPEN_LOOP_HIGH, nowSec, "Open-Loop Step 2/2: measuring V_max & tau");
        }
    }

    private void handleOpenLoopHigh(
            double nowSec,
            double elapsed,
            boolean leftPresent,
            boolean rightPresent,
            double avgVel,
            double lVel,
            double rVel) {
        series.add(elapsed, avgVel, lVel, rVel);
        boolean settled = elapsed >= 0.70 && series.isTailSettled(elapsed, 0.35, 25.0, 0.02);
        if (!settled && elapsed < config.settleSec + 0.80) {
            return;
        }

        vHigh = series.tailMean(elapsed, 0.35);
        if (!Double.isFinite(vHigh)) {
            vHigh = avgVel;
        }

        if (leftPresent && rightPresent) {
            double meanL = series.tailLeftMean(elapsed, 0.35);
            double meanR = series.tailRightMean(elapsed, 0.35);
            double avgLR = 0.5 * (meanL + meanR);
            if (avgLR > 100.0) {
                leftRightSymmetryDiffPct = Math.abs(meanL - meanR) / avgLR * 100.0;
                symmetryWarning = leftRightSymmetryDiffPct > config.maxSymmetryDiffPct;
            }
        }

        if (vHigh <= vLow + 50.0 || (vHigh / config.highStepPower) < 200.0) {
            abort("Flywheel failed to accelerate during high-power step");
            return;
        }

        // Estimate 63.2% step time constant tau from recorded step response.
        double v63 = vLow + 0.632 * (vHigh - vLow);
        measuredTauSec = Math.max(0.05, series.findFirstCrossingTime(v63, elapsed));

        // Extrapolate free speed V_max at 1.0 duty cycle with linear vs ratio consistency guard.
        double vMaxRatio = vHigh / config.highStepPower;
        double powerSpan = Math.max(0.05, config.highStepPower - config.lowStepPower);
        double slope = (vHigh - vLow) / powerSpan;
        double intercept = vHigh - slope * config.highStepPower;
        double vMaxLin = slope + intercept;
        if (vMaxLin >= 0.85 * vMaxRatio && vMaxLin <= 1.15 * vMaxRatio) {
            measuredVMaxTps = vMaxLin;
        } else {
            measuredVMaxTps = vMaxRatio;
        }

        targetClampedWarning = config.requestedTargetTps > 0.85 * measuredVMaxTps;
        effectiveTargetTps = clamp(config.requestedTargetTps, 0.35 * measuredVMaxTps, 0.80 * measuredVMaxTps);

        double lowMin = 0.20 * measuredVMaxTps;
        double lowMax = effectiveTargetTps - Math.max(200.0, 0.20 * measuredVMaxTps);
        if (lowMax < lowMin) {
            lowMin = Math.max(50.0, effectiveTargetTps - 200.0);
        }
        effectiveLowTps = clamp(config.requestedLowTps, lowMin, lowMax);
        if (effectiveTargetTps - effectiveLowTps < 150.0) {
            effectiveLowTps = Math.max(50.0, effectiveTargetTps - 150.0);
        }

        kfInit = 32767.0 / measuredVMaxTps;
        candidateKf = kfInit;
        candidateKp = 0.1 * kfInit;
        candidateKi = 0.0;
        candidateKd = 0.0;
        pendingPidfApply = true;

        enterState(State.KF_TRIM, nowSec, String.format(
                Locale.US,
                "kF Trim: V_max=%.0f tps, kF_init=%.2f",
                measuredVMaxTps,
                kfInit));
    }

    private void handleKfTrim(double nowSec, double elapsed, double avgVel, double lVel, double rVel) {
        series.add(elapsed, avgVel, lVel, rVel);
        boolean settled = elapsed >= KF_TRIM_MIN_SEC
                && series.isTailStdDevBelow(elapsed, 0.40, Math.max(20.0, 0.015 * effectiveTargetTps));
        if (!settled && elapsed < KF_TRIM_MAX_SEC) {
            return;
        }

        double vSs = series.tailMean(elapsed, 0.40);
        if (!Double.isFinite(vSs) || vSs < 100.0) {
            abort("Closed-loop velocity collapsed during kF trim");
            return;
        }

        double kpTrim = 0.1 * kfInit;
        double rawTunedKf = (kfInit * effectiveTargetTps + kpTrim * (effectiveTargetTps - vSs)) / vSs;
        tunedKf = clamp(rawTunedKf, 0.75 * kfInit, 1.35 * kfInit);

        trialIndex = 0;
        kpLowBound = 0.0;
        kpHighBound = 0.0;
        bestScore = Double.POSITIVE_INFINITY;

        candidateKf = tunedKf;
        candidateKp = clamp(0.6 * tunedKf, 2.0, 25.0);
        candidateKi = 0.0;
        candidateKd = 0.0;
        pendingPidfApply = true;

        enterState(State.KP_DROP_TO_LOW, nowSec, String.format(
                Locale.US,
                "Trial 1/%d: dropping to %.0f tps (kP=%.2f, kF=%.2f)",
                config.maxKpTrials,
                effectiveLowTps,
                candidateKp,
                tunedKf));
    }

    private void handleKpDropToLow(double nowSec, double elapsed, double avgVel) {
        double band = Math.max(60.0, 0.06 * effectiveTargetTps);
        if (Math.abs(avgVel - effectiveLowTps) <= band) {
            if (dropInBandStartSec < 0.0) {
                dropInBandStartSec = nowSec;
            }
        } else {
            dropInBandStartSec = -1.0;
        }

        if ((dropInBandStartSec >= 0.0 && (nowSec - dropInBandStartSec) >= 0.25)
                || elapsed >= KP_DROP_TIMEOUT_SEC) {
            startStepVel = avgVel;
            enterState(State.KP_STEP_HIGH, nowSec, String.format(
                    Locale.US,
                    "Trial %d/%d: stepping to %.0f tps (kP=%.2f)",
                    trialIndex + 1,
                    config.maxKpTrials,
                    effectiveTargetTps,
                    candidateKp));
        }
    }

    private void handleKpStepHigh(double nowSec, double elapsed, double avgVel, double lVel, double rVel) {
        series.add(elapsed, avgVel, lVel, rVel);
        if (elapsed < KP_STEP_DURATION_SEC) {
            return;
        }

        double stepSize = Math.max(100.0, effectiveTargetTps - startStepVel);
        double riseTarget = startStepVel + 0.90 * stepSize;
        double riseTimeSec = series.findFirstCrossingTime(riseTarget, KP_STEP_DURATION_SEC);

        double peakVel = series.maxVel();
        double overshootPct = Math.max(0.0, ((peakVel - effectiveTargetTps) / stepSize) * 100.0);

        double oscThreshold = startStepVel + 0.95 * stepSize;
        int oscCrossings = series.countErrorSignCrossingsAfter(oscThreshold, effectiveTargetTps, 15.0);

        double tailStart = Math.max(0.0, elapsed - 0.45);
        double tailMean = series.meanSince(tailStart);
        double rippleTps = series.stdDevSince(tailStart);
        double ssErr = Math.abs(tailMean - effectiveTargetTps);

        double overshootPenalty = (overshootPct > config.targetOvershootPct)
                ? (overshootPct - config.targetOvershootPct) * 8.0
                : overshootPct * 1.0;
        double oscPenalty = (oscCrossings >= 3) ? 40.0 * (oscCrossings - 2) : 0.0;
        double score = riseTimeSec * 100.0
                + overshootPenalty
                + Math.max(0.0, rippleTps - 20.0) * 1.5
                + ssErr * 0.4
                + oscPenalty;

        if (score < bestScore) {
            bestScore = score;
            bestKp = candidateKp;
            bestRiseTimeSec = riseTimeSec;
            bestOvershootPct = overshootPct;
            bestSteadyStateErrorTps = ssErr;
            bestRippleTps = rippleTps;
        }

        trialIndex++;
        boolean alreadyCrisp = riseTimeSec <= 0.22
                && overshootPct <= config.targetOvershootPct
                && oscCrossings < 3
                && rippleTps <= 35.0;

        if (trialIndex >= config.maxKpTrials || alreadyCrisp) {
            finishTuning();
            return;
        }

        // Adapt kP using bounded bisection + exponential probe.
        if (overshootPct > config.targetOvershootPct || oscCrossings >= 3 || rippleTps > 55.0) {
            kpHighBound = candidateKp;
            if (kpLowBound > 0.0) {
                candidateKp = 0.5 * (kpLowBound + kpHighBound);
            } else {
                candidateKp = Math.max(1.0, candidateKp * 0.60);
            }
        } else if (overshootPct < 0.6 * config.targetOvershootPct && riseTimeSec > 0.22) {
            kpLowBound = candidateKp;
            if (kpHighBound > 0.0) {
                candidateKp = 0.5 * (kpLowBound + kpHighBound);
            } else {
                candidateKp = Math.min(3.5 * tunedKf, candidateKp * 1.55);
            }
        } else if (kpHighBound > 0.0 && kpHighBound > candidateKp) {
            kpLowBound = candidateKp;
            candidateKp = 0.5 * (kpLowBound + kpHighBound);
        } else {
            kpLowBound = candidateKp;
            candidateKp = Math.min(3.5 * tunedKf, candidateKp * 1.15);
        }

        candidateKp = clamp(candidateKp, 1.0, 4.0 * tunedKf);
        candidateKf = tunedKf;
        candidateKi = 0.0;
        candidateKd = 0.0;
        pendingPidfApply = true;

        enterState(State.KP_DROP_TO_LOW, nowSec, String.format(
                Locale.US,
                "Trial %d/%d: dropping to %.0f tps (kP=%.2f, kF=%.2f)",
                trialIndex + 1,
                config.maxKpTrials,
                effectiveLowTps,
                candidateKp,
                tunedKf));
    }

    private void finishTuning() {
        candidateKp = bestKp;
        candidateKi = 0.0;
        candidateKd = 0.0;
        candidateKf = tunedKf;
        pendingPidfApply = true;

        result = new Result(
                bestKp,
                0.0,
                0.0,
                tunedKf,
                measuredVMaxTps,
                measuredTauSec,
                effectiveTargetTps,
                bestRiseTimeSec,
                bestOvershootPct,
                bestSteadyStateErrorTps,
                bestRippleTps,
                leftRightSymmetryDiffPct,
                symmetryWarning,
                targetClampedWarning);

        state = State.COMPLETE;
        statusMessage = String.format(
                Locale.US,
                "COMPLETE: kP=%.2f, kF=%.2f (Rise %.2fs, Overshoot %.1f%%)",
                bestKp,
                tunedKf,
                bestRiseTimeSec,
                bestOvershootPct);
    }

    private void enterState(State nextState, double nowSec, String message) {
        state = nextState;
        stateStartSec = nowSec;
        dropInBandStartSec = -1.0;
        series.clear();
        statusMessage = message;
    }

    private Output buildCurrentOutput(double nowSec) {
        if (state == State.COMPLETE || state == State.ABORTED || state == State.IDLE) {
            return makeStopOutput();
        }
        double applyKp = candidateKp;
        double applyKi = candidateKi;
        double applyKd = candidateKd;
        double applyKf = candidateKf;
        boolean applyFlag = pendingPidfApply;
        pendingPidfApply = false;

        double progress = computeProgressPct(nowSec);

        switch (state) {
            case SANITY_CHECK:
                return new Output(
                        state,
                        CommandMode.OPEN_LOOP_POWER,
                        config.sanityPower,
                        0.0,
                        applyKp,
                        applyKi,
                        applyKd,
                        applyKf,
                        false,
                        progress,
                        statusMessage);

            case OPEN_LOOP_LOW:
                return new Output(
                        state,
                        CommandMode.OPEN_LOOP_POWER,
                        config.lowStepPower,
                        0.0,
                        applyKp,
                        applyKi,
                        applyKd,
                        applyKf,
                        false,
                        progress,
                        statusMessage);

            case OPEN_LOOP_HIGH:
                return new Output(
                        state,
                        CommandMode.OPEN_LOOP_POWER,
                        config.highStepPower,
                        0.0,
                        applyKp,
                        applyKi,
                        applyKd,
                        applyKf,
                        false,
                        progress,
                        statusMessage);

            case KF_TRIM:
            case KP_STEP_HIGH:
                return new Output(
                        state,
                        CommandMode.CLOSED_LOOP_VELOCITY,
                        0.0,
                        effectiveTargetTps,
                        applyKp,
                        applyKi,
                        applyKd,
                        applyKf,
                        applyFlag,
                        progress,
                        statusMessage);

            case KP_DROP_TO_LOW:
                return new Output(
                        state,
                        CommandMode.CLOSED_LOOP_VELOCITY,
                        0.0,
                        effectiveLowTps,
                        applyKp,
                        applyKi,
                        applyKd,
                        applyKf,
                        applyFlag,
                        progress,
                        statusMessage);

            default:
                return makeStopOutput();
        }
    }

    private Output makeStopOutput() {
        boolean applyFlag = pendingPidfApply;
        pendingPidfApply = false;
        double progress = (state == State.COMPLETE) ? 100.0 : 0.0;
        return new Output(
                state,
                CommandMode.STOP,
                0.0,
                0.0,
                candidateKp,
                candidateKi,
                candidateKd,
                candidateKf,
                applyFlag,
                progress,
                statusMessage);
    }

    private double computeProgressPct(double nowSec) {
        double elapsed = Math.max(0.0, nowSec - stateStartSec);
        switch (state) {
            case IDLE:
                return 0.0;
            case SANITY_CHECK:
                return 10.0 * clamp(elapsed / 1.10, 0.0, 1.0);
            case OPEN_LOOP_LOW:
                return 10.0 + 15.0 * clamp(elapsed / config.settleSec, 0.0, 1.0);
            case OPEN_LOOP_HIGH:
                return 25.0 + 20.0 * clamp(elapsed / (config.settleSec + 0.5), 0.0, 1.0);
            case KF_TRIM:
                return 45.0 + 15.0 * clamp(elapsed / KF_TRIM_MAX_SEC, 0.0, 1.0);
            case KP_DROP_TO_LOW:
            case KP_STEP_HIGH: {
                double spanPerTrial = 40.0 / Math.max(1, config.maxKpTrials);
                double base = 60.0 + trialIndex * spanPerTrial;
                double sub = (state == State.KP_DROP_TO_LOW)
                        ? 0.35 * clamp(elapsed / KP_DROP_TIMEOUT_SEC, 0.0, 1.0)
                        : 0.35 + 0.65 * clamp(elapsed / KP_STEP_DURATION_SEC, 0.0, 1.0);
                return base + spanPerTrial * sub;
            }
            case COMPLETE:
                return 100.0;
            default:
                return 0.0;
        }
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

    private static final class SampleSeries {
        private double[] times = new double[256];
        private double[] vels = new double[256];
        private double[] leftVels = new double[256];
        private double[] rightVels = new double[256];
        private int count = 0;

        void clear() {
            count = 0;
        }

        void add(double t, double avgVel, double lVel, double rVel) {
            if (count >= times.length) {
                int newCap = times.length * 2;
                times = Arrays.copyOf(times, newCap);
                vels = Arrays.copyOf(vels, newCap);
                leftVels = Arrays.copyOf(leftVels, newCap);
                rightVels = Arrays.copyOf(rightVels, newCap);
            }
            times[count] = t;
            vels[count] = avgVel;
            leftVels[count] = lVel;
            rightVels[count] = rVel;
            count++;
        }

        boolean isTailSettled(double currentTime, double windowSec, double minBand, double relBand) {
            double cutoff = currentTime - windowSec;
            double sum = 0.0;
            double minV = Double.POSITIVE_INFINITY;
            double maxV = Double.NEGATIVE_INFINITY;
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoff) {
                    break;
                }
                double v = vels[i];
                sum += v;
                if (v < minV) {
                    minV = v;
                }
                if (v > maxV) {
                    maxV = v;
                }
                n++;
            }
            if (n < 4) {
                return false;
            }
            double mean = sum / n;
            double tol = Math.max(minBand, relBand * Math.abs(mean));
            return (maxV - mean) <= tol && (mean - minV) <= tol;
        }

        boolean isTailStdDevBelow(double currentTime, double windowSec, double maxStdDev) {
            double cutoff = currentTime - windowSec;
            int tailCount = countSince(cutoff);
            if (tailCount < 4) {
                return false;
            }
            return stdDevSince(cutoff) <= maxStdDev;
        }

        double tailMean(double currentTime, double windowSec) {
            return meanSince(currentTime - windowSec);
        }

        double tailLeftMean(double currentTime, double windowSec) {
            double cutoff = currentTime - windowSec;
            double sum = 0.0;
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoff) {
                    break;
                }
                sum += leftVels[i];
                n++;
            }
            return (n > 0) ? (sum / n) : (count > 0 ? leftVels[count - 1] : 0.0);
        }

        double tailRightMean(double currentTime, double windowSec) {
            double cutoff = currentTime - windowSec;
            double sum = 0.0;
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoff) {
                    break;
                }
                sum += rightVels[i];
                n++;
            }
            return (n > 0) ? (sum / n) : (count > 0 ? rightVels[count - 1] : 0.0);
        }

        double findFirstCrossingTime(double threshold, double fallbackTime) {
            for (int i = 0; i < count; i++) {
                if (vels[i] >= threshold) {
                    if (i > 0 && vels[i] > vels[i - 1]) {
                        double frac = (threshold - vels[i - 1]) / (vels[i] - vels[i - 1]);
                        frac = Math.max(0.0, Math.min(1.0, frac));
                        return times[i - 1] + frac * (times[i] - times[i - 1]);
                    }
                    return times[i];
                }
            }
            return fallbackTime;
        }

        double maxVel() {
            double m = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < count; i++) {
                if (vels[i] > m) {
                    m = vels[i];
                }
            }
            return (count > 0) ? m : 0.0;
        }

        int countErrorSignCrossingsAfter(double activationVel, double targetVel, double deadbandTps) {
            boolean active = false;
            int lastSign = 0;
            int crossings = 0;
            for (int i = 0; i < count; i++) {
                if (!active) {
                    if (vels[i] >= activationVel) {
                        active = true;
                    } else {
                        continue;
                    }
                }
                double err = targetVel - vels[i];
                if (Math.abs(err) <= deadbandTps) {
                    continue;
                }
                int sign = (err > 0.0) ? 1 : -1;
                if (lastSign != 0 && sign != lastSign) {
                    crossings++;
                }
                lastSign = sign;
            }
            return crossings;
        }

        int countSince(double cutoffTime) {
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoffTime) {
                    break;
                }
                n++;
            }
            return n;
        }

        double meanSince(double cutoffTime) {
            double sum = 0.0;
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoffTime) {
                    break;
                }
                sum += vels[i];
                n++;
            }
            return (n > 0) ? (sum / n) : (count > 0 ? vels[count - 1] : 0.0);
        }

        double stdDevSince(double cutoffTime) {
            double mean = meanSince(cutoffTime);
            double sqSum = 0.0;
            int n = 0;
            for (int i = count - 1; i >= 0; i--) {
                if (times[i] < cutoffTime) {
                    break;
                }
                double diff = vels[i] - mean;
                sqSum += diff * diff;
                n++;
            }
            return (n > 0) ? Math.sqrt(sqSum / n) : 0.0;
        }
    }
}
