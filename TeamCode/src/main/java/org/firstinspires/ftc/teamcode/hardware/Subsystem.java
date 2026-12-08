package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.robot.Mechanism;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Common lifecycle contract for all robot mechanisms and sensors, extending NextFTC v2's
 * {@link Mechanism} interface.
 *
 * <p>Each {@code Subsystem} encapsulates a distinct physical unit of the robot (for example,
 * drivetrain, intake, transfer, flywheel, turret, or vision), supports NextFTC / Ivy command
 * factories ({@link #instant(Runnable)}, {@link #infinite(Runnable)}, {@link #getDefaultCommand()}),
 * and follows a deterministic four-phase OpMode lifecycle managed by {@link Robot} and
 * NextFTC's {@code NextOpMode}:
 *
 * <ol>
 *   <li><b>Initialization ({@link #init(HardwareMap)})</b>: Called during OpMode construction/init.
 *       Implementations must look up their devices from the {@link HardwareMap} inside a defensive
 *       {@code try/catch} block so missing bench-test hardware sets {@link #isHardwarePresent()} to
 *       {@code false} rather than crashing the OpMode with an uncaught exception.</li>
 *   <li><b>Periodic Update ({@link #periodic()})</b>: Called automatically once per active loop by
 *       NextFTC's {@code RobotHook} (and during {@code INIT} via {@code robot.update()}).
 *       Implementations read cached sensor inputs, compute closed-loop control outputs, and write
 *       actuator commands. When {@link #isHardwarePresent()} is {@code false}, {@code periodic()}
 *       must safely no-op.</li>
 *   <li><b>Telemetry Reporting ({@link #addTelemetry(Telemetry)})</b>: Called each loop before
 *       {@code telemetry.update()} to publish human-readable status, setpoints, and hardware health
 *       to the Driver Station and FTControl Panels dashboard.</li>
 *   <li><b>Safe Shutdown ({@link #stop()})</b>: Called during {@code NextOpMode.end()} /
 *       {@code OpMode.stop()} to command actuators to a safe zero-power state and persist any
 *       required state.</li>
 * </ol>
 */
public interface Subsystem extends Mechanism {

    /**
     * Resolves and configures physical hardware devices from the FTC {@link HardwareMap}.
     *
     * <p>Called once during OpMode initialization. Implementations should catch hardware lookup
     * failures so that bench testing without every mechanism attached degrades gracefully, setting
     * {@link #isHardwarePresent()} to {@code false}.
     *
     * @param hardwareMap active OpMode hardware map containing configured Expansion/Control Hub devices
     */
    void init(HardwareMap hardwareMap);

    /**
     * Executes recurring per-loop sensor reads, state-machine updates, and actuator writes.
     *
     * <p>Called once every OpMode loop cycle. Must safely no-op when {@link #isHardwarePresent()}
     * returns {@code false}.
     */
    @Override
    default void periodic() {
    }

    /**
     * Appends diagnostic and operational key-value lines for this subsystem to {@link Telemetry}.
     *
     * <p>Implementations should add lines without calling {@code telemetry.update()}, allowing the
     * owning OpMode or dashboard coordinator to flush all subsystem telemetry together once per loop.
     *
     * @param telemetry Driver Station or joined dashboard telemetry sink
     */
    default void addTelemetry(Telemetry telemetry) {
    }

    /**
     * Commands all actuators owned by this subsystem to a safe stopped state and releases resources.
     *
     * <p>Called when the OpMode stops. Must safely no-op when {@link #isHardwarePresent()} returns
     * {@code false}.
     */
    default void stop() {
    }

    /**
     * Indicates whether all required physical devices for this subsystem were found and initialized.
     *
     * @return {@code true} if hardware initialization succeeded and actuators/sensors are online;
     *         {@code false} if devices were absent and the subsystem is operating in safe no-op mode
     */
    boolean isHardwarePresent();
}
