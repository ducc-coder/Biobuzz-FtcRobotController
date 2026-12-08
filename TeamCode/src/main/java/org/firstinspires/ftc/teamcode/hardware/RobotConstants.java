package org.firstinspires.ftc.teamcode.hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

/**
 * Centralized, live-tunable robot configuration constants for the BioBuzz FTC robot.
 *
 * <p>Annotated with FTControl Panels {@link Configurable} so every field can be edited in real time
 * from the browser dashboard without recompiling. Because Panels Configurables reflects over
 * {@code public static} non-{@code final} primitive and {@link String} fields, all constants in
 * this class intentionally remain mutable primitives or {@link String}s ordered via {@link Sorter}.
 *
 * <p>Physical port names, actuator directions, mechanical gear ratios, sensor voltages, and camera
 * mounting measurements are marked with {@code // CUSTOMIZE:} so teams adapting this codebase can
 * immediately locate every value that must match their physical robot wiring and geometry.
 */
@Configurable
public class RobotConstants {

    // =========================================================================
    // Alliance / General
    // =========================================================================

    /**
     * Active alliance selection ({@code true} for Red alliance, {@code false} for Blue alliance).
     * // CUSTOMIZE: Toggle on the Panels dashboard before a match if not overridden by an OpMode.
     */
    @Sorter(sort = 0)
    public static boolean IS_RED_ALLIANCE = true;

    // =========================================================================
    // Drive Tuning
    // =========================================================================

    /**
     * Joystick axis deadband applied to translation and rotation inputs in TeleOp.
     */
    @Sorter(sort = 1)
    public static double DRIVE_DEADBAND = 0.05;

    /**
     * Full-speed TeleOp translation multiplier (further scaled by {@code PanelsSettings.DRIVE_SPEED_SCALE}).
     */
    @Sorter(sort = 2)
    public static double DRIVE_NORMAL_SCALE = 1.0;

    /**
     * Precision slow-mode TeleOp translation multiplier when the driver holds the slow-mode trigger/bumper.
     */
    @Sorter(sort = 3)
    public static double DRIVE_SLOW_SCALE = 0.35;

    /**
     * Rotational sensitivity multiplier applied to manual yaw stick input.
     */
    @Sorter(sort = 4)
    public static double DRIVE_TURN_SCALE = 0.85;

    // =========================================================================
    // Intake (1 REV Motor)
    // =========================================================================

    /**
     * HardwareMap name of the intake DC motor on the Control/Expansion Hub.
     * // CUSTOMIZE: Match the exact motor name in your Driver Station Robot Configuration.
     */
    @Sorter(sort = 5)
    public static String INTAKE_MOTOR_NAME = "intake_motor";

    /**
     * Motor direction inversion flag for the intake motor.
     * // CUSTOMIZE: Flip to true if positive power ejects game elements instead of intaking them.
     */
    @Sorter(sort = 6)
    public static boolean INTAKE_MOTOR_REVERSED = false;

    /**
     * Duty-cycle power [-1.0, 1.0] applied to pull game elements into the intake.
     */
    @Sorter(sort = 7)
    public static double INTAKE_IN_POWER = 1.0;

    /**
     * Duty-cycle power [-1.0, 1.0] applied to eject or clear jammed game elements from the intake.
     */
    @Sorter(sort = 8)
    public static double INTAKE_OUT_POWER = -0.8;

    // =========================================================================
    // Transfer (1 REV Motor + 1 Continuous Axon Mini CRServo)
    // =========================================================================

    /**
     * HardwareMap name of the transfer stage DC motor.
     * // CUSTOMIZE: Match the exact transfer motor name in your Driver Station Robot Configuration.
     */
    @Sorter(sort = 9)
    public static String TRANSFER_MOTOR_NAME = "transfer_motor";

    /**
     * Motor direction inversion flag for the transfer DC motor.
     * // CUSTOMIZE: Flip to true if positive transfer motor power pushes elements backward toward intake.
     */
    @Sorter(sort = 10)
    public static boolean TRANSFER_MOTOR_REVERSED = false;

    /**
     * HardwareMap name of the continuous-rotation Axon Mini feeder servo in the transfer path.
     * // CUSTOMIZE: Match the exact CRServo name in your Driver Station Robot Configuration.
     */
    @Sorter(sort = 11)
    public static String TRANSFER_SERVO_NAME = "transfer_servo";

    /**
     * Direction inversion flag for the transfer Axon Mini CRServo.
     * // CUSTOMIZE: Flip to true if positive CRServo power spins opposite to the feed direction.
     */
    @Sorter(sort = 12)
    public static boolean TRANSFER_SERVO_REVERSED = false;

    /**
     * Transfer motor power [-1.0, 1.0] when feeding game elements upward into the flywheel launcher.
     */
    @Sorter(sort = 13)
    public static double TRANSFER_FEED_MOTOR_POWER = 1.0;

    /**
     * Transfer CRServo power [-1.0, 1.0] when feeding game elements upward into the flywheel launcher.
     */
    @Sorter(sort = 14)
    public static double TRANSFER_FEED_SERVO_POWER = 1.0;

    /**
     * Transfer motor power [-1.0, 1.0] when reversing to clear jams or back-off elements.
     */
    @Sorter(sort = 15)
    public static double TRANSFER_REVERSE_MOTOR_POWER = -0.7;

    /**
     * Transfer CRServo power [-1.0, 1.0] when reversing to clear jams or back-off elements.
     */
    @Sorter(sort = 16)
    public static double TRANSFER_REVERSE_SERVO_POWER = -0.7;

    // =========================================================================
    // Flywheel (2 REV DcMotorEx Motors)
    // =========================================================================

    /**
     * HardwareMap name of the left flywheel {@code DcMotorEx}.
     * // CUSTOMIZE: Match the left flywheel motor port name in your Robot Configuration (ensure encoder wire is connected if using velocity PID).
     */
    @Sorter(sort = 17)
    public static String FLYWHEEL_LEFT_MOTOR_NAME = "flywheel_left";

    /**
     * HardwareMap name of the right flywheel {@code DcMotorEx}.
     * // CUSTOMIZE: Match the right flywheel motor port name in your Robot Configuration (ensure encoder wire is connected if using velocity PID).
     */
    @Sorter(sort = 18)
    public static String FLYWHEEL_RIGHT_MOTOR_NAME = "flywheel_right";

    /**
     * Direction inversion flag for the left flywheel motor.
     * // CUSTOMIZE: Set so positive velocity/power launches elements forward out of the shooter.
     */
    @Sorter(sort = 19)
    public static boolean FLYWHEEL_LEFT_REVERSED = false;

    /**
     * Direction inversion flag for the right flywheel motor (typically opposite to left on dual-wheel shooters).
     * // CUSTOMIZE: Verify both flywheel motors spin in the launch direction and do not fight each other!
     */
    @Sorter(sort = 20)
    public static boolean FLYWHEEL_RIGHT_REVERSED = true;

    /**
     * Enables closed-loop {@code RUN_USING_ENCODER} velocity PIDF control on both flywheel motors;
     * set to {@code false} to fall back to open-loop duty-cycle power if encoder cables are absent.
     * // CUSTOMIZE: Disable only if flywheel encoder wires are not plugged in.
     */
    @Sorter(sort = 21)
    public static boolean FLYWHEEL_USE_VELOCITY_PID = true;

    /**
     * Standard scoring flywheel velocity setpoint in encoder ticks per second.
     * // CUSTOMIZE: Tune for your flywheel wheel diameter, gearing, and standard scoring range.
     */
    @Sorter(sort = 22)
    public static double FLYWHEEL_TARGET_TICKS_PER_SEC = 1600.0;

    /**
     * Pre-spin idle velocity setpoint in encoder ticks per second to reduce spin-up latency between shots.
     * // CUSTOMIZE: Adjust warm-idle speed to balance recovery time against battery draw.
     */
    @Sorter(sort = 23)
    public static double FLYWHEEL_IDLE_TICKS_PER_SEC = 600.0;

    /**
     * Long-range scoring flywheel velocity setpoint in encoder ticks per second.
     * // CUSTOMIZE: Tune for far-zone shots on your launcher geometry.
     */
    @Sorter(sort = 24)
    public static double FLYWHEEL_FAR_TICKS_PER_SEC = 2000.0;

    /**
     * Allowable velocity error (+/- ticks/sec) within which the flywheel is considered at-speed and ready to fire.
     */
    @Sorter(sort = 25)
    public static double FLYWHEEL_VELOCITY_TOLERANCE = 75.0;

    /**
     * Fallback open-loop motor power [0.0, 1.0] used when {@link #FLYWHEEL_USE_VELOCITY_PID} is {@code false}.
     */
    @Sorter(sort = 26)
    public static double FLYWHEEL_OPEN_LOOP_POWER = 0.85;

    /**
     * Velocity PIDF proportional gain {@code kP} applied to {@code DcMotorEx.setVelocityPIDFCoefficients}.
     * // CUSTOMIZE: Tune using Panels graph so flywheel recovers cleanly after each shot without oscillating.
     */
    @Sorter(sort = 27)
    public static double FLYWHEEL_KP = 12.0;

    /**
     * Velocity PIDF integral gain {@code kI} (normally kept at {@code 0.0} when feedforward {@code kF} is tuned).
     * // CUSTOMIZE: Keep near 0.0 to avoid integral windup overshoot after firing.
     */
    @Sorter(sort = 28)
    public static double FLYWHEEL_KI = 0.0;

    /**
     * Velocity PIDF derivative gain {@code kD}.
     * // CUSTOMIZE: Add small damping only if high kP introduces velocity ringing.
     */
    @Sorter(sort = 29)
    public static double FLYWHEEL_KD = 0.0;

    /**
     * Velocity PIDF feedforward gain {@code kF} ({@code ~32767 / maxAchievableTicksPerSec}).
     * // CUSTOMIZE: Measure max free-speed ticks/sec at 12V and set kF = 32767.0 / maxTicksPerSec.
     */
    @Sorter(sort = 30)
    public static double FLYWHEEL_KF = 13.5;

    // =========================================================================
    // Turret (2 Continuous Axon Max CRServos on 70T -> 110T Gear + 1 AnalogInput)
    // =========================================================================

    /**
     * HardwareMap name of the left continuous-rotation Axon Max turret servo.
     * // CUSTOMIZE: Match the left turret CRServo port name in your Robot Configuration.
     */
    @Sorter(sort = 31)
    public static String TURRET_LEFT_SERVO_NAME = "turret_left";

    /**
     * HardwareMap name of the right continuous-rotation Axon Max turret servo.
     * // CUSTOMIZE: Match the right turret CRServo port name in your Robot Configuration.
     */
    @Sorter(sort = 32)
    public static String TURRET_RIGHT_SERVO_NAME = "turret_right";

    /**
     * Direction inversion flag for the left turret CRServo.
     * // CUSTOMIZE: Both turret CRServos share the 70T->110T ring gear; verify both drive the turret CCW for positive power and NEVER oppose each other!
     */
    @Sorter(sort = 33)
    public static boolean TURRET_LEFT_REVERSED = false;

    /**
     * Direction inversion flag for the right turret CRServo.
     * // CUSTOMIZE: Both turret CRServos must co-rotate so positive command rotates the turret in the same (+CCW) direction!
     */
    @Sorter(sort = 34)
    public static boolean TURRET_RIGHT_REVERSED = false;

    /**
     * HardwareMap name of the 0-3.3V {@code AnalogInput} absolute encoder wire from one Axon Max servo.
     * // CUSTOMIZE: Match the Analog Input device name configured on your Control/Expansion Hub analog port.
     */
    @Sorter(sort = 35)
    public static String TURRET_ANALOG_NAME = "turret_analog";

    /**
     * Enables closed-loop turret angle tracking using the Axon Max analog absolute output wire;
     * set to {@code false} for open-loop manual/vision rate control if the analog wire is unplugged.
     * // CUSTOMIZE: Set false if testing without the Axon Max analog feedback wire connected.
     */
    @Sorter(sort = 36)
    public static boolean TURRET_USE_ANALOG_FEEDBACK = true;

    /**
     * Minimum analog output voltage (volts) corresponding to 0 radians at the Axon Max servo shaft.
     * // CUSTOMIZE: Measure minimum analog voltage across full servo rotation on your hub (nominally 0.0V).
     */
    @Sorter(sort = 37)
    public static double TURRET_ANALOG_MIN_VOLTAGE = 0.0;

    /**
     * Maximum analog output voltage (volts) corresponding to {@code 2*pi} radians at the Axon Max servo shaft.
     * // CUSTOMIZE: Measure maximum analog voltage just before the 360-degree wrap seam (nominally 3.3V on REV Hub).
     */
    @Sorter(sort = 38)
    public static double TURRET_ANALOG_MAX_VOLTAGE = 3.3;

    /**
     * Analog voltage reading when the turret is pointing straight forward (0.0 rad robot-relative) at boot.
     * // CUSTOMIZE: Point the turret dead-ahead before init, read the raw analog voltage in telemetry, and enter it here.
     */
    @Sorter(sort = 39)
    public static double TURRET_ZERO_VOLTAGE = 1.65;

    /**
     * Inverts unpacked servo-shaft angle deltas relative to turret rotation angle.
     * // CUSTOMIZE: An external 70T spur gear driving a 110T external turret ring gear reverses rotational direction (+CW servo shaft -> +CCW turret or vice-versa); flip if measured turret angle moves opposite to physical CCW rotation.
     */
    @Sorter(sort = 40)
    public static boolean TURRET_ANALOG_INVERTED = true;

    /**
     * Tooth count on the driving pinion gear mounted to the Axon Max servo shaft (70T).
     * // CUSTOMIZE: Change if you swap the servo drive gear tooth count.
     */
    @Sorter(sort = 41)
    public static double TURRET_DRIVE_GEAR_TEETH = 70.0;

    /**
     * Tooth count on the driven turret ring gear (110T). Because the analog sensor measures the 70T
     * servo shaft rather than the 110T turret directly, continuous multi-turn unwrapping scales shaft
     * deltas by {@code TURRET_DRIVE_GEAR_TEETH / TURRET_DRIVEN_GEAR_TEETH} (70/110) before wrapping
     * turret heading to {@code (-pi, pi]}.
     * // CUSTOMIZE: Change if you swap the driven turret gear tooth count.
     */
    @Sorter(sort = 42)
    public static double TURRET_DRIVEN_GEAR_TEETH = 110.0;

    /**
     * Proportional gain {@code kP} (power per radian of wrapped shortest-path turret angle error).
     * // CUSTOMIZE: Tune for crisp turret snap without overshoot.
     */
    @Sorter(sort = 43)
    public static double TURRET_KP = 0.9;

    /**
     * Derivative gain {@code kD} (damping power per rad/s of turret angular velocity).
     * // CUSTOMIZE: Increase slightly if turret oscillates around target setpoint.
     */
    @Sorter(sort = 44)
    public static double TURRET_KD = 0.04;

    /**
     * Static friction feedforward {@code kS} added in the direction of motion outside the angle tolerance band.
     * // CUSTOMIZE: Set to the minimum CRServo power that just overcomes turret bearing/gear stiction.
     */
    @Sorter(sort = 45)
    public static double TURRET_KS = 0.03;

    /**
     * Maximum absolute CRServo power [0.0, 1.0] permitted during closed-loop turret positioning.
     */
    @Sorter(sort = 46)
    public static double TURRET_MAX_POWER = 0.85;

    /**
     * Power multiplier [0.0, 1.0] applied to manual operator turret stick commands.
     */
    @Sorter(sort = 47)
    public static double TURRET_MANUAL_SCALE = 0.6;

    /**
     * Angular on-target tolerance in radians (~2.0 degrees at 0.035 rad).
     */
    @Sorter(sort = 48)
    public static double TURRET_TOLERANCE_RAD = 0.035;

    /**
     * Proportional vision-tracking gain (CRServo power or rad offset per degree of Limelight {@code tx}).
     * // CUSTOMIZE: Tune so Limelight visual servoing locks onto targets smoothly without hunting.
     */
    @Sorter(sort = 49)
    public static double TURRET_VISION_KP = 0.025;

    /**
     * Dead-zone / spike-rejection threshold in servo-shaft radians used to ignore transient intermediate
     * analog ADC samples when the Axon Max potentiometer crosses its 3.3V -> 0.0V wraparound seam.
     * // CUSTOMIZE: Adjust if high-speed turret rotation triggers false seam-glitch rejection.
     */
    @Sorter(sort = 50)
    public static double TURRET_SEAM_JUMP_GUARD_RAD = 0.35;

    // =========================================================================
    // Limelight 3A + Hive Vision (hivevision.dev)
    // =========================================================================

    /**
     * HardwareMap name of the Limelight 3A USB Ethernet device.
     * // CUSTOMIZE: Match the exact Limelight 3A name in your Driver Station Robot Configuration.
     */
    @Sorter(sort = 51)
    public static String LIMELIGHT_NAME = "limelight";

    /**
     * Polling frequency in Hz passed to {@code Limelight3A.setPollRateHz}.
     */
    @Sorter(sort = 52)
    public static int LIMELIGHT_POLL_RATE_HZ = 100;

    /**
     * Limelight pipeline index configured with the Hive Vision ({@code hivevision.dev}) BioBuzz
     * neural detector model (Pollen and Nectar game elements).
     * // CUSTOMIZE: Match the pipeline slot number where you uploaded the Hive Vision detector on the Limelight web UI.
     */
    @Sorter(sort = 53)
    public static int LIMELIGHT_DETECTOR_PIPELINE = 0;

    /**
     * Limelight pipeline index configured for BioBuzz field/hive AprilTag 3D localization and tracking.
     * // CUSTOMIZE: Match the pipeline slot number configured for AprilTags on the Limelight web UI.
     */
    @Sorter(sort = 54)
    public static int LIMELIGHT_APRILTAG_PIPELINE = 1;

    /**
     * Minimum neural-detector confidence score [0.0, 1.0] required to accept a Hive Vision detection.
     */
    @Sorter(sort = 55)
    public static double HIVE_VISION_MIN_CONFIDENCE = 0.35;

    /**
     * Height of the Limelight 3A lens center above the field floor in inches.
     * // CUSTOMIZE: Measure vertical distance from tile surface to the center of the Limelight camera lens.
     */
    @Sorter(sort = 56)
    public static double LIMELIGHT_MOUNT_HEIGHT_IN = 9.0;

    /**
     * Mounting pitch angle of the Limelight 3A in degrees (positive = tilted downward toward the floor
     * for game-piece trigonometry, or sign convention matched by {@code HiveVisionSubsystem}; adjust to
     * match physical tilt angle from horizontal).
     * // CUSTOMIZE: Measure the physical camera tilt angle from horizontal in degrees with a digital angle gauge.
     */
    @Sorter(sort = 57)
    public static double LIMELIGHT_MOUNT_PITCH_DEG = 20.0;

    /**
     * Forward offset of the Limelight 3A lens relative to the robot center in inches (+forward).
     * // CUSTOMIZE: Measure forward distance from robot rotation center to camera lens.
     */
    @Sorter(sort = 58)
    public static double LIMELIGHT_FORWARD_OFFSET_IN = 6.0;

    /**
     * Lateral offset of the Limelight 3A lens relative to the robot centerline in inches (+left / -right).
     * // CUSTOMIZE: Measure lateral offset from robot centerline to camera lens.
     */
    @Sorter(sort = 59)
    public static double LIMELIGHT_LATERAL_OFFSET_IN = 0.0;

    /**
     * Center-height / radius in inches of a BioBuzz Pollen game element on the field tile.
     * // CUSTOMIZE: Adjust if empirical floor-plane range estimation shows a systematic distance offset on Pollen.
     */
    @Sorter(sort = 60)
    public static double POLLEN_RADIUS_IN = 1.4;

    /**
     * Center-height / radius in inches of a BioBuzz Nectar game element on the field tile.
     * // CUSTOMIZE: Adjust if empirical floor-plane range estimation shows a systematic distance offset on Nectar.
     */
    @Sorter(sort = 61)
    public static double NECTAR_RADIUS_IN = 1.8;

    /**
     * Proportional yaw gain (turn power per degree of horizontal target offset {@code tx}) during autonomous/assisted game-piece chase.
     */
    @Sorter(sort = 62)
    public static double AUTO_CHASE_TURN_KP = 0.025;

    /**
     * Proportional forward drive gain (forward power per inch of estimated target range) during autonomous/assisted chase.
     */
    @Sorter(sort = 63)
    public static double AUTO_CHASE_FORWARD_KP = 0.03;

    /**
     * Maximum forward drive power [0.0, 1.0] commanded while chasing a detected Pollen/Nectar element.
     */
    @Sorter(sort = 64)
    public static double AUTO_CHASE_MAX_FORWARD = 0.45;

    /**
     * Baseline 3D AprilTag pitch angle in degrees for an upright, undisturbed BioBuzz Hive goal.
     * // CUSTOMIZE: Record the reported AprilTag pitch of a level Hive goal from your camera mount.
     */
    @Sorter(sort = 65)
    public static double HIVE_BASELINE_PITCH_DEG = 0.0;

    /**
     * Tilt deviation threshold in degrees beyond {@link #HIVE_BASELINE_PITCH_DEG} (or roll) that classifies a Hive as tipped.
     */
    @Sorter(sort = 66)
    public static double HIVE_TIPPED_THRESHOLD_DEG = 12.0;

    /**
     * Maximum acceptable AprilTag roll angle in degrees before rejecting noisy or severely skewed tag pose estimates.
     */
    @Sorter(sort = 67)
    public static double HIVE_MAX_TAG_ROLL_DEG = 25.0;

    /**
     * Maximum valid AprilTag target range in inches beyond which detections are ignored as unreliable.
     */
    @Sorter(sort = 68)
    public static double HIVE_MAX_TARGET_RANGE_IN = 120.0;

    // =========================================================================
    // BIOBUZZ Hive Field Coordinates (Pedro Pathing 144" x 144" frame)
    // Red Alliance is on the left (x < 72"), Blue Alliance is on the right (x > 72").
    // Each alliance has two Hive Cells split across the y = 72" midline:
    //   - Top / Far half (robot y >= 72"): aims at *_TOP_* cell
    //   - Bottom / Audience half (robot y < 72"): aims at *_BOTTOM_* cell
    // =========================================================================

    /**
     * Red alliance TOP (y &gt; 72") Hive Cell X coordinate in inches.
     * // CUSTOMIZE: Hover over the top Red Hive Cell in the Panels Field widget to verify mouseX.
     */
    @Sorter(sort = 69)
    public static double RED_HIVE_TOP_X = 58.0;

    /**
     * Red alliance TOP (y &gt; 72") Hive Cell Y coordinate in inches.
     * // CUSTOMIZE: Hover over the top Red Hive Cell in the Panels Field widget to verify mouseY.
     */
    @Sorter(sort = 70)
    public static double RED_HIVE_TOP_Y = 86.0;

    /**
     * Red alliance BOTTOM (y &lt; 72") Hive Cell X coordinate in inches.
     * // CUSTOMIZE: Hover over the bottom Red Hive Cell in the Panels Field widget to verify mouseX.
     */
    @Sorter(sort = 71)
    public static double RED_HIVE_BOTTOM_X = 58.0;

    /**
     * Red alliance BOTTOM (y &lt; 72") Hive Cell Y coordinate in inches.
     * // CUSTOMIZE: Hover over the bottom Red Hive Cell in the Panels Field widget to verify mouseY.
     */
    @Sorter(sort = 72)
    public static double RED_HIVE_BOTTOM_Y = 58.0;

    /**
     * Blue alliance TOP (y &gt; 72") Hive Cell X coordinate in inches.
     * // CUSTOMIZE: Hover over the top Blue Hive Cell in the Panels Field widget to verify mouseX.
     */
    @Sorter(sort = 73)
    public static double BLUE_HIVE_TOP_X = 86.0;

    /**
     * Blue alliance TOP (y &gt; 72") Hive Cell Y coordinate in inches.
     * // CUSTOMIZE: Hover over the top Blue Hive Cell in the Panels Field widget to verify mouseY.
     */
    @Sorter(sort = 74)
    public static double BLUE_HIVE_TOP_Y = 86.0;

    /**
     * Blue alliance BOTTOM (y &lt; 72") Hive Cell X coordinate in inches.
     * // CUSTOMIZE: Hover over the bottom Blue Hive Cell in the Panels Field widget to verify mouseX.
     */
    @Sorter(sort = 75)
    public static double BLUE_HIVE_BOTTOM_X = 86.0;

    /**
     * Blue alliance BOTTOM (y &lt; 72") Hive Cell Y coordinate in inches.
     * // CUSTOMIZE: Hover over the bottom Blue Hive Cell in the Panels Field widget to verify mouseY.
     */
    @Sorter(sort = 76)
    public static double BLUE_HIVE_BOTTOM_Y = 58.0;

    /**
     * Field Y midline (inches) dividing the Top and Bottom Hive Cells on the 144" x 144" BIOBUZZ field.
     */
    @Sorter(sort = 77)
    public static double HIVE_SPLIT_Y = 72.0;

    /**
     * Hysteresis band (inches) around {@link #HIVE_SPLIT_Y} so the turret does not rapidly flip
     * between Top and Bottom Hive Cells while driving directly along the field midline.
     */
    @Sorter(sort = 78)
    public static double HIVE_SIDE_HYSTERESIS_IN = 2.0;

    /**
     * When {@code true}, the turret automatically tracks the active alliance's nearest-side Hive Cell
     * using Pinpoint odometry immediately after {@code start()} in both TeleOp and Autonomous.
     */
    @Sorter(sort = 79)
    public static boolean TURRET_AUTO_TRACK_HIVE_ON_START = true;
}
