# BioBuzz Robot Codebase Map & Developer Guide

This project uses **FTC SDK 12.0.0**, **NextFTC v2 (`0.4.0`)** (`NextRobot`, `Mechanism`, `NextOpMode`, `BulkReadHook`, `CommandGamepad`, WPILOG & AdvantageScope NT4), **Pedro Pathing 3.0** (Pinpoint + Foresight path following), **Ivy 1.1.1** (command-based scheduling), **FTControl Panels 1.0.20** (live web dashboard, Configurables, Graph, BIOBUZZ Field, and Limelight Proxy), and **Hive Vision v2.0.0 / Hive Tags** on a **Limelight 3A**.

---

## 1. Package & Class Map

All team code lives under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`:

```text
org.firstinspires.ftc.teamcode/
├── hardware/
│   ├── RobotConstants.java            # @Configurable live-tunable ports, directions, PIDF, turret & vision geometry
│   ├── Subsystem.java                 # Shared lifecycle interface extending NextFTC Mechanism (instant/infinite/periodic)
│   └── Robot.java                     # NextFTC NextRobot container owning all 6 mechanisms, PanelsDashboard & NT4/WPILOG
│
├── subsystems/
│   ├── DriveSubsystem.java            # Mecanum drivetrain + Pinpoint localization via Pedro 3.0 Follower
│   ├── IntakeSubsystem.java           # Single REV DcMotorEx front intake + live current draw monitoring
│   ├── TransferSubsystem.java         # REV DcMotorEx (BRAKE) + continuous Axon Mini CRServo indexer/feeder
│   ├── FlywheelSubsystem.java         # Dual REV DcMotorEx shooter (FLOAT) with velocity PIDF + open-loop fallback
│   └── TurretSubsystem.java           # Dual Axon Max CRServos (70T->110T) + analog unwrap, shortest-arc PD+kS, vision aim
│
├── vision/
│   ├── HivePieceType.java             # Enum mapping Hive Vision v2.0.0 classes (yellow_pollen, red_nectar, blue_nectar)
│   ├── HiveDetection.java             # Immutable piece detection + floor-plane distance trig + toFieldPosition(Pose)
│   ├── LimelightHiveVisionSubsystem.java  # Limelight 3A manager switching Slot 0 (Neural) <-> Slot 1 (AprilTag)
│   └── hivetags/
│       └── HiveTagRules.java          # BIOBUZZ tag36h11 IDs 30–45 alliance filtering, 3D pose & tip-over checks
│
├── commands/
│   └── ScoringCommands.java           # Static Ivy 1.1.1 CommandBuilder factories (spinUp, intake, feed, aim, shootWhenReady)
│
├── autos/
│   ├── BaseAutoOpMode.java            # Abstract NextOpMode + BulkReadHook base handling init, preview, Hive tracking & carry-over
│   ├── RedAuto.java                   # @NextAutonomous "Red Auto (BIOBUZZ)" (preselects Main TeleOp)
│   ├── BlueAuto.java                  # @NextAutonomous "Blue Auto (BIOBUZZ)" mirrored via PoseFactory.mapX / mapHeading
│   └── autoTest.java                  # Minimal Pedro path-following sandbox test OpMode
│
├── teleop/
│   ├── MainTeleOp.java                # @NextTeleop "Main TeleOp" (NextOpMode + BulkReadHook + CommandGamepad triggers)
│   ├── MechanismTestOpMode.java       # @NextTeleop "Mechanism Hardware Test" 7-mode isolated hardware bring-up & calibration
│   ├── AutoPidTunerOpMode.java        # @NextTeleop "Auto PIDF Tuner" automated Flywheel PIDF & Turret PD+kS tuner
│   ├── manualOpMode.java              # Minimal drivetrain-only manual TeleOp
│   ├── PanelsLocalizationTest.java    # Pinpoint localization & Panels Field verification OpMode
│   └── PanelsCameraStreamOpMode.java  # Optional USB webcam stream to FTControl Panels
│
├── tuning/
│   ├── AutoPidTunerSettings.java      # @Configurable Panels safety caps, step/relay settings for AutoPidTunerOpMode
│   ├── FlywheelAutoTuner.java         # Automated sanity check, V_max/kF ID, kF trim & kP step optimizer
│   └── TurretAutoTuner.java           # Automated polarity/kS ramp, bounded relay oscillation & verification step tuner
│
├── panels/
│   ├── PanelsDashboard.java           # Unified JoinedTelemetry, LoopTimer, RGBIndicator lights, Field & virtual gamepads
│   ├── PanelsFieldDrawer.java         # Draws BIOBUZZ 144"x144" field, robot footprint, planned path, trail & velocity
│   ├── PanelsPoseStore.java           # Static pose bridge carrying Autonomous ending Pose into Main TeleOp
│   ├── PanelsSettings.java            # @Configurable robot dimensions, field trail toggles & fallback TeleOp start pose
│   └── PanelsCameraHelper.java        # Helper for streaming USB webcams to Panels
│
└── pedro/
    ├── Constants.java                 # Pedro 3.0 MecanumConfig, PinpointConfig, ForesightConfig & Follower factory
    ├── Tuning.java                    # Pedro 3.0 tuning OpMode entrypoint
    └── procedures/                    # Built-in Pedro 3.0 Mecanum, Pinpoint & Foresight tuning procedures
```

### How NextFTC v2 (`NextOpMode` + `Robot`) Runs Every Loop
All competition and test OpModes extend `NextOpMode` with `BulkReadHook.INSTANCE` (enabling `LynxModule.BulkCachingMode.MANUAL` for one USB round-trip per hub per loop):
1. **During `INIT` (`disabledPeriodic()`)**: calls `robot.update()` to keep Pinpoint localization, Limelight, and the Panels BIOBUZZ Field preview live.
2. **During Active Play (`periodic()`)**: NextFTC automatically runs `opMode.periodic()`, clears hub bulk caches (`BulkReadHook`), runs `Robot.periodic()` (flushing Panels Dashboard + logging NextFTC WPILOG/NT4 telemetry), ticks `periodic()` on all 6 mechanisms in deterministic order (`drive` → `vision` → `intake` → `transfer` → `flywheel` → `turret`), polls `CommandGamepad` triggers, and executes Ivy's `Scheduler.execute()`.
3. **On `STOP` (`end()`)**: calls `robot.stop()` (saving ending pose for Auto → TeleOp carry-over) while NextFTC automatically resets triggers and `Scheduler`.

---

## 2. `Main TeleOp` Control Map

OpMode: **`Main TeleOp`** (`teleop/MainTeleOp.java`, group `Competition`).
Supports both physical Driver Station gamepads **and** FTControl Panels virtual gamepads simultaneously.

### During `INIT` (`init_loop()`)
| Driver | Input | Action |
|---|---|---|
| Driver 1 | `D-Pad Up` | Set alliance to **RED** (`RobotConstants.IS_RED_ALLIANCE = true`) |
| Driver 1 | `D-Pad Down` | Set alliance to **BLUE** (`RobotConstants.IS_RED_ALLIANCE = false`) |

### Driver 1 — Chassis, Intake & Hive Vision Ball Auto-Chase
| Input | Action |
|---|---|
| `Left Stick Y / X` | Drive Forward/Back & Strafe |
| `Right Stick X` | Rotate (Yaw) |
| `Left Trigger` (> 0.3, hold) | Precision Slow Mode (`DRIVE_SLOW_SCALE`) |
| `Right Bumper` (hold) | **Hive Vision Ball Auto-Chase** (Pipeline 0) + Intake In (falls back to normal drive if no piece is seen) |
| `Right Trigger` (> 0.3, hold) | Intake In (`intake.intake()`) |
| `Left Bumper` (hold) | Outtake / Unjam (`intake.outtake()`) |
| `Y` (press) | Toggle Field-Centric ↔ Robot-Centric drive |
| `Options` or `A` (press) | Reset robot heading to `0 rad` |
| `Back` (press) | Clear FTControl Panels field trail |

### Driver 2 — Flywheel, Transfer, Infinite Turret & Hive Auto-Aim
> **Automatic Two-Sided Odometry Hive Tracking:** Immediately after pressing **PLAY (`start()`)** in both TeleOp and Autonomous, the turret continuously aims at the active alliance's Hive Cell on the robot's current half of the field (`*_TOP_*` when `y ≥ HIVE_SPLIT_Y`, `*_BOTTOM_*` when `y < HIVE_SPLIT_Y`, with `HIVE_SIDE_HYSTERESIS_IN = 2.0"` hysteresis) using Pinpoint odometry (`TURRET_AUTO_TRACK_HIVE_ON_START = true`). Look for `Target Hive` (`RED TOP` / `RED BOTTOM` / `BLUE TOP` / `BLUE BOTTOM`) in telemetry.

| Input | Action |
|---|---|
| `Y` (press) | Toggle Flywheel Normal Speed (`FLYWHEEL_TARGET_TICKS_PER_SEC`) ↔ Off |
| `X` (press) | Toggle Flywheel Far-Shot Speed (`FLYWHEEL_FAR_TICKS_PER_SEC`) ↔ Off |
| `Right Trigger` (> 0.3, hold) | **Smart Shoot** — auto-spins flywheel if off and feeds transfer once `isAtTargetVelocity()` |
| `Right Bumper` (hold) | **Manual Transfer Feed Override** (feeds regardless of flywheel speed) |
| `Left Bumper` (hold) | **Reverse Transfer** (clears jams) |
| `Right Stick X` (\|x\| > 0.08) | **Manual Turret Override** (infinite 360°; resumes Hive tracking when released if enabled) |
| `Left Trigger` (> 0.3, hold) | **Limelight Hive Tags Auto-Aim** (Pipeline 1; falls back to odometry Hive tracking if no tag is visible) |
| `Back` (press) | Toggle continuous **Odometry Hive Tracking** ON ↔ OFF |
| `D-Pad Up` (press) | Snap Turret to `0 rad` (Forward) via shortest arc *(pauses Hive tracking)* |
| `D-Pad Left` (press) | Snap Turret to `+π/2 rad` (Left) via shortest arc *(pauses Hive tracking)* |
| `D-Pad Right` (press) | Snap Turret to `-π/2 rad` (Right) via shortest arc *(pauses Hive tracking)* |
| `D-Pad Down` (press) | Snap Turret to `π rad` (Backward) via shortest arc *(pauses Hive tracking)* |
| `A` (press) | Zero Turret Angle Here (`turret.zeroHere()`) |
| `B` (press) | **Emergency Stop All Mechanisms** (`robot.stopAllMechanisms()` & pauses Hive tracking) |

---

## 3. Adding a New Subsystem or Ivy Command in 3 Steps

### Adding a New Subsystem
1. **Create the class** in `subsystems/` implementing `hardware.Subsystem` (which extends NextFTC's `Mechanism`, providing `instant(...)`, `infinite(...)`, `periodic`, `addTelemetry`, `stop`, and `isHardwarePresent`).
   - Put all hardware names and tunable numbers as `public static` fields in `RobotConstants.java` so they appear in Panels Configurables automatically.
   - Wrap every `hardwareMap.get(...)` call in `try/catch` so missing hardware degrades gracefully instead of crashing.
2. **Register it in `Robot.java`**:
   - Add a `public final MySubsystem mySub = new MySubsystem();` field and include `mySub` in `Robot`'s `mechanisms` set (`getMechanisms()`) so NextFTC's `RobotHook` ticks `mySub.periodic()` automatically.
   - Call `mySub.init(hardwareMap)` in `initMechanismsAndVision(...)`, `mySub.addTelemetry(joinedTelemetry)` in `publishDashboardAndNextTelemetry(boolean)`, and `mySub.stop()` in `stopAllMechanisms()`.
3. **Add a test mode** in `teleop/MechanismTestOpMode.java` so students can verify wiring and directions in isolation before binding it in `MainTeleOp.java`.

### Adding a New Ivy Command
1. **Add a static factory method** to `commands/ScoringCommands.java` returning `CommandBuilder` (which implements `com.pedropathing.ivy.Command`), or call `mechanism.instant(...)` / `mechanism.infinite(...)` directly on any subsystem.
2. **Declare subsystem requirements** with `.requiring(robot.mySub)` so Ivy's `Scheduler` prevents two commands from fighting over the same mechanism:
   ```java
   public static CommandBuilder runMyAction(Robot robot, double seconds) {
       final long durationNs = (long) (seconds * 1_000_000_000.0);
       final long[] startNs = new long[1];
       return Command.build()
               .requiring(robot.mySub)
               .setStart(() -> {
                   startNs[0] = System.nanoTime();
                   robot.mySub.activate();
               })
               .setDone(() -> (System.nanoTime() - startNs[0]) >= durationNs)
               .setEnd(condition -> robot.mySub.stop());
   }
   ```
3. **Compose it** in any Autonomous routine using `Groups.sequential(...)`, `Groups.parallel(...)`, or `Groups.race(...)`.

---

## 4. Designing New BIOBUZZ Autos (Pedro Visualizer + `BaseAutoOpMode` + `ScoringCommands`)

1. **Plot Paths Visually:**
   - Open **[visualizer.pedropathing.com](https://visualizer.pedropathing.com)** configured for the `144" × 144"` FTC field (`(0, 0)` bottom-left, `+X` right, `+Y` up, heading in degrees CCW from `+X`).
   - Lay out your starting pose, scoring pose(s), intake pickups, and park pose.
2. **Subclass `BaseAutoOpMode`:**
   - Create a new `@NextAutonomous(name = "...", group = "Competition", preselectTeleop = "Main TeleOp")` class in `autos/` extending `BaseAutoOpMode` with a `public MyAuto(Robot robot) { super(robot); }` constructor (use `RedAuto.java` or `BlueAuto.java` as a template).
   - Implement the 4 hooks:
     - `isRedAlliance()` — sets `RobotConstants.IS_RED_ALLIANCE` automatically during `INIT`.
     - `getStartPose()` — initializes Pinpoint localization at your starting pose.
     - `getPreviewPath()` — returns a combined `Paths.path(...)` drawn live on the Panels BIOBUZZ field during `disabledPeriodic()` so drivers can check robot alignment before pressing PLAY.
     - `buildAutoCommand()` — composes `followPath(myPath)` (null-safe wrapper around `PedroCommands.follow(...).requiring(robot.drive)`) with `ScoringCommands` (`spinUpFlywheel`, `aimTurretAtVisionTarget`, `aimTurretAngle`, `shootWhenReady`, `startIntake`, `intakeForSeconds`, `stopAll`).
   - *(Note: `BaseAutoOpMode.periodic()` automatically calls `robot.aimTurretAtAllianceHive()` after `start()` whenever Limelight `VISION_AIM` is not actively overriding it; override `autoTrackHiveAfterStart()` to return `false` if a routine shouldn't auto-track.)*
3. **Mirror Red → Blue Easily:**
   - As shown in `BlueAuto.java`, you can mirror Red coordinates across `x = 72"` automatically with Pedro 3's `PoseFactory`:
     ```java
     private final PoseFactory p = PoseFactory.degrees()
             .mapX(x -> 144.0 - x)
             .mapHeading(h -> Math.PI - h);
     ```
4. **Verify Before Driving:**
   - Press **INIT** on the Driver Station and inspect the FTControl Panels Field widget to confirm the robot footprint and preview path sit cleanly inside the BIOBUZZ field before pressing **PLAY**.
   - When Auto finishes, `BaseAutoOpMode.end()` saves the final Pinpoint pose to `PanelsPoseStore`, and `@NextAutonomous(preselectTeleop = "Main TeleOp")` automatically preselects **`Main TeleOp`** so it inherits your exact field-centric heading and position!
