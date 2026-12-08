# BioBuzz Robot Customization & Hardware Bring-Up Guide

This checklist walks your team through wiring, configuring, calibrating, and tuning the BioBuzz FTC robot from first power-on to competition inspection.

> **Tip:** Almost every tuning value in `RobotConstants.java` and `PanelsSettings.java` is annotated with `@Configurable`, so you can edit values **live in the FTControl Panels web dashboard** (`http://192.168.43.1:8001`) without rebuilding code. Once you find good values, **copy them back into Java** so they persist across restarts!

---

## 1. Driver Station Robot Configuration Table

Create or edit your active **Robot Configuration** on the Driver Station so every device name matches `pedro/Constants.java` and `hardware/RobotConstants.java` **exactly** (case-sensitive).

| Subsystem | Device Type (DS Config) | Exact Config Name | Java Constant | Notes |
|---|---|---|---|---|
| **Drivetrain** | Motor (REV/goBILDA) | `fl_motor` | `pedro/Constants.java` (`frontLeftName`) | Front-left mecanum wheel |
| **Drivetrain** | Motor (REV/goBILDA) | `fr_motor` | `pedro/Constants.java` (`frontRightName`) | Front-right mecanum wheel |
| **Drivetrain** | Motor (REV/goBILDA) | `bl_motor` | `pedro/Constants.java` (`backLeftName`) | Back-left mecanum wheel |
| **Drivetrain** | Motor (REV/goBILDA) | `br_motor` | `pedro/Constants.java` (`backRightName`) | Back-right mecanum wheel |
| **Odometry** | I2C (`goBILDA Pinpoint Odometry Computer`) | `odo` | `pedro/Constants.java` (`localizerConfig.name`) | 4-bar pods plugged into Pinpoint X/Y ports |
| **Intake** | Motor (`DcMotorEx`) | `intake_motor` | `RobotConstants.INTAKE_MOTOR_NAME` | Front intake roller motor |
| **Transfer** | Motor (`DcMotorEx`) | `transfer_motor` | `RobotConstants.TRANSFER_MOTOR_NAME` | Internal transfer/indexer motor (`BRAKE` mode) |
| **Transfer** | Continuous Rotation Servo (`CRServo`) | `transfer_servo` | `RobotConstants.TRANSFER_SERVO_NAME` | **Axon Mini** — must be in **Continuous Mode** |
| **Flywheel** | Motor (`DcMotorEx`) | `flywheel_left` | `RobotConstants.FLYWHEEL_LEFT_MOTOR_NAME` | Plug in encoder wire for Velocity PIDF |
| **Flywheel** | Motor (`DcMotorEx`) | `flywheel_right` | `RobotConstants.FLYWHEEL_RIGHT_MOTOR_NAME` | Plug in encoder wire for Velocity PIDF |
| **Turret** | Continuous Rotation Servo (`CRServo`) | `turret_left` | `RobotConstants.TURRET_LEFT_SERVO_NAME` | **Axon Max** — must be in **Continuous Mode** |
| **Turret** | Continuous Rotation Servo (`CRServo`) | `turret_right` | `RobotConstants.TURRET_RIGHT_SERVO_NAME` | **Axon Max** — must be in **Continuous Mode** |
| **Turret** | Analog Input (`AnalogInput`) | `turret_analog` | `RobotConstants.TURRET_ANALOG_NAME` | 0–3.3 V absolute feedback wire from one Axon Max |
| **Vision** | USB Ethernet (`Limelight 3A`) | `limelight` | `RobotConstants.LIMELIGHT_NAME` | Plug into Control Hub **USB 3.0** port |
| **Optional Webcam** | USB Webcam | `Webcam 1` | `PanelsSettings.WEBCAM_NAME` | Only needed for `PanelsCameraStreamOpMode` |

> **Safe Bench Testing:** Every subsystem initializes inside a defensive `try/catch`. If you haven't finished building a mechanism yet, leave it unplugged — the OpMode will still run and show `MISSING (<device_name>)` in telemetry instead of crashing.

---

## 2. Step-by-Step Hardware Bring-Up (`Mechanism Hardware Test`)

Select **`Mechanism Hardware Test`** (`MechanismTestOpMode`, group `Test`) on the Driver Station and open FTControl Panels on your laptop (`http://192.168.43.1:8001`).

- Use **Gamepad 1 `D-pad Left / Right`** to cycle through the 7 isolated test modes.
- Switching modes automatically calls `robot.stopAllMechanisms()` for safety.
- Test **one mechanism at a time** in the order below.

### Step 2.1 — Intake Motor Direction (`INTAKE_MOTOR`)
1. Switch to `INTAKE_MOTOR`.
2. Push **Left Stick Up** gently (positive power).
3. Verify the rollers pull Pollen/Nectar **into** the robot.
4. If pieces are pushed **out** instead, flip `RobotConstants.INTAKE_MOTOR_REVERSED` (`false` → `true`) in Panels Configurables, verify again, then save the change in `RobotConstants.java`.

### Step 2.2 — Program Axon Servos to Continuous Mode (CRITICAL!)
Before mounting or commanding the Transfer and Turret servos, connect each servo to an **Axon Programmer**:
- **1× Axon Mini** (`transfer_servo`): Program to **Continuous Rotation (CR) Mode**.
- **2× Axon Max** (`turret_left`, `turret_right`): Program **both** to **Continuous Rotation (CR) Mode**.

> **Warning:** In default positional mode, a `CRServo` PWM signal commands a fixed angle instead of continuous rotation, which can overheat or stall the servo against game pieces or the turret gear.

### Step 2.3 — Transfer Motor & Axon Mini Direction (`TRANSFER_*`)
1. Switch to **`TRANSFER_MOTOR_ONLY`** and push **Left Stick Up** gently:
   - Confirm the REV transfer motor moves game pieces **upward toward the flywheel**.
   - If reversed, flip `RobotConstants.TRANSFER_MOTOR_REVERSED`.
2. Switch to **`TRANSFER_SERVO_ONLY`** and push **Left Stick Up** gently:
   - Confirm the Axon Mini roller feeds game pieces **into the flywheel** (not fighting the motor!).
   - If reversed, flip `RobotConstants.TRANSFER_SERVO_REVERSED`.
3. Switch to **`TRANSFER_COMBINED`** and test feeding a real Pollen/Nectar ball smoothly through both stages.

### Step 2.4 — Dual Axon Max Turret Co-Rotation Check (BEFORE Meshing Both!)
> **CRITICAL:** Both Axon Max servos drive the same `70T → 110T` turret ring gear. If one servo is reversed relative to the other, they will **fight each other and strip gears or burn out**.

1. **Unmesh** (or unplug) one turret servo at a time and switch to **`TURRET_MANUAL_AND_ANALOG_CAL`**.
2. Push **Right Stick Left** (positive turret command = **+CCW viewed from above**).
3. Verify `turret_left` rotates the turret **Counter-Clockwise (+CCW)**; flip `RobotConstants.TURRET_LEFT_REVERSED` if not.
4. Repeat for `turret_right`; flip `RobotConstants.TURRET_RIGHT_REVERSED` if not.
5. Only after **both** servos spin the turret in the **exact same +CCW direction** should you mesh and plug in both servos together.

---

## 3. 70T → 110T Infinite-Rotation Turret Analog Calibration

The turret uses a **70-tooth** pinion on the Axon Max shaft driving a **110-tooth** turret ring gear with **no hard stops** (true infinite 360° rotation, wrapped to `(-π, +π]` / `(-180°, +180°]`).

### Step 3.1 — Wiring the Axon Max Analog Feedback Wire
- Connect the Axon Max **analog output signal wire** (0–3.3 V) to a REV Control/Expansion Hub **Analog Input** port configured as **`turret_analog`** (matches `RobotConstants.TURRET_ANALOG_NAME`).
- If you are bench-testing before wiring the analog cable, temporarily set `RobotConstants.TURRET_USE_ANALOG_FEEDBACK = false` (manual/vision modes still work; closed-loop `TARGET_ANGLE` safely disables itself).

### Step 3.2 — Why Alignment Before `INIT` Matters (`70T : 110T` Ratio)
Because the 0–3.3 V analog encoder sits on the **70T servo shaft** rather than directly on the **110T turret ring**, one full 360° servo revolution turns the turret by only `(70 / 110) × 360° ≈ 229.1°`.
- On boot, `TurretSubsystem` assumes the turret starts within **`±114.5°`** (`±(70/110)π rad`) of your physical forward `0 rad` mark and unwraps multi-turn shaft deltas from there.
- **Match Routine:** Always point the turret straight forward at your physical `0°` mark before pressing **INIT** (or press **Gamepad 2 `A`** in TeleOp / **Gamepad 1 `A`** in `Mechanism Hardware Test` to call `turret.zeroHere()`).

### Step 3.3 — Calibrating `TURRET_ZERO_VOLTAGE` and `TURRET_ANALOG_INVERTED`
1. Run **`Mechanism Hardware Test`** and switch to **`TURRET_MANUAL_AND_ANALOG_CAL`**.
2. Point the turret physically **straight forward** (`0 rad` / `0°`, aligned with robot `+X`).
3. Read **`Turret Analog (V)`** in Driver Station or Panels telemetry (a value between `0.00` and `3.30` V).
4. Enter that exact voltage into `RobotConstants.TURRET_ZERO_VOLTAGE` (live in Panels first, then save in `RobotConstants.java`).
5. Rotate the turret slightly **Counter-Clockwise (+CCW, to the robot's left)** by hand or stick:
   - **`Turret Angle (deg)` MUST increase positively** (`0° → +10° → +20°`).
   - Because an **external 70T spur gear driving an external 110T ring gear reverses rotation direction**, `RobotConstants.TURRET_ANALOG_INVERTED` defaults to `true`. If your angle goes **negative** when turning CCW, flip `TURRET_ANALOG_INVERTED`.
6. Spin the turret a full 360°+ revolution in both directions and verify:
   - `Turret Angle (deg)` wraps smoothly across **`-180° ↔ +180°`** (`-π ↔ +π`) without glitching.
   - `Turret Unwrapped (rad)` increases/decreases continuously across multiple full turns.
   - If fast rotation causes a brief spike at the `3.3 V ↔ 0.0 V` analog seam, check `RobotConstants.TURRET_SEAM_JUMP_GUARD_RAD` (default `0.35 rad`).

### Step 3.4 — Tuning Turret Closed-Loop PD+kS in Panels

#### Option A — Automated Tuning (`Auto PIDF Tuner`, Recommended)
1. Ensure your turret analog calibration (`Step 3.3`: `TURRET_ZERO_VOLTAGE` and `TURRET_ANALOG_INVERTED`) and co-rotation check (`Step 2.4`) are already verified, with `±75°` of clear swing space around the turret.
2. Select **`Auto PIDF Tuner`** (`AutoPidTunerOpMode`, group `Test`), press **`D-Pad Left / Right`** to select **`TURRET_PD_KS`**, then press **PLAY**.
3. **Hold `A`** (deadman safety hold — releasing **`A`** or pressing **`B`** immediately stops the servos and restores your prior constants) through the `+kS`/`-kS` breakaway ramps, bounded relay oscillation, and verification steps until state reads `COMPLETE`.
4. With `AUTO_APPLY_ON_COMPLETE = true`, tuned gains apply live automatically (press **`X`** to apply or **`Back`** to revert to backup). **Hold `Y`** afterward to run alternating step responses (`TURRET_VERIFY_STEP_DEG`) and inspect **`Turret Target (deg)`** vs **`Turret Angle (deg)`** in Panels Graph.
5. Copy **`Copy TURRET_KP`**, **`Copy TURRET_KD`**, and **`Copy TURRET_KS`** from telemetry back into `RobotConstants.java` before matches.

#### Option B — Manual Fine-Tuning in `Mechanism Hardware Test`
In **`TURRET_MANUAL_AND_ANALOG_CAL`**:
- Press **`X`** to test shortest-arc snap to **`0 rad` (`0°`)**.
- Press **`Y`** to test shortest-arc snap to **`π rad` (`180°`)** (confirm it crosses `±180°` via the shortest path!).
- Open **Panels Graph** and plot **`Turret Target (deg)`** vs **`Turret Angle (deg)`** (and `Turret Error (deg)`).
- Tune these `RobotConstants` live in **Panels Configurables**:
  1. **`TURRET_KS`** (default `0.03`): Minimum power that barely overcomes bearing/gear stiction.
  2. **`TURRET_KP`** (default `0.9`): Increase until the turret snaps crisply to target with minimal overshoot.
  3. **`TURRET_KD`** (default `0.04`): Add small damping if the turret oscillates around the setpoint.
  4. **`TURRET_MAX_POWER`** (default `0.85`) and **`TURRET_TOLERANCE_RAD`** (default `0.035 rad ≈ 2.0°`).

---

## 4. Dual-Motor Flywheel Velocity PIDF Tuning

> **Safety First:** Wear safety glasses! Verify `FLYWHEEL_LEFT_REVERSED` (`false`) and `FLYWHEEL_RIGHT_REVERSED` (`true`) at low speed **before** commanding full velocity so both motors spin in the **launch direction** and both `Flywheel Left Vel (tps)` and `Flywheel Right Vel (tps)` report **positive** ticks/sec. Both motors use `ZeroPowerBehavior.FLOAT` so they coast down safely when stopped.

### Option A — Automated PIDF Tuning (`Auto PIDF Tuner`, Recommended)
1. Select **`Auto PIDF Tuner`** (`AutoPidTunerOpMode`, group `Test`), verify mode is **`FLYWHEEL_PIDF`** (`D-Pad Left / Right`), and press **PLAY**.
2. **Hold `A`** (deadman safety hold — releasing **`A`** or pressing **`B`** coasts the wheels to a stop and restores prior constants) through the encoder sanity check, two-point open-loop `V_max` / `kF` characterization, closed-loop `kF` trim, and `kP` step optimization until `COMPLETE`.
3. Press **`X`** to apply tuned gains (`Back` reverts to pre-tune backup; applied automatically when `AUTO_APPLY_ON_COMPLETE = true`). **Hold `Y`** afterward to alternate between `FLYWHEEL_IDLE_TICKS_PER_SEC` and `FLYWHEEL_TARGET_TICKS_PER_SEC` in Panels Graph (`Flywheel Target (tps)` vs `Flywheel Vel (tps)`).
4. Copy **`Copy FLYWHEEL_KP`**, **`Copy FLYWHEEL_KI`**, **`Copy FLYWHEEL_KD`**, and **`Copy FLYWHEEL_KF`** from telemetry back into `RobotConstants.java`. *(Settings such as `REQUIRE_DEADMAN_HOLD` and step powers live in `AutoPidTunerSettings` in Panels Configurables.)*

### Option B — Manual Tuning in `Mechanism Hardware Test`
1. Run **`Mechanism Hardware Test`** and switch to **`FLYWHEEL_OPEN_LOOP_AND_PID`**.
2. Open **Panels Graph** and add **`Flywheel Target (tps)`** and **`Flywheel Vel (tps)`** (plus `Flywheel Left Vel (tps)` and `Flywheel Right Vel (tps)` to check symmetry).
3. **Measure Feedforward (`FLYWHEEL_KF`):**
   - Temporarily set `FLYWHEEL_KP = 0`, `FLYWHEEL_KI = 0`, `FLYWHEEL_KD = 0`.
   - Measure your max achievable free-speed velocity `V_max` (ticks/sec) at ~12.5 V battery, then compute:
     `FLYWHEEL_KF = 32767.0 / V_max` (default `13.5`).
4. **Tune Proportional Gain (`FLYWHEEL_KP`):**
   - Press **`A`** to spin up to `FLYWHEEL_TARGET_TICKS_PER_SEC` (default `1600.0`).
   - Increase `FLYWHEEL_KP` (default `12.0`) until `Flywheel Vel (tps)` locks onto `Flywheel Target (tps)` quickly and recovers cleanly right after firing a ball without ringing.
   - Keep `FLYWHEEL_KI = 0.0` (avoids integral windup overshoot after firing) and `FLYWHEEL_KD = 0.0` unless high `kP` causes oscillation.
5. **Set Scoring Presets:**
   - `FLYWHEEL_TARGET_TICKS_PER_SEC` (default `1600.0`): Standard scoring distance.
   - `FLYWHEEL_FAR_TICKS_PER_SEC` (default `2000.0`): Long-range shots.
   - `FLYWHEEL_IDLE_TICKS_PER_SEC` (default `600.0`): Warm-idle speed between Auto shots.
   - `FLYWHEEL_VELOCITY_TOLERANCE` (default `75.0`): `±tps` window for `isAtTargetVelocity()` / Smart Shoot.
   - *(If flywheel encoder cables are unplugged, set `FLYWHEEL_USE_VELOCITY_PID = false` and tune `FLYWHEEL_OPEN_LOOP_POWER`.)*

---

## 5. BIOBUZZ Hive Field Coordinates (`RobotConstants.java`)

When `TURRET_AUTO_TRACK_HIVE_ON_START = true` (default), the turret automatically tracks your alliance's **Top** or **Bottom** Hive Cell using Pinpoint odometry as soon as you press **PLAY (`start()`)**. As the robot crosses `y = HIVE_SPLIT_Y`, the target switches smoothly between the two cells:

| Constant | Default | Description (`144" × 144"` Pedro Frame) |
|---|---|---|
| `RED_HIVE_TOP_X` / `RED_HIVE_TOP_Y` | `58.0` / `86.0` | Red **Top** Hive Cell center (`y ≥ 72"`) |
| `RED_HIVE_BOTTOM_X` / `RED_HIVE_BOTTOM_Y` | `58.0` / `58.0` | Red **Bottom** Hive Cell center (`y < 72"`) |
| `BLUE_HIVE_TOP_X` / `BLUE_HIVE_TOP_Y` | `86.0` / `86.0` | Blue **Top** Hive Cell center (`y ≥ 72"`) |
| `BLUE_HIVE_BOTTOM_X` / `BLUE_HIVE_BOTTOM_Y` | `86.0` / `58.0` | Blue **Bottom** Hive Cell center (`y < 72"`) |
| `HIVE_SPLIT_Y` | `72.0` | Field Y midline dividing Top vs. Bottom cells |
| `HIVE_SIDE_HYSTERESIS_IN` | `2.0` | Deadband around `HIVE_SPLIT_Y` preventing flicker on the midline |
| `TURRET_AUTO_TRACK_HIVE_ON_START` | `true` | Auto-aims turret at active alliance Hive immediately after `start()` |

> **How to Verify Exact Coordinates:** Open the **Panels Field** widget (`http://192.168.43.1:8001`), hover your mouse over the center of each of the 4 Hive Cells on the BIOBUZZ field, read `mouseX` / `mouseY`, and copy them into `RobotConstants.java` (or test live in Configurables first).

---

## 6. Panels Settings (`PanelsSettings.java`)

Update these constants in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/panels/PanelsSettings.java` to match your physical robot footprint and default TeleOp pose:

| Constant | Default | What to Customize |
|---|---|---|
| `ROBOT_LENGTH` | `15.0` | Physical robot length in inches (drawn on Panels BIOBUZZ field) |
| `ROBOT_WIDTH` | `15.0` | Physical robot width in inches |
| `TELEOP_START_X` | `72.0` | Fallback TeleOp X (in) if Auto did not run or `CARRY_OVER_AUTO_POSE = false` |
| `TELEOP_START_Y` | `72.0` | Fallback TeleOp Y (in) |
| `TELEOP_START_HEADING_DEG` | `0.0` | Fallback TeleOp heading in degrees (`0°` = `+X`) |
| `CARRY_OVER_AUTO_POSE` | `true` | Automatically carries Autonomous ending pose into `Main TeleOp` via `PanelsPoseStore` |
| `DRIVE_SPEED_SCALE` | `1.0` | Global TeleOp speed cap (useful for new drivers) |

---

## 7. Competition Inspection Checklist

Before heading to **Robot & Field Inspection** at an official FTC event:

- [ ] **Disable FTControl Panels & NextFTC Telemetry Server!** Run **`Enable/Disable Panels`** (set to **DISABLED**) AND **`Disable NextFTC Telemetry Server`** on the Driver Station so the Control Hub does not host web or NetworkTables (`:5810`) servers on the competition field.
- [ ] **Copy all live-tuned values** from Panels Configurables back into `RobotConstants.java`, `PanelsSettings.java`, and `pedro/Constants.java`, then rebuild and deploy the APK.
- [ ] **Confirm Alliance Selection:** Verify `Red Auto (BIOBUZZ)` / `Blue Auto (BIOBUZZ)` or `RobotConstants.IS_RED_ALLIANCE` matches your alliance before each match.
- [ ] **Zero the Turret Before `INIT`:** Physically align the turret to your forward `0°` mark before pressing `INIT`.
- [ ] **Verify Pinpoint & Limelight LEDs:** Confirm solid green/blue status on the goBILDA Pinpoint and Limelight 3A during `init_loop()`.
- [ ] **Check Battery Voltage:** Confirm `> 12.8 V` on a fresh battery before queuing.
