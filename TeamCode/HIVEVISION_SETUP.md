# Limelight 3A + Hive Vision & Hive Tags Setup Guide

This guide walks you through connecting a **Limelight 3A**, configuring **Hive Vision v2.0.0** (neural Pollen/Nectar detection) in Pipeline Slot 0, configuring **Hive Tags** (BIOBUZZ AprilTags `30–45` with tip-over detection) in Pipeline Slot 1, and calibrating camera geometry in `RobotConstants.java`.

---

## 1. Hardware Wiring & Driver Station Config

1. Connect the **Limelight 3A** to the REV Control Hub's **USB 3.0** port (blue port) using a short, strain-relieved USB-C cable.
2. On the Driver Station, open **Configure Robot** → edit your active configuration → **Scan**.
3. Confirm the Limelight appears under **USB Devices** as a **Limelight 3A** and name it exactly:
   - **`limelight`** (matches `RobotConstants.LIMELIGHT_NAME`).
4. Save and activate the configuration.

---

## 2. Accessing the Limelight Web UI

You have two ways to open the Limelight configuration interface:

### Option A — Wirelessly via FTControl Panels Limelight Proxy (Recommended on Robot)
When your laptop is connected to the Control Hub's Wi-Fi network:
- Open **`http://192.168.43.1:5801`** directly in Chrome/Edge, **or**
- Open the FTControl Panels dashboard (`http://192.168.43.1:8001`) and add the **Limelight** widget.

> **Why this works:** The Limelight sits on the Control Hub's internal USB-Ethernet subnet (`172.28.0.1` / `172.29.0.1`), which laptops cannot reach directly over Wi-Fi. FTControl Panels proxies both the Limelight web UI (`:5801`) and MJPEG camera stream (`:5800`) through the Control Hub automatically—no need to unplug the Limelight!

### Option B — Direct USB to Your Laptop
- Unplug the Limelight from the Control Hub, plug it directly into your laptop's USB port, wait ~15 seconds for it to boot, and open **`http://limelight.local:5801`** (or `http://172.29.0.1:5801`).

---

## 3. Pipeline Slot 0 — Hive Vision v2.0.0 Neural Detector (Pollen & Nectar)

Pipeline **`0`** (`RobotConstants.LIMELIGHT_DETECTOR_PIPELINE = 0`) detects BIOBUZZ game pieces on the floor for **Ball Auto-Chase** and field-coordinate projection (`HiveDetection`).

### Step 3.1 — Download the Official Model Files
1. Go to **`https://github.com/hivevisionftc/Hive-Vision`** (Releases / model assets for **Hive Vision v2.0.0**).
2. Download both files:
   - `best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite`
   - `labels.txt`

### Step 3.2 — Upload & Configure on Limelight 3A
1. In the Limelight web UI, select **Pipeline `0`** and set **Pipeline Type** to **`Neural Detector`**.
2. Upload `best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite` under **Detector Model** and `labels.txt` under **Labels File**.
3. Place a yellow Pollen ball, a red Nectar ball, and a blue Nectar ball in front of the camera and verify the bounding-box class labels match `HivePieceType.java`:

| Class ID | Label in `labels.txt` | `HivePieceType` Enum | Ball Radius Constant |
|---|---|---|---|
| `0` | `yellow_pollen` | `YELLOW_POLLEN` | `RobotConstants.POLLEN_RADIUS_IN` (`1.4 in`) |
| `1` | `red_nectar` | `RED_NECTAR` | `RobotConstants.NECTAR_RADIUS_IN` (`1.8 in`) |
| `2` | `blue_nectar` | `BLUE_NECTAR` | `RobotConstants.NECTAR_RADIUS_IN` (`1.8 in`) |

### Step 3.3 — Tune Exposure, Gain & Confidence
1. In the Limelight **Input** tab, turn off Auto Exposure if lighting flickers, and adjust **Exposure** and **Sensor Gain** until yellow, red, and blue balls have crisp colors without blown-out white highlights.
2. Adjust **`RobotConstants.HIVE_VISION_MIN_CONFIDENCE`** (default `0.35`) in Panels Configurables:
   - Raise it (e.g., `0.45–0.55`) if background shoes/tape cause false detections.
   - Lower it slightly (e.g., `0.25–0.35`) if distant balls flicker in and out.
3. By default, `LimelightHiveVisionSubsystem` uses `ColorFilter.ALLIANCE_AND_POLLEN`, which accepts `yellow_pollen` plus Nectar matching `RobotConstants.IS_RED_ALLIANCE` and ignores opponent Nectar.

---

## 4. Pipeline Slot 1 — Hive Tags (BIOBUZZ AprilTags `30–45`)

Pipeline **`1`** (`RobotConstants.LIMELIGHT_APRILTAG_PIPELINE = 1`) tracks the movable BIOBUZZ Hive Cells and rejects tipped, upside-down, or opposing-alliance cells via `HiveTagRules.java`.

### Step 4.1 — Configure AprilTag Pipeline
1. In the Limelight web UI, select **Pipeline `1`** and set **Pipeline Type** to **`AprilTag (Fiducial)`**.
2. Set **Tag Family** to **`tag36h11`** (Classic 36h11).
3. Enter the exact physical **Tag Size** (in millimeters) from the official BIOBUZZ Game Manual so 3D PnP distance and pitch/roll measurements are accurate.
4. Enable **3D Pose / Full 3D** if needed so `getTargetPoseCameraSpace()` populates pitch, roll, and range.

### Step 4.2 — Official BIOBUZZ Hive Cell Tag Clusters (`HiveTagRules.java`)
| Tag IDs | Cluster Name | Alliance |
|---|---|---|
| `30–33` | `RED SCORING` | Red (`IS_RED_ALLIANCE = true`) |
| `34–37` | `RED AUDIENCE` | Red (`IS_RED_ALLIANCE = true`) |
| `38–41` | `BLUE AUDIENCE` | Blue (`IS_RED_ALLIANCE = false`) |
| `42–45` | `BLUE SCORING` | Blue (`IS_RED_ALLIANCE = false`) |

### Step 4.3 — Calibrate Tip-Over Detection (`HIVE_BASELINE_PITCH_DEG` & `HIVE_TIPPED_THRESHOLD_DEG`)
A Hive Cell is flagged as **tipped** (and excluded from auto-aim) when:
`Math.abs(pitchDeg - HIVE_BASELINE_PITCH_DEG) > HIVE_TIPPED_THRESHOLD_DEG`

1. Run **`Mechanism Hardware Test`** → cycle to **`LIMELIGHT_HIVE_VISION`** → press **`A`** to switch to Pipeline `1` (`APRILTAG_HIVE_TAGS`).
2. Aim the robot at an **upright, level** Hive Cell of your alliance at typical shooting distance.
3. Note the reported tag pitch in telemetry / Limelight 3D view and enter it into **`RobotConstants.HIVE_BASELINE_PITCH_DEG`** (default `0.0`).
4. Physically tip the Hive Cell to the angle where balls can no longer score cleanly, observe the pitch change, and set **`RobotConstants.HIVE_TIPPED_THRESHOLD_DEG`** (default `12.0` degrees) just below that angle.
5. Also verify:
   - `RobotConstants.HIVE_MAX_TAG_ROLL_DEG` (default `25.0°`): Rejects upside-down / tumbled cells.
   - `RobotConstants.HIVE_MAX_TARGET_RANGE_IN` (default `120.0 in`): Ignores noisy far-field tags.

---

## 5. Camera Mounting Geometry Calibration (`RobotConstants.java`)

Measure these 4 physical dimensions on your robot with a tape measure and digital angle gauge, then enter them in `RobotConstants.java`:

| Constant | Default | How to Measure |
|---|---|---|
| `LIMELIGHT_MOUNT_HEIGHT_IN` | `9.0` | Vertical height (in inches) from the **field tile floor** to the **center of the Limelight lens** |
| `LIMELIGHT_MOUNT_PITCH_DEG` | `20.0` | Downward tilt angle (in degrees) of the camera lens below horizontal (`+` = tilted down toward floor) |
| `LIMELIGHT_FORWARD_OFFSET_IN` | `6.0` | Forward distance (in inches) from the **robot rotation center** to the lens (`+` = ahead of center) |
| `LIMELIGHT_LATERAL_OFFSET_IN` | `0.0` | Sideways offset (in inches) from the **robot centerline** to the lens (`+` = left, `-` = right) |

### Verifying Floor-Plane Distance Accuracy
1. Place a Yellow Pollen ball on the floor exactly **24.0 inches** in front of the Limelight lens.
2. In **`Mechanism Hardware Test`** (`LIMELIGHT_HIVE_VISION`, Pipeline `0`), read **`Vision Dist (in)`** in Panels telemetry/graph.
3. If `Vision Dist (in)` is consistently too high or too low, fine-tune `LIMELIGHT_MOUNT_PITCH_DEG` by `±1–2°` until `Vision Dist (in)` matches your tape measure.

---

## 6. How Automatic Pipeline Switching Works

> **Important:** A Limelight 3A runs **one pipeline at a time** (either Neural Detector **or** AprilTags — not both simultaneously).

`LimelightHiveVisionSubsystem` handles switching automatically via `setPipelineMode(PipelineMode)`:

| Feature | Active `PipelineMode` | Limelight Slot | Triggered By |
|---|---|---|---|
| **Ball Auto-Chase** (TeleOp) | `NEURAL_DETECTOR` | Slot `0` | Holding **Driver 1 `Right Bumper`** in `Main TeleOp` |
| **Turret Hive Tag Auto-Aim** (TeleOp) | `APRILTAG_HIVE_TAGS` | Slot `1` | Holding **Driver 2 `Left Trigger`** (`robot.aimTurretAtHiveTag()`, falls back to odometry Hive tracking if no tag is visible) |
| **Auto Vision Aim** (Autonomous) | `APRILTAG_HIVE_TAGS` | Slot `1` | `ScoringCommands.aimTurretAtVisionTarget(robot, timeout)` |
| **Manual Pipeline Toggle** (Test) | Toggles `0 ↔ 1` | Slot `0` / `1` | Pressing **Gamepad 1 `A`** in `Mechanism Hardware Test` (`LIMELIGHT_HIVE_VISION`) |

- Switching pipelines takes ~1–2 camera frames (~20–40 ms).
- Avoid holding **Driver 1 `Right Bumper`** (Ball Auto-Chase, Slot 0) and **Driver 2 `Left Trigger`** (Hive Tag Auto-Aim, Slot 1) at the exact same instant, since both request different pipelines on the same Limelight 3A.
- When no Hive AprilTag is visible (or when Driver 2 is not holding `Left Trigger`), `TURRET_AUTO_TRACK_HIVE_ON_START = true` automatically keeps the turret aimed at your alliance's Top/Bottom Hive Cell using Pinpoint odometry (`robot.aimTurretAtAllianceHive()`).
- You can monitor **`Vision Mode`**, **`Vision Tx (deg)`**, **`Vision Dist (in)`**, **`Vision Best Piece`**, **`Hive Target`**, **`Hive Nearest Tipped`**, **`Hive Status`**, and **`Target Hive`** live in FTControl Panels Telemetry and Graph.
