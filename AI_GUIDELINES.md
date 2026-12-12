# Info
The following code is for use by Team #4234 in the 2026-2027 FTC season BioBuzz. It was forked from the Pedro-Pathing quickstart repo and includes GoBilda Pinpoint code and drivers.

## Software & Library Versions
* **FTC SDK Version:** `11.2.1` (`org.firstinspires.ftc:RobotCore:11.2.1`, `Hardware:11.2.1`, `Vision:11.2.1`, `FtcCommon:11.2.1`, `Inspection:11.2.1`, `Blocks:11.2.1`, `OnBotJava:11.2.1`, `RobotServer:11.2.1`)
* **Pedro-Pathing Autonomous Suite:**
  * `com.pedropathing.ivy:pedro:1.1.1` (Pedro Pathing Ivy command-based framework)
  * `com.pedropathing:revhub:3.0.0`
  * `com.pedropathing:tuning:1.0.0`
* **GoBilda Pinpoint Driver & SDK:** Uses native FTC SDK driver (`com.qualcomm.hardware.gobilda.GoBildaPinpointDriver`) integrated into `com.pedropathing.revhub.localizers.PinpointLocalizer`.
* **Limelight:** Native FTC SDK driver (`com.qualcomm.hardware.limelightvision.Limelight3A`, `LLResult`, `LLResultTypes`).
* **Android Target/Compile Configuration:** `compileSdk 34`, `targetSdkVersion 28`, `minSdkVersion 24`, NDK `21.3.6528147`, Java 8 compatibility (`JavaVersion.VERSION_1_8`).
* **Compile check:** `./gradlew :TeamCode:compileDebugJavaWithJavac`

---

# Rules for AI Agents
1. **New hardware = new subsystem file only.** When adding code for new hardware, create the new `SubSystems` class and stop there. Do not wire it into existing OpModes unless asked; explain how to wire it in instead.
2. **Do not change files the user did not name** without asking first.
3. **Command each servo from one place per loop.** The REV hub sends every `setPosition()` immediately, so two different targets in one loop make the servo flip between them and shake. Only call `turret.setTargetAngle()` once per loop, and never call `SubTurret.Set()` in an OpMode that also aims the turret with vision.
4. Follow the Style Guidelines at the bottom of this file.

---

# Hardware

* Four-motor mecanum holonomic drivetrain (`frontRight`, `frontLeft`, `backRight`, `backLeft`). The front motors drive their wheels through bevel gears; the back motors are direct mount.
* GoBilda Pinpoint odometry computer with two 4-bar dead wheel pods.
* Turret rotated by a goBILDA 5-turn positional servo through a `2.75:1` gear reduction (turret limited to ±90°).
* Flywheel shooter motor and two "throat" servos (`throatL` / `throatR`).
* Intake / transfer motor and a lifter motor that feeds balls into the flywheel (fire).
* Limelight 3A (Ethernet), **fixed to the chassis** (it does not rotate with the turret). Used for AprilTag cluster tracking.
* HuskyLens (I2C) and a USB webcam have subsystem code (`SubVision`, `SubAprilTag`) but are not used by any current OpMode.

## Hardware Map & Device Configuration

| Device Name (Exact String) | Hardware Class | Direction | Zero Power / Mode | Owner | Details |
|---|---|---|---|---|---|
| `"frontRight"` | `DcMotorEx` | `FORWARD` | `BRAKE`, `RUN_WITHOUT_ENCODER` | `SubDrivetrain` | Bevel gear |
| `"frontLeft"` | `DcMotorEx` | `REVERSE` | `BRAKE`, `RUN_WITHOUT_ENCODER` | `SubDrivetrain` | Bevel gear |
| `"backRight"` | `DcMotorEx` | `FORWARD` | `BRAKE`, `RUN_WITHOUT_ENCODER` | `SubDrivetrain` | Direct mount |
| `"backLeft"` | `DcMotorEx` | `REVERSE` | `BRAKE`, `RUN_WITHOUT_ENCODER` | `SubDrivetrain` | Direct mount |
| `"pinpoint"` | `GoBildaPinpointDriver` | N/A | N/A | `SubDrivetrain`, Pedro `Follower` | I2C Bus 0 (SubDrivetrain falls back to the first Pinpoint found) |
| `"turret"` | `Servo` (`ServoImplEx`) | `FORWARD` | PWM range `500–2500 µs` | `SubTurret` | goBILDA 5-turn servo, `2.75:1` reduction, ±90° turret travel, position `0.5` = forward |
| `"flywheel"` | `DcMotorEx` | `FORWARD` | `FLOAT`, open-loop `setPower` | `SubTurret` | Max `6000 RPM`, 2 in wheel radius, `70°` launch angle, `85%` efficiency |
| `"throatL"` | `Servo` | `REVERSE` | N/A | `SubTurret` | Contracted `0.4`, expanded `0.8` |
| `"throatR"` | `Servo` | `FORWARD` | N/A | `SubTurret` | Contracted `0.4`, expanded `0.8` |
| `"intake"` | `DcMotorEx` | `REVERSE` (TODO: confirm) | `BRAKE` | `SubIntake` | Intake and transfer |
| `"lifter"` | `DcMotorEx` | `FORWARD` | `BRAKE` | `SubIntake` | Fire: `0.8` power while firing, `0` when stopped |
| `"limelight"` | `Limelight3A` | N/A | N/A | `TeleOPMain`, `TurretRotaterWithAprilTags`, `SubLimelight` | Ethernet, AprilTag pipeline `0` |
| `"huskylens"` | `HuskyLens` | N/A | N/A | `SubVision` (unused) | I2C, 320 × 240, see `HuskyLens-Notes.md` |
| `"Webcam 1"` | `WebcamName` | N/A | N/A | `SubAprilTag` (unused) | VisionPortal AprilTag processor |

### GoBilda Pinpoint Odometry & Mounting Specs
* **Odometry Pod Type:** `GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD`
* **X Pod Offset (Forward/Backward):** `-7.472082423412894` inches (negative = behind robot rotation center)
* **Y Pod Offset (Left/Right Strafe):** `1.8371110450564407` inches
* **X / Y Pod Direction:** `GoBildaPinpointDriver.EncoderDirection.REVERSED` (both)
* **Distance & Offset Units:** `DistanceUnit.INCH`

### Limelight 3A Specs
* **Mounting:** Fixed to the chassis, so cluster angles are measured from the robot (absolute), not from the turret.
* **Pipeline:** `APRILTAG_PIPELINE = 0`. The pipeline must output 3D poses (tag size + camera calibration) for parallax-corrected aiming and the cluster distance telemetry.
* **Camera space (`getTargetPoseCameraSpace()`):** x = right, y = down, z = forward (meters, converted to inches in code). `z <= 0` means no 3D pose was sent.
* **`getTargetXDegrees()` (tx):** horizontal angle, positive = target right of center.
* **Mounting constants** (in `TeleOPMain`; `TurretRotaterWithAprilTags` has its own copy without pitch). All are TODO: measure.
  * `CAMERA_FORWARD_OFFSET_IN`: lens distance in front of the turret axis
  * `CAMERA_LEFT_OFFSET_IN`: lens distance left of the turret axis (negative = right)
  * `CAMERA_YAW_DEGREES`: camera heading vs robot forward (positive = turned left)
  * `CAMERA_PITCH_DEGREES`: camera tilt vs horizontal (positive = tilted up)

---

# AprilTag Clusters

* **Tag Family:** `36h11`.
* Scoring targets are **clusters** of `TAGS_PER_CLUSTER = 4` consecutive tag IDs. Alliance is read from the first letter of the cluster name (`R` = red, `B` = blue).
* A cluster rolled `>= 90°` (`ROLL_THRESHOLD_DEGREES`) is upside down and ignored.

| Cluster Name | Tag IDs | Alliance |
|---|---|---|
| `RED_SCORING` | `30–33` | Red |
| `RED_AUDIENCE` | `34–37` | Red |
| `BLUE_AUDIENCE` | `38–41` | Blue |
| `BLUE_SCORING` | `42–45` | Blue |

These IDs live in `CLUSTER_NAMES` / `CLUSTER_FIRST_IDS` in both `TeleOPMain` and `TurretRotaterWithAprilTags` (keep them in sync). `SubLimelight` still uses placeholder IDs (`RED_CLUSTER_IDS = {4, 5, 6}`, `BLUE_CLUSTER_IDS = {1, 2, 3}`), and `SubVision.TARGET_TAG_ID = 1`.

---

# Pedro Pathing File Directory Reference

All Pedro Pathing configuration, tuning, and procedure files are in the `pedro` package:

| Purpose | Project File Path | Class Name / Key Exports |
|---|---|---|
| **Core Configuration & Tuned Constants** | `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java` | `Constants` (`drivetrainConfig`, `localizerConfig`, `foresightConfig`, `Follower create(HardwareMap)`) |
| **Dashboard Autotuner Registry** | `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Tuning.java` | `Tuning` (`mecanumTuner`, `pinpointTuner`, `foresightTuner`, `tests`) |
| **Pinpoint Localizer Tuner** | `.../pedro/procedures/PinpointTuner.java` | `PinpointTuner` (pod offset, direction, pod type) |
| **Foresight Trajectory Tuner** | `.../pedro/procedures/ForesightTuner.java` | `ForesightTuner` (translational gains, feedforward, braking coefficients) |
| **Mecanum Kinematics Tuner** | `.../pedro/procedures/MecanumTuner.java` | `MecanumTuner` (motor direction & power mapping) |
| **Other Localizer Tuners (unused)** | `.../pedro/procedures/OTOSTuner.java`, `OctoQuadTuner.java`, `TwoWheelTuner.java`, `ThreeWheelTuner.java`, `ThreeWheelIMUTuner.java` | |
| **Trajectory Validation Tests** | `.../pedro/procedures/Tests.java` | `Tests` |

`Constants.java` is the source of truth for tuned values. Its Foresight values are provisional (tuned off-field). Motor names and directions in `drivetrainConfig` match `SubDrivetrain`.

---

# Subsystems (`TeamCode/.../SubSystems/`)

| Class | Purpose | Key API |
|---|---|---|
| `SubDrivetrain` | Mecanum drive with field-centric mode and heading lock | `drive(x, y, rot, powerMult, fieldCentric)`, `setHeadingLock(bool)`, `isHeadingLockEnabled()`, `resetHeading()`, `getImu()`, `getRawImu()` (does a Pinpoint I2C read), `getPinpoint()` |
| `SubTurret` | Turret servo aiming, flywheel, throat servos | `setTargetAngle(rad)`, `getTurretTargetAngle(unit)`, `setFlywheelFromDistance(in)`, `computeFlywheelRPM(in)`, `setTargetRPM(rpm)`, `getFlywheelTargetRPM()`, `Set(robotX, robotY, robotR, targetX, targetY)` (odometry aim + flywheel), `Contract()`, `Expand()` |
| `SubIntake` | Intake / transfer motor and lifter (fire) motor | `setPower(pow)`, `fire()`, `stopFire()` |
| `SubData` | Static state that persists from Auto to TeleOp | `setTeamColor(isBlue)`, `recallTeam()`, `setSeesawHumanPlayerSideUp(bool)`, `recallSeesawHumanPlayerSideUp()` |
| `SubLimelight` | Limelight cluster helper (not used by any OpMode yet; placeholder IDs) | `getBestClusterDetection()`, `getClusterBearing()`, `getClusterRange()`, `getRotationCorrection()`, `telemetryClusters()`, `stop()` |
| `SubAprilTag` | Webcam VisionPortal cluster helper (unused) | Same shape as `SubLimelight` |
| `SubVision` | HuskyLens (unused); see `HuskyLens-Notes.md` | `update()`, `setMode()`, `getLargestBlock()`, `getTargetXError()` |
| `TurretRotTest` | Empty placeholder class | none |

## Turret Conventions (`SubTurret`)
* Turret angle is in radians relative to robot forward, **positive = left (counter-clockwise)**, clamped to ±`MAX_TURRET_ANGLE_RAD` (π/2).
* `getTurretTargetAngle()` returns the last clamped command. Servos have no feedback, so this is the commanded angle, not a measured one.
* The servo's PWM range is set to `500–2500 µs` in the constructor so that `SERVO_RANGE_RAD = 10π` (5 turns) maps correctly. The SDK default of `600–2400 µs` would make every angle about 10% short.
* Flywheel speed is open loop: `power = clamp(RPM / 6000, 0, 1)`.
* Shot geometry constants: `TARGET_HEIGHT_IN = 34.0` and `SHOOTER_HEIGHT_IN = 0.0` (both TODO: measure).

## Heading Lock (`SubDrivetrain`)
Heading lock is enabled by default. When the turn stick returns to zero, the controller waits until heading velocity drops below `SETTLE_VELOCITY` (0.3 rad/s) before capturing `targetHeading`, so the robot doesn't snap back while coasting. When all sticks are inside the deadzone, the lock is dropped and the motors stop, so the robot doesn't fight being repositioned.

---

# TeleOp & OpMode Architecture

## OpModes

| Driver Station Name | Class | Purpose |
|---|---|---|
| `TeleOP Main` | `TeleOPs/TeleOPMain` | **Primary competition TeleOp.** Drive, intake, throat, Limelight turret tracking, and flywheel speed presets (GP1 DPAD). |
| `TeleOP Main Old` | `TeleOPs/TeleOPMainOld` | Backup of the previous TeleOp (odometry turret aim via `SubTurret.Set()`). |
| `Testing TeleOp` | `TeleOPs/Testing` | Drivetrain-only diagnostics. Uses its own mapping: B slow toggle, GP1 LB+RB field-centric, Y heading lock. |
| `Turret Rotater Test` | `TeleOPs/TurretRotaterTest` | Manual turret aim with the GP1 left stick (left = +90°, up = 0°, right = −90°). |
| `Turret Rotater With AprilTags` | `TeleOPs/TurretRotaterWithAprilTags` | Limelight cluster tracking test with stick override. GP1 X/B = blue/red, DPAD L/R = cluster. |
| `Turret Tester` | `TeleOPs/TurretTester` | Steps both throat servos (`SubTurret.throatPos()`) from `0.5` with the GP1 DPAD (U/D = ±0.01, R/L = ±0.1, A = back to 0.5), range `0–1`. Does not move the turret. |
| `Red Flower Side Test Auto 1` | `Autos/RdFlTestAuto1` | Pedro Ivy path test (`OpMode`), start pose (56, 8, 0°). |
| `RdFlTestAuto2` | `Autos/RdFlTestAuto2` | Pedro Ivy path test (`LinearOpMode`), line from start to field center. |
| `Testing Init Team as Red` | `Autos/TestAutoInitializeTeam` | Sets `SubData` team color to red for TeleOp testing. |

## TeleOPMain Structure
* `LinearOpMode` with a single-threaded `while (opModeIsActive())` loop. Each loop runs:
  1. `follower.update()`
  2. input handling and drive
  3. AprilTag turret tracking
  4. telemetry
* Subsystems: `SubDrivetrain`, `SubTurret`, `SubIntake`, Pedro `Follower` (`Constants.create`), and `Limelight3A`. The Limelight is optional; without it the turret holds forward.
* The flywheel is off at start and runs at whichever GP1 DPAD preset was pressed last; GP1 DPAD RIGHT turns it off. The distance-based flywheel call (`turret.setFlywheelFromDistance`) is commented out; the cluster distance is still computed for telemetry.
* Team color is recalled from `SubData` at init and can be changed on GP2. The seesaw state starts as "human player side down" (it is not recalled from `SubData`).
* `follower.setPose(new Pose(0, 0, 0))` at init: the odometry pose starts at the origin and is used for telemetry only.

## Driver Gamepad Mappings (TeleOPMain)

### Gamepad 1 (Driver)
* **Left Stick (X / Y):** Translation.
* **Right Stick (X):** Rotation.
* **DPAD UP:** Flywheel HIGH (`FLYWHEEL_HIGH_RPM = 6000`).
* **DPAD LEFT:** Flywheel MEDIUM (`FLYWHEEL_MEDIUM_RPM = 4000`).
* **DPAD DOWN:** Flywheel LOW (`FLYWHEEL_LOW_RPM = 3000`).
* **DPAD RIGHT:** Flywheel OFF (`setTargetRPM(0)`).
* Drive power is always `DRIVE_DEFAULT_POWER` (`1.0`); there is no slow or crawl mode.
* **Left Stick Button + Right Stick Button:** Reset heading (`drive.resetHeading()`).
* **X:** Toggle heading lock.
* **Y:** Seesaw human player side UP.
* **B:** Seesaw human player side DOWN.
* **Right Trigger (`> 0.2`):** Outtake (intake power `-1`, takes priority).
* **Left Trigger (`> 0.2`):** Intake (intake power `+1`).
* **Left Bumper (hold):** Close the throat (`turret.Contract()`). Releasing it opens the throat (`turret.Expand()`). This is a hold, not a toggle.
* **Right Bumper (hold):** Fire (`intake.fire()`, lifter power `0.8`). Releasing it stops the lifter (`intake.stopFire()`). This is a hold, not a toggle.

### Gamepad 2 (Operator)
* **Left Bumper + Right Bumper:** Toggle field-centric / robot-centric.
* **B:** Alliance RED (`SubData.setTeamColor(false)`; resets cluster selection).
* **X:** Alliance BLUE (`SubData.setTeamColor(true)`; resets cluster selection).
* **DPAD LEFT / RIGHT:** Cycle the target AprilTag cluster within the alliance.

## Telemetry
All TeleOp telemetry is at the end of the loop, split into blocks by which driver it matters to, followed by an Info block for debugging.

```java
telemetry.addLine("Gamepad 1 Controls -----------------------------");
telemetry.addData("Flywheel", "%s ([DPAD_U] high, [DPAD_L] medium, [DPAD_D] low, [DPAD_R] off)", flywheelMode);
telemetry.addLine();
telemetry.addLine("Gamepad 2 Controls -----------------------------");
telemetry.addData("Field Centric", fieldCentricActive ? "ON ([GP2 LB+RB] to disable)" : "OFF ([GP2 LB+RB] to enable)");
telemetry.addLine();
telemetry.addLine("Info -----------------------------");
telemetry.addData("Turret Mode", tracking ? "TRACKING" : "HOLDING");
telemetry.update();
```

TeleOPMain's Info block shows: pose, target pose, turret mode (`TRACKING` / `HOLDING` / `NO LIMELIGHT`), cluster tags visible, bearing, distance, turret target angle, flywheel target RPM, raw heading, drive power, and loop time.

---

# Control Mathematics

## 1. Field-Relative Mecanum Drive (`SubDrivetrain.drive`)
Field-relative input $(v_x, v_y)$ is rotated into the robot frame using heading $\theta$ (`getImu()` = Pinpoint heading minus reset offset):
$$x_{\text{robot}} = v_x \cos(-\theta) - v_y \sin(-\theta)$$
$$y_{\text{robot}} = v_y \cos(-\theta) + v_x \sin(-\theta)$$

$$\text{denominator} = \max(|y| + |x| + |\omega|, 1.0)$$
$$P_{\text{FL}} = \frac{y + x + \omega}{\text{denominator}} \cdot P_{\text{mult}}, \quad P_{\text{BL}} = \frac{y - x + \omega}{\text{denominator}} \cdot P_{\text{mult}}$$
$$P_{\text{FR}} = \frac{y - x - \omega}{\text{denominator}} \cdot P_{\text{mult}}, \quad P_{\text{BR}} = \frac{y + x - \omega}{\text{denominator}} \cdot P_{\text{mult}}$$

## 2. Heading Lock PD Controller
* **Tuning:** `HEADING_KP = 0.8`, `HEADING_KD = 0.05`, `TURN_DEADZONE = 0.05` (also the drive idle deadzone), `SETTLE_VELOCITY = 0.3` rad/s, `MAX_CORRECTION = 0.5`.
* $\text{error} = \text{normalizeRadians}(\text{targetHeading} - \text{currentHeading})$
* $\text{correction} = \text{clamp}(\pm 0.5,\ K_p \cdot \text{error} - K_d \cdot \omega_{\text{heading}})$, then negated (positive rotation input turns clockwise).

## 3. Limelight Turret Tracking (TeleOPMain)
1. **Fresh frames only:** a result is used once, and only if `getStaleness() < MAX_FRAME_AGE_MS` (100 ms). Stale frames count as "not seen".
2. **Cluster reading:** average `tx` and average 3D camera-space position over the cluster's visible, right-side-up tags.
3. **Camera → turret frame** (`toTurretFrame`), with pitch $\phi$ and yaw $\psi$:
   $$f = z\cos\phi + y\sin\phi, \quad l = -x$$
   $$\text{forward} = f\cos\psi - l\sin\psi + \text{CAMERA\_FORWARD\_OFFSET\_IN}$$
   $$\text{left} = f\sin\psi + l\cos\psi + \text{CAMERA\_LEFT\_OFFSET\_IN}$$
4. **Turret angle:** $\theta = \text{atan2}(\text{left}, \text{forward})$ (positive = left). Without a 3D pose: $\theta = \psi - \text{tx}$.
5. **Distance:** $d = \text{hypot}(\text{forward}, \text{left})$ inches, smoothed: $d \leftarrow d + 0.5\,(d_{\text{new}} - d)$.
6. **Update:** if $|\theta - \theta_{\text{cmd}}| >$ `TRACK_DEADBAND_DEGREES` (1°), then $\theta_{\text{cmd}} \leftarrow \theta_{\text{cmd}} + $ `SMOOTHING` $(0.5) \cdot (\theta - \theta_{\text{cmd}})$.
7. **Lost target:** the turret holds its last angle. The turret is commanded to 0 (forward) once at start.

## 4. Turret Servo Position (`SubTurret.setTargetAngle`)
$$\text{position} = \text{clamp}_{[0,1]}\left(\frac{\text{clamp}(\theta, \pm\pi/2) \cdot 2.75}{10\pi} + 0.5\right)$$

## 5. Ballistic Flywheel Speed (`SubTurret.computeFlywheelRPM`)
Not currently used by TeleOPMain (its `setFlywheelFromDistance` call is commented out in favor of the GP1 DPAD presets).
With $d$ = horizontal distance (ft), $\Delta z = (\text{TARGET\_HEIGHT\_IN} - \text{SHOOTER\_HEIGHT\_IN}) / 12$ (ft), $\alpha = 70°$, $g = 32.2$ ft/s²:
$$v_0 = \sqrt{\frac{g\,d^2}{2\cos^2\alpha\,(d\tan\alpha - \Delta z)}}$$
$$\text{RPM} = \frac{v_0 / 0.85}{2\pi \cdot (2/12)} \cdot 60, \qquad \text{power} = \text{clamp}_{[0,1]}(\text{RPM} / 6000)$$
If $d \le 0$ or $d\tan\alpha \le \Delta z$, the shot is impossible: the method returns `NaN` and `setFlywheelFromDistance` keeps the current speed.

## 6. Odometry Turret Aim (`SubTurret.Set`, TeleOPMainOld only)
$$\theta_{\text{turret}} = \text{normalizeRadians}(\text{atan2}(Y_t - Y_r, X_t - X_r) - \theta_{\text{heading}}), \quad d = \text{hypot}(X_t - X_r, Y_t - Y_r)$$

---

# Field Coordinate System & Goal Locations

Pedro Pathing field coordinates in inches. These constants are in `TeleOPMain` (telemetry only) and `TeleOPOld` (odometry aim). Goal height is `SubTurret.TARGET_HEIGHT_IN`.

| Target Feature | Alliance Color | Seesaw State | Target X (in) | Target Y (in) |
|---|---|---|---|---|
| Goal Target 1 | **Red** | Human Player Side UP | `58.8` | `57.6` |
| Goal Target 2 | **Red** | Human Player Side DOWN | `58.8` | `86.4` |
| Goal Target 3 | **Blue** | Human Player Side UP | `85.2` | `86.4` |
| Goal Target 4 | **Blue** | Human Player Side DOWN | `85.2` | `57.6` |

### Autonomous Starting Poses
* **`RdFlTestAuto1`:** $(X: 56.0, Y: 8.0, \text{Heading}: 0°)$
* **`RdFlTestAuto2`:** $(X: 56.0, Y: 8.0)$, intended heading 90° (see Known Issues)

---

# Known Issues & TODOs
* **Measurements needed:**
  * `SubTurret.SHOOTER_HEIGHT_IN` (placeholder `0.0`)
  * `SubTurret.TARGET_HEIGHT_IN`
  * The Limelight mounting constants (`CAMERA_*`)
  * `SubIntake` motor direction
* **RdFlTestAuto2 heading:** it uses `PoseFactory.degrees()` but passes `Math.toRadians(90)`, so the heading is about 1.57° instead of 90°.
* **Pose not persisted:** TeleOp resets the follower pose to (0, 0, 0); the Auto end pose is not saved in `SubData`. The autos also don't set the team color (only `TestAutoInitializeTeam` does).
* **Cluster averaging:** `tx` is averaged over whichever tags in the cluster are visible, so the angle can jump a few degrees when a tag enters or leaves view.
* **Roll check:** confirm on the robot that upright tags report a Limelight roll near 0° (not ±180°). Otherwise every tag with a 3D pose is rejected.
* **Flywheel is open loop:** speed drops with battery voltage. Consider `setVelocity` with encoder ticks.
* **Duplicated constants:** cluster IDs and camera constants are copied in `TeleOPMain` and `TurretRotaterWithAprilTags`. Only `TeleOPMain` has `CAMERA_PITCH_DEGREES`.
* **Unused leftovers:** `SubLimelight` placeholder IDs, `SubTurret.isBlueTeam` (static, unused), and the empty `TurretRotTest` class.

---

# Style Guidelines

## Variables
Constants are to be formatted in all caps, with underscores "_" between words. (SCREAMING_SNAKE_CASE)

* Do: `THIS_IS_A_CONSTANT`
* Don't: `this_Is_A_Constant`, `ThisIsAConstant`, `thisISACONSTANT`, `THISISACONSTANT`, `thisIsAConstant`

Variables are to be formatted with the first letter of all words after the first word capitalized. (camelCase)
* Do: `thisIsAVariable`
* Don't: `THISISAVARIABLE`, `ThisIsAVariable`, `thisisavariable`, `this_Is_A_Variable`

## Comments
A single comment line may precede a logical block of code, where needed. Subsystem classes start with a `// Class description: ...` comment.

## Spacing
Code is to be separated into logical blocks. Use one blank line after each logical block. Two blank lines may be used to separate code of entirely different functions or a transition between modes (e.g. when switching between init code and the TeleOp loop).

```java
boolean example1 = false;
boolean example2 = false;
boolean example3 = false;

while (elapsedTime <= 5) {
    example1 = Math.random() < 0.5;
}
```

## Horizontal Alignment
Horizontal alignment may be used to align `=` characters in areas where at least three objects are being declared or assigned. (Optional)

```java
boolean example1   = false;
boolean isActiveR  = true;
boolean opticOn    = false;
```
