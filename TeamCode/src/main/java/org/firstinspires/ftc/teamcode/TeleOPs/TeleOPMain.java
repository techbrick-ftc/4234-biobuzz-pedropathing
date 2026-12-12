package org.firstinspires.ftc.teamcode.TeleOPs;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.SubSystems.SubData;
import org.firstinspires.ftc.teamcode.SubSystems.SubDrivetrain;
import org.firstinspires.ftc.teamcode.SubSystems.SubTurret;
import org.firstinspires.ftc.teamcode.SubSystems.SubIntake;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "TeleOP Main")
public class TeleOPMain extends LinearOpMode {

    // Define constants
    final double DRIVE_DEFAULT_POWER = 1.0;
    final double TRIGGER_THRESHOLD   = 0.2;

    // Flywheel preset speeds (GP1 DPAD)
    final double FLYWHEEL_HIGH_RPM   = 6000;
    final double FLYWHEEL_MEDIUM_RPM = 4000;
    final double FLYWHEEL_LOW_RPM    = 3000;

    // Drive variables
    double drivePow = DRIVE_DEFAULT_POWER;
    String flywheelMode = "OFF";
    boolean fieldCentricActive = true;

    boolean previousStickReset = false;
    boolean previousBumpers = false;

    double xP;
    double yP;
    double rP;

    boolean isBlueTeam = SubData.isBlueTeam;

    // Field Information
    boolean seesawHumanPlayerSideIsUp = false;
    double targetX;
    double targetY;

    final double RED_HUMAN_PLAYER_SIDE_TARGET_X = 58.8;
    final double RED_OTHER_SIDE_TARGET_X = 58.8;
    final double RED_HUMAN_PLAYER_SIDE_TARGET_Y = 57.6;
    final double RED_OTHER_SIDE_TARGET_Y = 86.4;

    final double BLUE_HUMAN_PLAYER_SIDE_TARGET_X = 85.2;
    final double BLUE_OTHER_SIDE_TARGET_X = 85.2;
    final double BLUE_HUMAN_PLAYER_SIDE_TARGET_Y = 86.4;
    final double BLUE_OTHER_SIDE_TARGET_Y = 57.6;


    // AprilTag clusters: names and the first tag ID of each cluster (parallel arrays); each cluster is TAGS_PER_CLUSTER consecutive 36h11 IDs.
    // Alliance is read from the first letter of the name: "R" = red, "B" = blue.
    static final String[] CLUSTER_NAMES     = {"RED_SCORING", "RED_AUDIENCE", "BLUE_AUDIENCE", "BLUE_SCORING"};
    static final int[]    CLUSTER_FIRST_IDS = {30,            34,             38,              42};
    static final int      TAGS_PER_CLUSTER  = 4;

    // Limelight mounting, measured from the turret's rotation axis looking down on the robot
    // TODO: measure these on the robot (keep in sync with TurretRotaterWithAprilTags)
    static final double CAMERA_FORWARD_OFFSET_IN = 0.0;  // camera lens distance in front of the turret axis
    static final double CAMERA_LEFT_OFFSET_IN    = 0.0;  // camera lens distance left of the turret axis (negative = right)
    static final double CAMERA_YAW_DEGREES       = 0.0;  // camera heading vs robot forward (positive = turned left)
    static final double CAMERA_PITCH_DEGREES     = 0.0;  // camera tilt vs horizontal (positive = tilted up); TODO: measure (used with 3D poses)

    // Turret tracking tuning
    static final double SMOOTHING              = 0.5;    // fraction of the way toward the new cluster angle / distance per fresh camera frame
    static final double TRACK_DEADBAND_DEGREES = 1.0;    // turret changes smaller than this are ignored
    static final double ROLL_THRESHOLD_DEGREES = 90.0;   // clusters rolled further than this are upside down
    static final long   MAX_FRAME_AGE_MS       = 100;    // older camera frames are ignored
    static final long   TARGET_LOST_TIMEOUT_MS = 250;    // telemetry shows TRACKING this long after the last sighting, then HOLDING (turret always holds its aim)
    static final int    APRILTAG_PIPELINE      = 0;

    // Turret tracking state (last sighting is kept for telemetry so it doesn't flicker between camera frames)
    List<Integer> allianceClusters;
    int selectedClusterIndex = 0;
    boolean previousDpadLeft2  = false;
    boolean previousDpadRight2 = false;
    long lastFrameStamp        = -1;
    long lastTargetSeenMs      = -1;
    long previousLoopMs        = -1;
    ClusterReading lastCluster = null;
    double lastClusterAngle    = 0;
    double clusterDistance     = -1;    // smoothed horizontal distance from the turret axis (inches), -1 until the first 3D sighting


    // Declare drivetrain subsystem, turret, and follower
    SubDrivetrain drive = null;
    SubTurret turret = null;
    SubIntake intake = null;
    Follower follower = null;
    Limelight3A limelight = null;

    @Override
    public void runOpMode() throws InterruptedException {

        // Recall saved team color from SubData (persisted from Auto)
        isBlueTeam = SubData.recallTeam();
        allianceClusters = getAllianceClusters(isBlueTeam);

        // Initialize subsystems and localizer follower
        drive = new SubDrivetrain(hardwareMap, 0);
        turret = new SubTurret(hardwareMap);
        intake = new SubIntake(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        // Limelight (Ethernet device "limelight"); TeleOp still runs without it, turret just stays forward
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team Color Recalled", isBlueTeam ? "Blue" : "Red");
        if (limelight == null) {
            telemetry.addData("Limelight Warning", "No \"limelight\" found. Turret will stay forward.");
        }
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Power the turret servo facing forward; it then only moves toward the AprilTag cluster and holds when it is lost
        turret.setTargetAngle(0);

        while (opModeIsActive()) {

            // Update Pedro Pathing Pinpoint localizer frame
            follower.update();
            Pose robotPose = follower.pose();

            // Input Handling and Drivetrain

                // Joystick inputs
                xP = gamepad1.left_stick_x;
                yP = -gamepad1.left_stick_y;
                rP = gamepad1.right_stick_x;

                // Flywheel presets (GP1 DPAD; the flywheel stays off until one is pressed, DPAD right turns it off)
                if (gamepad1.dpad_up) {
                    flywheelMode = "HIGH";
                    turret.setTargetRPM(FLYWHEEL_HIGH_RPM);
                } else if (gamepad1.dpad_left) {
                    flywheelMode = "MEDIUM";
                    turret.setTargetRPM(FLYWHEEL_MEDIUM_RPM);
                } else if (gamepad1.dpad_down) {
                    flywheelMode = "LOW";
                    turret.setTargetRPM(FLYWHEEL_LOW_RPM);
                } else if (gamepad1.dpad_right) {
                    flywheelMode = "OFF";
                    turret.setTargetRPM(0);
                }

                // Reset heading / recalibrate IMU (both stick buttons pressed edge detection)
                boolean currentStickReset = gamepad1.left_stick_button && gamepad1.right_stick_button;
                if (currentStickReset && !previousStickReset) {
                    drive.resetHeading();
                }
                previousStickReset = currentStickReset;


                // Field / robot centric toggle (both bumpers pressed edge detection)
                boolean currentBumpers = gamepad2.left_bumper && gamepad2.right_bumper;
                if (currentBumpers && !previousBumpers) {
                    fieldCentricActive = !fieldCentricActive;
                }
                previousBumpers = currentBumpers;


                // Heading lock toggle (X button edge detection)
                if (gamepad1.xWasPressed()) {
                    drive.setHeadingLock(!drive.isHeadingLockEnabled());
                }

                // Seesaw Toggle (B / Y)
                if (gamepad1.b) {
                    seesawHumanPlayerSideIsUp = false;
                } else if (gamepad1.y) {
                    seesawHumanPlayerSideIsUp = true;
                }

                // Team Color Toggle (GP2 B / X); also resets the AprilTag cluster selection
                if (gamepad2.b && isBlueTeam) {
                    isBlueTeam = false;
                    SubData.setTeamColor(false);
                    allianceClusters     = getAllianceClusters(false);
                    selectedClusterIndex = 0;
                } else if (gamepad2.x && !isBlueTeam) {
                    isBlueTeam = true;
                    SubData.setTeamColor(true);
                    allianceClusters     = getAllianceClusters(true);
                    selectedClusterIndex = 0;
                }

                // AprilTag cluster selection (GP2 DPAD left / right edge detection)
                boolean currentDpadLeft2  = gamepad2.dpad_left;
                boolean currentDpadRight2 = gamepad2.dpad_right;
                if (currentDpadRight2 && !previousDpadRight2) {
                    selectedClusterIndex = (selectedClusterIndex + 1) % allianceClusters.size();
                }
                if (currentDpadLeft2 && !previousDpadLeft2) {
                    selectedClusterIndex = (selectedClusterIndex - 1 + allianceClusters.size()) % allianceClusters.size();
                }
                previousDpadLeft2  = currentDpadLeft2;
                previousDpadRight2 = currentDpadRight2;

                // Intake Toggle (outtake has precedent for fail-safing)
                if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                    intake.setPower(-1);
                } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
                    intake.setPower(1);
                } else {
                    intake.setPower(0);
                }

                // Fire hold (GP1 right bumper runs the lifter while held; releasing stops it)
                boolean firing = gamepad1.right_bumper;
                if (firing) {
                    intake.fire();
                } else {
                    intake.stopFire();
                }

                // Throat servos disabled (uncomment with SubTurret's throat code to restore)
                // Throat hold (GP1 left bumper closes the throat while held; releasing opens it again)
                // boolean throatClosed = gamepad1.left_bumper;
                // if (throatClosed) {
                //     turret.ContractDynamic();
                // } else {
                //     turret.ExtendDynamic();
                // }

                // Allows adjustment of positions on-the-fly in case of gear slippage. Be cautious when using.
                // if (gamepad2.dpadUpWasPressed()) {
                //     turret.incThroatPos(0.06);
                // } else if (gamepad2.dpadDownWasPressed()) {
                //     turret.incThroatPos(0.06);
                // }


                // Drive execution
                drive.drive(xP, yP, rP, drivePow, fieldCentricActive);

                // Odometry goal coordinates (telemetry only; the turret and flywheel are driven by the Limelight)
                if (isBlueTeam) {
                    if (seesawHumanPlayerSideIsUp) {
                        targetX = BLUE_HUMAN_PLAYER_SIDE_TARGET_X;
                        targetY = BLUE_HUMAN_PLAYER_SIDE_TARGET_Y;
                    } else {
                        targetX = BLUE_OTHER_SIDE_TARGET_X;
                        targetY = BLUE_OTHER_SIDE_TARGET_Y;
                    }
                } else {
                    if (seesawHumanPlayerSideIsUp) {
                        targetX = RED_HUMAN_PLAYER_SIDE_TARGET_X;
                        targetY = RED_HUMAN_PLAYER_SIDE_TARGET_Y;
                    } else {
                        targetX = RED_OTHER_SIDE_TARGET_X;
                        targetY = RED_OTHER_SIDE_TARGET_Y;
                    }
                }


            // AprilTag Turret Tracking (Limelight only; the turret servo is commanded only here)

                int clusterIndex = allianceClusters.get(selectedClusterIndex);
                long nowMs       = System.currentTimeMillis();
                long loopTimeMs  = (previousLoopMs < 0) ? 0 : nowMs - previousLoopMs;
                previousLoopMs   = nowMs;

                // Only act on each camera frame once, and only if it is fresh; stale frames count as not seen
                LLResult result  = (limelight != null) ? limelight.getLatestResult() : null;
                boolean newFrame = result != null && result.getControlHubTimeStampNanos() != lastFrameStamp && result.getStaleness() < MAX_FRAME_AGE_MS;
                if (result != null) {
                    lastFrameStamp = result.getControlHubTimeStampNanos();
                }

                ClusterReading cluster = newFrame ? findCluster(result, CLUSTER_FIRST_IDS[clusterIndex]) : null;

                // Ease toward the cluster on each fresh sighting; otherwise hold the current aim and flywheel speed
                if (cluster != null) {
                    lastTargetSeenMs = nowMs;
                    lastCluster      = cluster;
                    lastClusterAngle = computeTurretAngle(cluster);

                    double currentAngle = turret.getTurretTargetAngle(AngleUnit.RADIANS);
                    double change       = lastClusterAngle - currentAngle;

                    if (Math.abs(Math.toDegrees(change)) > TRACK_DEADBAND_DEGREES) {
                        turret.setTargetAngle(currentAngle + SMOOTHING * change);
                    }

                    // Cluster distance for telemetry (needs a 3D pose from the pipeline); flywheel speed now comes from the GP1 DPAD presets
                    if (cluster.has3d) {
                        double distance = computeTurretDistance(cluster);
                        clusterDistance = (clusterDistance < 0) ? distance : clusterDistance + SMOOTHING * (distance - clusterDistance);
                        // turret.setFlywheelFromDistance(clusterDistance);
                    }
                }

                boolean tracking = lastTargetSeenMs >= 0 && nowMs - lastTargetSeenMs <= TARGET_LOST_TIMEOUT_MS;


            // Telemetry

                // Gamepad 1 Controls
                telemetry.addLine("Gamepad 1 Controls -----------------------------");
                telemetry.addData("Flywheel", "%s ([DPAD_U] high, [DPAD_L] medium, [DPAD_D] low, [DPAD_R] off)", flywheelMode);
                // telemetry.addData("Throat", throatClosed ? "CLOSED (release [LB] to open)" : "OPEN (hold [LB] to close)");
                telemetry.addData("Fire", firing ? "FIRING (release [RB] to stop)" : "OFF (hold [RB] to fire)");
                telemetry.addLine();

                // Gamepad 2 Controls
                telemetry.addLine("Gamepad 2 Controls -----------------------------");
                telemetry.addData("Field Centric", fieldCentricActive ? "ON ([GP2 LB+RB] to disable)" : "OFF ([GP2 LB+RB] to enable)");
                telemetry.addData("Team Color", isBlueTeam ? "Blue. Press [GP2 B] for Red." : "Red. Press [GP2 X] for Blue");
                telemetry.addData("Target Cluster", "%s ([GP2 DPAD_L/R] to change)", CLUSTER_NAMES[clusterIndex]);
                telemetry.addLine();

                // Information
                telemetry.addLine("Info -----------------------------");
                telemetry.addData("Seesaw", seesawHumanPlayerSideIsUp ? "Human player side up. Press [B] to change" : "Human player side down. Press [Y] to change");
                telemetry.addData("Robot Pose X", "%.2f", robotPose.x());
                telemetry.addData("Robot Pose Y", "%.2f", robotPose.y());
                telemetry.addData("Robot Heading (deg)", "%.2f", Math.toDegrees(robotPose.heading()));
                telemetry.addData("Target Pose", "X: %.1f, Y: %.1f", targetX, targetY);
                telemetry.addData("Turret Mode", limelight == null ? "NO LIMELIGHT (holding forward)" : (tracking ? "TRACKING" : "HOLDING"));
                telemetry.addData("Cluster Tags Visible", (tracking && lastCluster != null) ? lastCluster.tagCount + " / " + TAGS_PER_CLUSTER : "NO");
                telemetry.addData("Cluster Bearing (deg)", (tracking && lastCluster != null) ? String.format("%.1f", Math.toDegrees(lastClusterAngle)) : "N/A");
                telemetry.addData("Cluster Distance (in)", clusterDistance >= 0 ? String.format("%.1f", clusterDistance) : "N/A (needs 3D pose)");
                telemetry.addData("Turret Target Angle (deg)", "%.2f", turret.getTurretTargetAngle(AngleUnit.DEGREES));
                telemetry.addData("Flywheel Target RPM", "%.0f", turret.getFlywheelTargetRPM());
                telemetry.addData("Raw Heading (radians)", drive.getPinpoint().getHeading(AngleUnit.RADIANS));
                telemetry.addData("Drive Power Multiplier", drivePow);
                telemetry.addData("Loop Time (ms)", loopTimeMs);

                telemetry.update();
        }

        if (limelight != null) {
            limelight.stop();
        }
    }


    // Returns the indices into CLUSTER_NAMES that belong to the given alliance ("B" = blue, "R" = red)
    private List<Integer> getAllianceClusters(boolean isBlueTeam) {
        List<Integer> indices = new ArrayList<>();
        String prefix         = isBlueTeam ? "B" : "R";

        for (int i = 0; i < CLUSTER_NAMES.length; i++) {
            if (CLUSTER_NAMES[i].toUpperCase().startsWith(prefix)) {
                indices.add(i);
            }
        }

        return indices;
    }

    // Cluster reading averaged over its visible, right-side-up tags.
    // txDegrees (positive = right) is always available; the 3D position (inches, camera axes) only exists if the Limelight pipeline sends 3D poses.
    private static class ClusterReading {
        final double txDegrees;
        final boolean has3d;
        final double forwardInches;
        final double rightInches;
        final double downInches;
        final int tagCount;

        ClusterReading(double txDegrees, boolean has3d, double forwardInches, double rightInches, double downInches, int tagCount) {
            this.txDegrees     = txDegrees;
            this.has3d         = has3d;
            this.forwardInches = forwardInches;
            this.rightInches   = rightInches;
            this.downInches    = downInches;
            this.tagCount      = tagCount;
        }
    }

    // Averages every visible, right-side-up tag in the cluster starting at firstTagId, or returns null if none are visible
    private ClusterReading findCluster(LLResult result, int firstTagId) {
        if (result == null || !result.isValid() || result.getFiducialResults() == null) {
            return null;
        }

        double txSum      = 0;
        double forwardSum = 0;
        double rightSum   = 0;
        double downSum    = 0;
        int tagCount      = 0;
        int count3d       = 0;

        for (LLResultTypes.FiducialResult detection : result.getFiducialResults()) {
            int id = detection.getFiducialId();

            if (id >= firstTagId && id < firstTagId + TAGS_PER_CLUSTER) {
                Pose3D pose = detection.getTargetPoseCameraSpace();

                // Limelight camera space: x = right, y = down, z = forward (meters); a forward distance <= 0 means the pipeline sent no 3D pose
                Position position = (pose != null) ? pose.getPosition().toUnit(DistanceUnit.INCH) : null;
                boolean pose3d    = position != null && position.z > 0;

                // Orientation is only meaningful with a real 3D pose
                if (pose3d && Math.abs(pose.getOrientation().getRoll(AngleUnit.DEGREES)) >= ROLL_THRESHOLD_DEGREES) {
                    continue;
                }

                txSum += detection.getTargetXDegrees();
                tagCount++;

                if (pose3d) {
                    forwardSum += position.z;
                    rightSum   += position.x;
                    downSum    += position.y;
                    count3d++;
                }
            }
        }

        if (tagCount == 0) {
            return null;
        }

        boolean has3d = count3d > 0;

        return new ClusterReading(txSum / tagCount, has3d, has3d ? forwardSum / count3d : 0, has3d ? rightSum / count3d : 0, has3d ? downSum / count3d : 0, tagCount);
    }

    // Converts a camera-space cluster reading into the turret angle that points at it (radians, positive = left)
    private double computeTurretAngle(ClusterReading cluster) {

        // No 3D pose from the pipeline: use the camera's horizontal angle (positive = right) with no parallax correction
        if (!cluster.has3d) {
            return Math.toRadians(CAMERA_YAW_DEGREES) - Math.toRadians(cluster.txDegrees);
        }

        double[] position = toTurretFrame(cluster);
        return Math.atan2(position[1], position[0]);
    }

    // Horizontal distance (inches) from the turret axis to a cluster that has a 3D pose
    private double computeTurretDistance(ClusterReading cluster) {
        double[] position = toTurretFrame(cluster);
        return Math.hypot(position[0], position[1]);
    }

    // Converts a 3D cluster reading into its level position from the turret axis: {inches forward, inches left}
    private double[] toTurretFrame(ClusterReading cluster) {
        double yaw   = Math.toRadians(CAMERA_YAW_DEGREES);
        double pitch = Math.toRadians(CAMERA_PITCH_DEGREES);

        // Remove the camera tilt so forward is level with the floor (camera y points down)
        double cameraForward = cluster.forwardInches * Math.cos(pitch) + cluster.downInches * Math.sin(pitch);
        double cameraLeft    = -cluster.rightInches;

        // Rotate from camera axes into robot axes
        double robotForward = cameraForward * Math.cos(yaw) - cameraLeft * Math.sin(yaw);
        double robotLeft    = cameraForward * Math.sin(yaw) + cameraLeft * Math.cos(yaw);

        // Shift so the point is measured from the turret axis instead of the camera
        return new double[] {robotForward + CAMERA_FORWARD_OFFSET_IN, robotLeft + CAMERA_LEFT_OFFSET_IN};
    }
}

// Developed by Team 4234
