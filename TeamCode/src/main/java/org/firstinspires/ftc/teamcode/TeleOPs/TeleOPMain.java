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
    final double DRIVE_SLOW_POWER    = 0.6;
    final double DRIVE_CRAWL_POWER   = 0.3;

    // Drive variables
    boolean slowMode = false;
    double drivePow = DRIVE_DEFAULT_POWER;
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

    final double TARGET_HEIGHT_GLOBAL = 34; // TODO: Measure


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

    // Turret tracking tuning
    static final double SMOOTHING              = 0.5;    // fraction of the way toward the cluster angle per new camera frame
    static final double TRACK_DEADBAND_DEGREES = 1.0;    // turret changes smaller than this are ignored
    static final double ROLL_THRESHOLD_DEGREES = 90.0;   // clusters rolled further than this are upside down
    static final long   MAX_FRAME_AGE_MS       = 100;    // older camera frames are ignored
    static final long   TARGET_LOST_TIMEOUT_MS = 250;    // how long to hold aim after losing the cluster before facing forward
    static final int    APRILTAG_PIPELINE      = 0;

    // Turret tracking state
    List<Integer> allianceClusters;
    int selectedClusterIndex = 0;
    boolean previousDpadLeft2  = false;
    boolean previousDpadRight2 = false;
    long lastFrameStamp        = -1;
    long lastTargetSeenMs      = -1;
    double visionTurretAngle   = 0;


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

        while (opModeIsActive()) {

            // Update Pedro Pathing Pinpoint localizer frame
            follower.update();
            Pose robotPose = follower.pose();

            // Input Handling and Drivetrain

                // Joystick inputs
                xP = gamepad1.left_stick_x;
                yP = -gamepad1.left_stick_y;
                rP = gamepad1.right_stick_x;

                // Slow mode toggles
                if (gamepad1.dpad_up) {
                    slowMode = false;
                    drivePow = DRIVE_DEFAULT_POWER;
                } else if (gamepad1.dpad_left || gamepad1.dpad_right) {
                    slowMode = true;
                    drivePow = DRIVE_SLOW_POWER;
                } else if (gamepad1.dpad_down) {
                    slowMode = true;
                    drivePow = DRIVE_CRAWL_POWER;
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
                if (gamepad1.right_trigger > 0.1) {
                    intake.setPower(-1);
                } else if (gamepad1.left_trigger > 0.1) {
                    intake.setPower(1);
                } else {
                    intake.setPower(0);
                }


                // Drive execution
                drive.drive(xP, yP, rP, drivePow, fieldCentricActive);

                // Turret and Flywheel target coordinates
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

                // Update flywheel (and odometry turret angle, overridden below) using current robot pose and target coordinates
                turret.Set(
                    robotPose.x(),
                    robotPose.y(),
                    robotPose.heading(),
                    targetX,
                    targetY
                );


            // AprilTag Turret Tracking

                int clusterIndex = allianceClusters.get(selectedClusterIndex);
                long nowMs       = System.currentTimeMillis();

                // Only act on each camera frame once, and only if it is fresh
                LLResult result  = (limelight != null) ? limelight.getLatestResult() : null;
                boolean newFrame = result != null && result.getControlHubTimeStampNanos() != lastFrameStamp && result.getStaleness() < MAX_FRAME_AGE_MS;
                if (result != null) {
                    lastFrameStamp = result.getControlHubTimeStampNanos();
                }

                ClusterReading cluster = findCluster(result, CLUSTER_FIRST_IDS[clusterIndex]);
                double clusterAngle    = (cluster != null) ? computeTurretAngle(cluster) : Double.NaN;

                // Ease toward the cluster when visible; face forward once it has been lost for TARGET_LOST_TIMEOUT_MS
                if (cluster != null) {
                    lastTargetSeenMs = nowMs;
                    double change    = clusterAngle - visionTurretAngle;

                    if (newFrame && Math.abs(Math.toDegrees(change)) > TRACK_DEADBAND_DEGREES) {
                        visionTurretAngle += SMOOTHING * change;
                    }
                } else if (lastTargetSeenMs < 0 || nowMs - lastTargetSeenMs > TARGET_LOST_TIMEOUT_MS) {
                    visionTurretAngle = 0;
                }

                boolean tracking = lastTargetSeenMs >= 0 && nowMs - lastTargetSeenMs <= TARGET_LOST_TIMEOUT_MS;
                turret.setTargetAngle(visionTurretAngle);


            // Telemetry

                // Gamepad 1 Controls
                telemetry.addLine("Gamepad 1 Controls -----------------------------");
                telemetry.addData("Slow Mode", slowMode ? "ON ([DPAD_UP] to disable)" : "OFF ([DPAD_R/L/D] to enable)");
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
                telemetry.addData("Turret Mode", limelight == null ? "FORWARD (no Limelight)" : (tracking ? "TRACKING" : "FORWARD"));
                telemetry.addData("Cluster Tags Visible", cluster != null ? cluster.tagCount + " / " + TAGS_PER_CLUSTER : "NO");
                telemetry.addData("Cluster Bearing (deg)", cluster != null ? String.format("%.1f", Math.toDegrees(clusterAngle)) : "N/A");
                telemetry.addData("Cluster Distance (in)", (cluster != null && cluster.has3d) ? String.format("%.1f", Math.hypot(cluster.forwardInches, cluster.rightInches)) : "N/A");
                telemetry.addData("Turret Target Angle (deg)", "%.2f", turret.getTurretTargetAngle(AngleUnit.DEGREES));
                telemetry.addData("Raw Heading (radians)", drive.getRawImu());
                telemetry.addData("Drive Power Multiplier", drivePow);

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
    // txDegrees (positive = right) is always available; the 3D position (inches, viewed from above) only exists if the Limelight pipeline sends 3D poses.
    private static class ClusterReading {
        final double txDegrees;
        final boolean has3d;
        final double forwardInches;
        final double rightInches;
        final int tagCount;

        ClusterReading(double txDegrees, boolean has3d, double forwardInches, double rightInches, int tagCount) {
            this.txDegrees     = txDegrees;
            this.has3d         = has3d;
            this.forwardInches = forwardInches;
            this.rightInches   = rightInches;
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
        int tagCount      = 0;
        int count3d       = 0;

        for (LLResultTypes.FiducialResult detection : result.getFiducialResults()) {
            int id = detection.getFiducialId();

            if (id >= firstTagId && id < firstTagId + TAGS_PER_CLUSTER) {
                Pose3D pose = detection.getTargetPoseCameraSpace();

                // Limelight camera space: x = right, z = forward (meters); a forward distance <= 0 means the pipeline sent no 3D pose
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
                    count3d++;
                }
            }
        }

        if (tagCount == 0) {
            return null;
        }

        boolean has3d = count3d > 0;

        return new ClusterReading(txSum / tagCount, has3d, has3d ? forwardSum / count3d : 0, has3d ? rightSum / count3d : 0, tagCount);
    }

    // Converts a camera-space cluster reading into the turret angle that points at it (radians, positive = left)
    private double computeTurretAngle(ClusterReading cluster) {
        double yaw = Math.toRadians(CAMERA_YAW_DEGREES);

        // No 3D pose from the pipeline: use the camera's horizontal angle (positive = right) with no parallax correction
        if (!cluster.has3d) {
            return yaw - Math.toRadians(cluster.txDegrees);
        }

        // Rotate from camera axes into robot axes (camera left = -right)
        double cameraLeft   = -cluster.rightInches;
        double robotForward = cluster.forwardInches * Math.cos(yaw) - cameraLeft * Math.sin(yaw);
        double robotLeft    = cluster.forwardInches * Math.sin(yaw) + cameraLeft * Math.cos(yaw);

        // Shift so the point is measured from the turret axis instead of the camera
        double forwardOfTurret = robotForward + CAMERA_FORWARD_OFFSET_IN;
        double leftOfTurret    = robotLeft + CAMERA_LEFT_OFFSET_IN;

        return Math.atan2(leftOfTurret, forwardOfTurret);
    }
}

// Developed by Team 4234
