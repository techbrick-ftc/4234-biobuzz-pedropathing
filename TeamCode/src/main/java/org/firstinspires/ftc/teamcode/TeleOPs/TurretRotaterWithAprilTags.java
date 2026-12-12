package org.firstinspires.ftc.teamcode.TeleOPs;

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
import org.firstinspires.ftc.teamcode.SubSystems.SubTurret;

import java.util.ArrayList;
import java.util.List;

// Class description: Test OpMode that aims the turret at a named AprilTag cluster using a robot-mounted Limelight (rotation only), with joystick override and alliance switching.
@TeleOp(name = "Turret Rotater With AprilTags")
public class TurretRotaterWithAprilTags extends LinearOpMode {

    // Cluster names and the first tag ID of each cluster (parallel arrays); each cluster is TAGS_PER_CLUSTER consecutive 36h11 IDs.
    // Alliance is read from the first letter of the name: "R" = red, "B" = blue (same convention as the SDK cluster docs).
    private static final String[] CLUSTER_NAMES     = {"RED_SCORING", "RED_AUDIENCE", "BLUE_AUDIENCE", "BLUE_SCORING"};
    private static final int[]    CLUSTER_FIRST_IDS = {30,            34,             38,              42};
    private static final int      TAGS_PER_CLUSTER  = 4;

    // Limelight mounting, measured from the turret's rotation axis looking down on the robot
    // TODO: measure these on the robot
    private static final double CAMERA_FORWARD_OFFSET_IN = 0.0;  // camera lens distance in front of the turret axis
    private static final double CAMERA_LEFT_OFFSET_IN    = 0.0;  // camera lens distance left of the turret axis (negative = right)
    private static final double CAMERA_YAW_DEGREES       = 0.0;  // camera heading vs robot forward (positive = turned left)

    // Joystick magnitude above this overrides tracking with manual aiming
    private static final double STICK_DEADZONE = 0.2;

    // Fraction of the way the turret moves toward the computed angle per new camera frame (only filters jitter)
    private static final double SMOOTHING = 0.5;

    // Turret changes smaller than this (degrees) are ignored to prevent jitter
    private static final double TRACK_DEADBAND_DEGREES = 1.0;

    // Clusters rolled further than this (degrees) are upside down and not scorable
    private static final double ROLL_THRESHOLD_DEGREES = 90.0;

    // Frames older than this (ms) are ignored
    private static final long MAX_FRAME_AGE_MS = 100;

    private static final int APRILTAG_PIPELINE = 0;

    @Override
    public void runOpMode() {

        SubTurret turret = new SubTurret(hardwareMap);

        // Limelight is an Ethernet device named "limelight"; pipeline must be started before results are available
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        boolean isBlueTeam     = SubData.recallTeam();
        List<Integer> alliance = getAllianceClusters(isBlueTeam);
        int selectedIndex      = 0;

        boolean lastDpadLeft  = false;
        boolean lastDpadRight = false;
        long lastFrameStamp   = -1;

        turret.setTargetAngle(0);

        waitForStart();


        while (opModeIsActive()) {

            // X = blue alliance, B = red alliance (resets the cluster selection)
            if (gamepad1.x && !isBlueTeam) {
                isBlueTeam = true;
                SubData.setTeamColor(true);
                alliance      = getAllianceClusters(true);
                selectedIndex = 0;
            } else if (gamepad1.b && isBlueTeam) {
                isBlueTeam = false;
                SubData.setTeamColor(false);
                alliance      = getAllianceClusters(false);
                selectedIndex = 0;
            }

            // DPAD left/right cycles through the alliance's clusters
            boolean dpadLeft  = gamepad1.dpad_left;
            boolean dpadRight = gamepad1.dpad_right;

            if (dpadRight && !lastDpadRight) {
                selectedIndex = (selectedIndex + 1) % alliance.size();
            }
            if (dpadLeft && !lastDpadLeft) {
                selectedIndex = (selectedIndex - 1 + alliance.size()) % alliance.size();
            }

            lastDpadLeft  = dpadLeft;
            lastDpadRight = dpadRight;

            int clusterIndex = alliance.get(selectedIndex);

            // Only act on each camera frame once, and only if it is fresh
            LLResult result  = limelight.getLatestResult();
            boolean newFrame = result != null && result.getControlHubTimeStampNanos() != lastFrameStamp && result.getStaleness() < MAX_FRAME_AGE_MS;

            if (result != null) {
                lastFrameStamp = result.getControlHubTimeStampNanos();
            }

            ClusterReading target = findCluster(result, CLUSTER_FIRST_IDS[clusterIndex]);
            double clusterAngle   = (target != null) ? computeTurretAngle(target) : Double.NaN;

            double stickX = gamepad1.left_stick_x;
            double stickY = -gamepad1.left_stick_y;
            String mode;

            if (Math.hypot(stickX, stickY) > STICK_DEADZONE) {
                // Manual override: full left = +max, up = 0, full right = -max
                turret.setTargetAngle(Math.atan2(-stickX, stickY));
                mode = "MANUAL";
            } else if (target != null) {
                // Camera is fixed to the robot, so the cluster angle is absolute: ease toward it instead of accumulating corrections
                double currentAngle = turret.getTurretTargetAngle(AngleUnit.RADIANS);
                double change       = clusterAngle - currentAngle;

                if (newFrame && Math.abs(Math.toDegrees(change)) > TRACK_DEADBAND_DEGREES) {
                    turret.setTargetAngle(currentAngle + SMOOTHING * change);
                }

                mode = "TRACKING";
            } else {
                // Selected cluster not visible (or upside down): hold last angle
                mode = "SEARCHING (holding)";
            }

            telemetry.addLine("Gamepad 1 Controls -----------------------------");
            telemetry.addData("Mode", mode);
            telemetry.addData("Selected Cluster", "%s ([DPAD_LEFT/RIGHT] to change)", CLUSTER_NAMES[clusterIndex]);
            telemetry.addData("Alliance", isBlueTeam ? "BLUE ([B] for red)" : "RED ([X] for blue)");
            telemetry.addLine();
            telemetry.addLine("Info -----------------------------");
            telemetry.addData("Cluster Tags Visible", target != null ? target.tagCount + " / " + TAGS_PER_CLUSTER : "NO");
            telemetry.addData("Cluster Bearing (deg)", target != null ? String.format("%.1f", Math.toDegrees(clusterAngle)) : "N/A");
            telemetry.addData("Cluster Distance (in)", (target != null && target.has3d) ? String.format("%.1f", Math.hypot(target.forwardInches, target.rightInches)) : "N/A (no 3D pose)");
            telemetry.addData("Turret Target (deg)", "%.1f", turret.getTurretTargetAngle(AngleUnit.DEGREES));
            telemetry.update();
        }

        limelight.stop();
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

    // Averages the positions of every visible, right-side-up tag in the cluster starting at firstTagId, or returns null if none are visible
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

    // Converts a camera-space cluster position into the turret angle that points at it (radians, positive = left)
    private double computeTurretAngle(ClusterReading cluster) {
        double yaw = Math.toRadians(CAMERA_YAW_DEGREES);

        // No 3D pose from the pipeline: use the camera's horizontal angle (positive = right) with no parallax correction
        if (!cluster.has3d) {
            return yaw - Math.toRadians(cluster.txDegrees);
        }

        // Rotate from camera axes into robot axes (camera left = -right)
        double cameraLeft  = -cluster.rightInches;
        double robotForward = cluster.forwardInches * Math.cos(yaw) - cameraLeft * Math.sin(yaw);
        double robotLeft    = cluster.forwardInches * Math.sin(yaw) + cameraLeft * Math.cos(yaw);

        // Shift so the point is measured from the turret axis instead of the camera
        double forwardOfTurret = robotForward + CAMERA_FORWARD_OFFSET_IN;
        double leftOfTurret    = robotLeft + CAMERA_LEFT_OFFSET_IN;

        return Math.atan2(leftOfTurret, forwardOfTurret);
    }
}
