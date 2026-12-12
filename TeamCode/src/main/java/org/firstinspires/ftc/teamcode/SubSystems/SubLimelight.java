package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

// Class description: Limelight 3A (Ethernet) AprilTag cluster recognition and targeting for autonomous and teleop aiming.
public class SubLimelight {

    // Constants for cluster targeting and rotation math
    public static final double KP                     = 0.4;
    public static final double MAX_TURN_SPEED         = 0.7;
    public static final double ROLL_THRESHOLD_DEGREES = 90.0;
    public static final int    APRILTAG_PIPELINE      = 0;

    // TODO: fill in the real 2026-2027 cluster AprilTag IDs for each alliance
    public static final int[] RED_CLUSTER_IDS  = {4, 5, 6};
    public static final int[] BLUE_CLUSTER_IDS = {1, 2, 3};

    private final Limelight3A limelight;
    public Telemetry telemetry;
    public boolean isBlueTeam;


    public SubLimelight(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.isBlueTeam = SubData.recallTeam();

        // Safely retrieve the Limelight (Ethernet device named "limelight") or fall back gracefully if missing
        Limelight3A device = null;
        try {
            device = hardwareMap.get(Limelight3A.class, "limelight");
        } catch (Exception e) {
            if (telemetry != null) {
                telemetry.addData("SubLimelight Warning", "No Limelight named \"limelight\" found in HardwareMap configuration.");
            }
        }

        limelight = device;

        // Select the AprilTag pipeline and begin polling (getLatestResult() returns null until start() is called)
        if (limelight != null) {
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
            limelight.start();
        }
    }


    // Checks whether a tag ID belongs to the given alliance's cluster
    private boolean isAllianceId(int id, boolean isBlueTeam) {
        int[] ids = isBlueTeam ? BLUE_CLUSTER_IDS : RED_CLUSTER_IDS;

        for (int clusterId : ids) {
            if (clusterId == id) {
                return true;
            }
        }

        return false;
    }

    // Returns the latest valid Limelight result, or null if unavailable
    private LLResult getValidResult() {
        if (limelight == null) {
            return null;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return null;
        }

        return result;
    }


    // Evaluates whether a fiducial detection is a scorable cluster matching alliance color and orientation
    public boolean isTargetableCluster(LLResultTypes.FiducialResult detection, boolean isBlueTeam) {
        if (detection == null || !isAllianceId(detection.getFiducialId(), isBlueTeam)) {
            return false;
        }

        // Check if cluster roll pose is right-side up (|roll| < 90 deg)
        Pose3D pose = detection.getTargetPoseCameraSpace();
        if (pose == null) {
            return false;
        }

        double rollDeg = pose.getOrientation().getRoll(AngleUnit.DEGREES);

        return Math.abs(rollDeg) < ROLL_THRESHOLD_DEGREES;
    }

    // Overload for isTargetableCluster using SubData alliance selection
    public boolean isTargetableCluster(LLResultTypes.FiducialResult detection) {
        isBlueTeam = SubData.recallTeam();
        return isTargetableCluster(detection, isBlueTeam);
    }


    // Selects the targetable AprilTag cluster closest to the camera center (minimal absolute horizontal offset)
    public LLResultTypes.FiducialResult getBestClusterDetection(boolean isBlueTeam) {
        LLResult result = getValidResult();

        if (result == null) {
            return null;
        }

        List<LLResultTypes.FiducialResult> currentDetections = result.getFiducialResults();

        if (currentDetections == null || currentDetections.isEmpty()) {
            return null;
        }

        LLResultTypes.FiducialResult bestDetection = null;
        double minOffsetMagnitude                  = Double.MAX_VALUE;

        // Find scorable cluster with smallest horizontal offset magnitude
        for (LLResultTypes.FiducialResult detection : currentDetections) {
            if (isTargetableCluster(detection, isBlueTeam)) {
                double offsetMag = Math.abs(detection.getTargetXDegrees());
                if (offsetMag < minOffsetMagnitude) {
                    minOffsetMagnitude = offsetMag;
                    bestDetection      = detection;
                }
            }
        }

        return bestDetection;
    }

    // Overload for getBestClusterDetection using SubData alliance selection
    public LLResultTypes.FiducialResult getBestClusterDetection() {
        isBlueTeam = SubData.recallTeam();
        return getBestClusterDetection(isBlueTeam);
    }


    // Selects the targetable AprilTag cluster with a specific ID (null if that cluster is not currently visible)
    public LLResultTypes.FiducialResult getClusterDetectionById(int clusterId, boolean isBlueTeam) {
        LLResult result = getValidResult();

        if (result == null || result.getFiducialResults() == null) {
            return null;
        }

        for (LLResultTypes.FiducialResult detection : result.getFiducialResults()) {
            if (detection.getFiducialId() == clusterId && isTargetableCluster(detection, isBlueTeam)) {
                return detection;
            }
        }

        return null;
    }


    // Returns bearing in radians to the best targetable AprilTag cluster (positive = target is to the right)
    public double getClusterBearing(boolean isBlueTeam) {
        LLResultTypes.FiducialResult cluster = getBestClusterDetection(isBlueTeam);
        if (cluster == null) {
            return Double.NaN;
        }

        return Math.toRadians(cluster.getTargetXDegrees());
    }

    // Overload for getClusterBearing using SubData alliance selection
    public double getClusterBearing() {
        isBlueTeam = SubData.recallTeam();
        return getClusterBearing(isBlueTeam);
    }


    // Returns ground range in inches to the best targetable AprilTag cluster
    public double getClusterRange(boolean isBlueTeam) {
        LLResultTypes.FiducialResult cluster = getBestClusterDetection(isBlueTeam);
        if (cluster == null || cluster.getTargetPoseCameraSpace() == null) {
            return Double.NaN;
        }

        // Camera space: x = right, z = forward (meters)
        double xMeters = cluster.getTargetPoseCameraSpace().getPosition().x;
        double zMeters = cluster.getTargetPoseCameraSpace().getPosition().z;

        return DistanceUnit.METER.toInches(Math.hypot(xMeters, zMeters));
    }

    // Overload for getClusterRange using SubData alliance selection
    public double getClusterRange() {
        isBlueTeam = SubData.recallTeam();
        return getClusterRange(isBlueTeam);
    }


    // Calculates rotation correction power to align heading toward targetable AprilTag cluster
    public double getRotationCorrection(boolean isBlueTeam) {
        double bearing = getClusterBearing(isBlueTeam);

        if (Double.isNaN(bearing)) {
            return Double.NaN;
        } else {
            double rotation = KP * bearing;
            return Math.max(-MAX_TURN_SPEED, Math.min(MAX_TURN_SPEED, rotation));
        }
    }

    // Overload for getRotationCorrection using SubData alliance selection
    public double getRotationCorrection() {
        isBlueTeam = SubData.recallTeam();
        return getRotationCorrection(isBlueTeam);
    }


    // Displays detailed cluster telemetry on Driver Station
    public void telemetryClusters(boolean isBlueTeam) {
        if (telemetry == null) {
            return;
        }

        if (limelight == null) {
            telemetry.addLine("=== Limelight Cluster Vision ===");
            telemetry.addLine("Status: Limelight not connected/configured");
            return;
        }

        LLResult result                                  = getValidResult();
        int totalDetections                              = (result != null && result.getFiducialResults() != null) ? result.getFiducialResults().size() : 0;
        LLResultTypes.FiducialResult bestTarget          = getBestClusterDetection(isBlueTeam);

        telemetry.addLine("=== Limelight Cluster Vision ===");
        telemetry.addData("Alliance Color", isBlueTeam ? "BLUE" : "RED");
        telemetry.addData("Total Detections", totalDetections);

        if (bestTarget != null && bestTarget.getTargetPoseCameraSpace() != null) {
            double rollDeg = bestTarget.getTargetPoseCameraSpace().getOrientation().getRoll(AngleUnit.DEGREES);

            telemetry.addData("Target Cluster ID", bestTarget.getFiducialId());
            telemetry.addData("Bearing (deg)", "%.2f", bestTarget.getTargetXDegrees());
            telemetry.addData("Range (inch)", "%.2f", getClusterRange(isBlueTeam));
            telemetry.addData("Roll (deg)", "%.2f", rollDeg);
            telemetry.addData("Steer Power", "%.3f", getRotationCorrection(isBlueTeam));
        } else {
            telemetry.addLine("Status: No targetable cluster detected");
        }
    }

    // Overload for telemetryClusters using SubData alliance selection
    public void telemetryClusters() {
        isBlueTeam = SubData.recallTeam();
        telemetryClusters(isBlueTeam);
    }


    // Shutdown Limelight polling
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

}
