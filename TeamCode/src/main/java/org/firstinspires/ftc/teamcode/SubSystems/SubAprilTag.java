/* package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.lang.reflect.Field;
import java.util.List;

// Class description: AprilTag cluster recognition and targeting for autonomous and teleop aiming.
public class SubAprilTag {

    // Constants for cluster targeting and rotation math
    public static final double KP                     = 0.4;
    public static final double MAX_TURN_SPEED         = 0.7;
    public static final double ROLL_THRESHOLD_DEGREES = 90.0;

    private final VisionPortal visionPortal;
    private final AprilTagProcessor aprilTag;
    public Telemetry telemetry;
    public boolean isBlueTeam;


    public SubAprilTag(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.isBlueTeam = SubData.recallTeam();

        // Set up AprilTag processor outputting distance in inches and angles in radians
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
                .build();

        // Safely retrieve Webcam hardware device or fallback gracefully if missing
        WebcamName webcam = null;
        try {
            webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
        } catch (Exception e) {
            List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
            if (!webcams.isEmpty()) {
                webcam = webcams.get(0);
            }
        }

        if (webcam != null) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = null;
            if (telemetry != null) {
                telemetry.addData("SubAprilTag Warning", "No WebcamName found in HardwareMap configuration.");
            }
        }
    }


    // Evaluates whether an AprilTag detection is a scorable cluster matching alliance color and orientation
    public boolean isTargetableCluster(AprilTagDetection detection, boolean isBlueTeam) {
        if (detection == null || detection.ftcPose == null || detection.metadata == null || detection.metadata.name == null) {
            return false;
        }

        // Check if cluster name matches current alliance color
        String clusterName      = detection.metadata.name.toUpperCase();
        boolean allianceMatches = isBlueTeam ? (clusterName.startsWith("B") || clusterName.startsWith("BLUE"))
                                             : (clusterName.startsWith("R") || clusterName.startsWith("RED"));

        if (!allianceMatches) {
            return false;
        }

        // Check if cluster roll pose is right-side up (|roll| < 90 deg)
        double rollDeg = Math.toDegrees(detection.ftcPose.roll);

        return Math.abs(rollDeg) < ROLL_THRESHOLD_DEGREES;
    }

    // Overload for isTargetableCluster using SubData alliance selection
    public boolean isTargetableCluster(AprilTagDetection detection) {
        isBlueTeam = SubData.recallTeam();
        return isTargetableCluster(detection, isBlueTeam);
    }


    // Selects the targetable AprilTag cluster closest to the camera center (minimal absolute bearing)
    public AprilTagDetection getBestClusterDetection(boolean isBlueTeam) {
        if (aprilTag == null) {
            return null;
        }

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        if (currentDetections == null || currentDetections.isEmpty()) {
            return null;
        }

        AprilTagDetection bestDetection = null;
        double minBearingMagnitude      = Double.MAX_VALUE;

        // Find scorable cluster with smallest bearing angle magnitude
        for (AprilTagDetection detection : currentDetections) {
            if (isTargetableCluster(detection, isBlueTeam)) {
                double bearingMag = Math.abs(detection.ftcPose.bearing);
                if (bearingMag < minBearingMagnitude) {
                    minBearingMagnitude = bearingMag;
                    bestDetection       = detection;
                }
            }
        }

        return bestDetection;
    }

    // Overload for getBestClusterDetection using SubData alliance selection
    public AprilTagDetection getBestClusterDetection() {
        isBlueTeam = SubData.recallTeam();
        return getBestClusterDetection(isBlueTeam);
    }


    // Returns bearing in radians to the best targetable AprilTag cluster
    public double getClusterBearing(boolean isBlueTeam) {
        AprilTagDetection cluster = getBestClusterDetection(isBlueTeam);
        if (cluster == null || cluster.ftcPose == null) {
            return Double.NaN;
        }

        return cluster.ftcPose.bearing;
    }

    // Overload for getClusterBearing using SubData alliance selection
    public double getClusterBearing() {
        isBlueTeam = SubData.recallTeam();
        return getClusterBearing(isBlueTeam);
    }


    // Returns range in inches to the best targetable AprilTag cluster
    public double getClusterRange(boolean isBlueTeam) {
        AprilTagDetection cluster = getBestClusterDetection(isBlueTeam);
        if (cluster == null || cluster.ftcPose == null) {
            return Double.NaN;
        }

        return cluster.ftcPose.range;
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


    // Legacy method: get horizontal bearing offset for a specific single AprilTag ID
    public Double getOffsetX(int tagID) {
        if (aprilTag == null) {
            return Double.NaN;
        }

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        if (currentDetections == null || currentDetections.isEmpty()) {
            return Double.NaN;
        }

        for (AprilTagDetection detection : currentDetections) {
            if (detection != null && detection.id == tagID && detection.ftcPose != null) {
                return detection.ftcPose.bearing;
            }
        }

        return Double.NaN;
    }

    public Double getOffsetX(double tagID) {
        return getOffsetX((int) tagID);
    }

    // Legacy method: converts specific single tag ID offset into rotation correction
    public double getRotationCorrection(int tagID) {
        double offset = getOffsetX(tagID);

        if (Double.isNaN(offset)) {
            return Double.NaN;
        } else {
            double rotation = KP * offset;
            return Math.max(-MAX_TURN_SPEED, Math.min(MAX_TURN_SPEED, rotation));
        }
    }

    public double getRotationCorrection(double tagID) {
        return getRotationCorrection((int) tagID);
    }


    // Safely reads percentClusterFound field from SDK 12 AprilTagClusterDetection objects via reflection
    public double getPercentClusterFound(AprilTagDetection detection) {
        if (detection == null) {
            return 0.0;
        }

        try {
            Field field = detection.getClass().getField("percentClusterFound");
            return field.getDouble(detection);
        } catch (Exception e) {
            return 100.0;
        }
    }


    // Displays detailed cluster telemetry on Driver Station
    public void telemetryAprilTagClusters(boolean isBlueTeam) {
        if (telemetry == null) {
            return;
        }

        if (visionPortal == null || aprilTag == null) {
            telemetry.addLine("=== AprilTag Cluster Vision ===");
            telemetry.addLine("Status: VisionPortal camera not connected/configured");
            return;
        }

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        int totalDetections                       = (currentDetections != null) ? currentDetections.size() : 0;
        AprilTagDetection bestTarget              = getBestClusterDetection(isBlueTeam);

        telemetry.addLine("=== AprilTag Cluster Vision ===");
        telemetry.addData("Alliance Color", isBlueTeam ? "BLUE" : "RED");
        telemetry.addData("Total Detections", totalDetections);

        if (bestTarget != null && bestTarget.ftcPose != null) {
            double rollDeg      = Math.toDegrees(bestTarget.ftcPose.roll);
            double percentFound = getPercentClusterFound(bestTarget);

            telemetry.addData("Target Cluster", (bestTarget.metadata != null && bestTarget.metadata.name != null) ? bestTarget.metadata.name : "ID " + bestTarget.id);
            telemetry.addData("Percent Found", "%.1f%%", percentFound);
            telemetry.addData("Bearing (deg)", "%.2f", Math.toDegrees(bestTarget.ftcPose.bearing));
            telemetry.addData("Range (inch)", "%.2f", bestTarget.ftcPose.range);
            telemetry.addData("Roll (deg)", "%.2f", rollDeg);
            telemetry.addData("Steer Power", "%.3f", getRotationCorrection(isBlueTeam));
        } else {
            telemetry.addLine("Status: No targetable cluster detected");
        }
    }

    // Overload for telemetryAprilTagClusters using SubData alliance selection
    public void telemetryAprilTagClusters() {
        isBlueTeam = SubData.recallTeam();
        telemetryAprilTagClusters(isBlueTeam);
    }


    // Shutdown vision portal stream
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

}
*/