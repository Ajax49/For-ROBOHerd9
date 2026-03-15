package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class HubTagVision {

    public record HubCenterEstimate(
        Translation2d robotToHubCenter,
        double averageVisibleTagDistanceMeters,
        int visibleHubTagCount,
        double estimateSpreadMeters
    ) {
        public static final HubCenterEstimate EMPTY =
            new HubCenterEstimate(null, Double.NaN, 0, Double.NaN);

        public boolean isValid() {
            return robotToHubCenter != null
                && Double.isFinite(robotToHubCenter.getX())
                && Double.isFinite(robotToHubCenter.getY())
                && robotToHubCenter.getNorm() > 1e-6;
        }

        public double distanceMeters() {
            return isValid() ? robotToHubCenter.getNorm() : Double.NaN;
        }

        public double centerErrorDeg() {
            if (!isValid()) {
                return Double.NaN;
            }

            return -Math.toDegrees(Math.atan2(robotToHubCenter.getY(), robotToHubCenter.getX()));
        }

        public double robotSpaceX() {
            return isValid() ? robotToHubCenter.getX() : Double.NaN;
        }

        public double robotSpaceY() {
            return isValid() ? robotToHubCenter.getY() : Double.NaN;
        }

        public boolean poseBasedEstimate() {
            return isValid();
        }
    }

    private HubTagVision() {}

    public static HubCenterEstimate estimateCurrentAllianceHubCenterRobotSpace(String limelightName) {
        return estimateHubCenterRobotSpace(limelightName, FieldGeometry.getFuelHubAllTagIds());
    }

    public static HubCenterEstimate estimateHubCenterRobotSpace(String limelightName, int[] hubTagIds) {
        if (!LimelightHelpers.getTV(limelightName)) {
            return HubCenterEstimate.EMPTY;
        }

        Translation2d[] centerEstimatesByTag = new Translation2d[hubTagIds.length];
        double[] tagDistancesByTag = new double[hubTagIds.length];
        double[] areasByTag = new double[hubTagIds.length];
        java.util.Arrays.fill(tagDistancesByTag, Double.NaN);
        java.util.Arrays.fill(areasByTag, Double.NEGATIVE_INFINITY);

        LimelightHelpers.LimelightResults results = LimelightHelpers.getLatestResults(limelightName);
        for (LimelightHelpers.LimelightTarget_Fiducial fiducial : results.targets_Fiducials) {
            int tagId = (int) Math.round(fiducial.fiducialID);
            int hubTagIndex = getTagIndex(hubTagIds, tagId);
            if (hubTagIndex < 0) {
                continue;
            }

            Pose2d tagPoseRobotSpace = fiducial.getTargetPose_RobotSpace2D();
            Translation2d robotToTag = tagPoseRobotSpace.getTranslation();
            if (!isFinite(robotToTag)) {
                continue;
            }

            Translation2d tagToHubCenter = FieldGeometry.getFuelHubCenterOffsetFromTagFrame(tagId)
                .orElse(null);
            if (tagToHubCenter == null) {
                continue;
            }

            Translation2d robotToHubCenter =
                robotToTag.plus(tagToHubCenter.rotateBy(tagPoseRobotSpace.getRotation()));
            if (!isFinite(robotToHubCenter)) {
                continue;
            }

            double tagArea =
                Double.isFinite(fiducial.ta) && fiducial.ta > 0.0
                    ? fiducial.ta
                    : 1.0;

            if (centerEstimatesByTag[hubTagIndex] == null || tagArea > areasByTag[hubTagIndex]) {
                centerEstimatesByTag[hubTagIndex] = robotToHubCenter;
                tagDistancesByTag[hubTagIndex] = robotToTag.getNorm();
                areasByTag[hubTagIndex] = tagArea;
            }
        }

        int visibleHubTagCount = 0;
        double totalWeight = 0.0;
        double weightedX = 0.0;
        double weightedY = 0.0;
        double totalTagDistance = 0.0;

        for (int i = 0; i < centerEstimatesByTag.length; i++) {
            Translation2d centerEstimate = centerEstimatesByTag[i];
            if (centerEstimate == null) {
                continue;
            }

            double weight = areasByTag[i] > 0.0 ? areasByTag[i] : 1.0;
            totalWeight += weight;
            weightedX += centerEstimate.getX() * weight;
            weightedY += centerEstimate.getY() * weight;
            totalTagDistance += tagDistancesByTag[i];
            visibleHubTagCount++;
        }

        if (visibleHubTagCount == 0 || totalWeight <= 0.0) {
            return HubCenterEstimate.EMPTY;
        }

        Translation2d averagedRobotToHubCenter =
            new Translation2d(weightedX / totalWeight, weightedY / totalWeight);
        if (!isFinite(averagedRobotToHubCenter)) {
            return HubCenterEstimate.EMPTY;
        }

        double weightedSquaredError = 0.0;
        for (int i = 0; i < centerEstimatesByTag.length; i++) {
            Translation2d centerEstimate = centerEstimatesByTag[i];
            if (centerEstimate == null) {
                continue;
            }

            double weight = areasByTag[i] > 0.0 ? areasByTag[i] : 1.0;
            double dx = centerEstimate.getX() - averagedRobotToHubCenter.getX();
            double dy = centerEstimate.getY() - averagedRobotToHubCenter.getY();
            weightedSquaredError += weight * ((dx * dx) + (dy * dy));
        }

        return new HubCenterEstimate(
            averagedRobotToHubCenter,
            totalTagDistance / visibleHubTagCount,
            visibleHubTagCount,
            Math.sqrt(weightedSquaredError / totalWeight)
        );
    }

    private static int getTagIndex(int[] tagIds, int targetTagId) {
        for (int i = 0; i < tagIds.length; i++) {
            if (tagIds[i] == targetTagId) {
                return i;
            }
        }

        return -1;
    }

    private static boolean isFinite(Translation2d translation) {
        return translation != null
            && Double.isFinite(translation.getX())
            && Double.isFinite(translation.getY())
            && translation.getNorm() > 1e-6;
    }
}
