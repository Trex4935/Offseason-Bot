package frc.robot.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.Constants.VisionConstants;

/**
 * Decides whether a MegaTag2 pose is safe to hand to the CTRE pose estimator. Pure math, no
 * hardware, so every rule is unit tested.
 */
public final class VisionMeasurementFilter {
  private VisionMeasurementFilter() {}

  /**
   * @return {@code null} if the measurement should be used, otherwise a short human-readable reason
   *     it was rejected (published to the dashboard).
   */
  public static String rejectReason(
      Pose2d visionPose,
      double timestampSeconds,
      int tagCount,
      double avgTagDistanceMeters,
      double nowSeconds,
      double lastAcceptedTimestampSeconds,
      Pose2d currentEstimate,
      double yawRateRadPerSec,
      boolean headingKnown) {
    // MegaTag2 uses the heading WE send it. If our heading is unknown its answer is meaningless.
    if (!headingKnown) return "Field heading not known yet";
    if (!Double.isFinite(yawRateRadPerSec)
        || Math.abs(yawRateRadPerSec) > VisionConstants.kMaxYawRateRadPerSec) {
      return "Spinning too fast";
    }
    if (tagCount <= 0 || visionPose == null) return "No tags";
    if (!Double.isFinite(visionPose.getX())
        || !Double.isFinite(visionPose.getY())
        || (visionPose.getX() == 0 && visionPose.getY() == 0)) { // Limelight sends 0,0 for "no pose"
      return "Invalid pose";
    }
    if (!Double.isFinite(avgTagDistanceMeters)
        || avgTagDistanceMeters <= 0
        || avgTagDistanceMeters >= VisionConstants.kMaxTagDistanceMeters) {
      return "Tags too far";
    }
    double age = nowSeconds - timestampSeconds;
    if (!Double.isFinite(timestampSeconds)
        || timestampSeconds <= 0
        || age > VisionConstants.kMaxMeasurementAgeSeconds
        || age < -0.05) {
      return "Stale or future timestamp";
    }
    if (timestampSeconds <= lastAcceptedTimestampSeconds) return "Duplicate frame";
    if (currentEstimate != null
        && currentEstimate.getTranslation().getDistance(visionPose.getTranslation())
            > VisionConstants.kMaxPoseJumpMeters) {
      return "Pose jump too large";
    }
    return null;
  }

  /**
   * Standard deviations for an accepted measurement: farther tags and fewer tags = less trust.
   * Heading std dev is huge because MegaTag2's heading is just our own gyro heading echoed back.
   */
  public static Matrix<N3, N1> stdDevs(double avgTagDistanceMeters, int tagCount) {
    double xy = VisionConstants.kXyStdDevPerMeter * avgTagDistanceMeters / Math.max(1, tagCount);
    return VecBuilder.fill(xy, xy, 9_999_999);
  }
}
