package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * The geometry behind the alignment commands. No hardware and no state, so it is all unit tested.
 *
 * <h2>Conventions (WPILib)</h2>
 *
 * <ul>
 *   <li>Field poses: blue-alliance origin, +X toward the red wall, +Y to the left, CCW positive.
 *   <li>An AprilTag's pose points OUT of its printed face, into the field. So "in front of the tag"
 *       is the tag's +X direction, and a robot facing the tag has heading = tag heading + 180°.
 *   <li>Limelight tx: POSITIVE = tag to the RIGHT of the crosshair. That is the opposite sign of a
 *       WPILib angle, which is positive to the LEFT.
 * </ul>
 */
public final class AlignMath {
  private AlignMath() {}

  /**
   * Where the robot should stand relative to a tag, described from the robot's point of view.
   *
   * @param forwardMeters    distance straight out from the tag face (positive = in front of it)
   * @param leftMeters       sideways shift, to the robot's LEFT while it faces the tag
   * @param headingOffset    extra rotation; zero means the robot's front faces the tag
   */
  public record TagOffset(double forwardMeters, double leftMeters, Rotation2d headingOffset) {
    public TagOffset {
      if (!Double.isFinite(forwardMeters) || !Double.isFinite(leftMeters) || headingOffset == null) {
        throw new IllegalArgumentException("TagOffset values must be finite");
      }
    }
  }

  /**
   * Converts a tag-relative offset into a blue-origin field pose for the robot center.
   *
   * <p>Facing the tag, the robot's left is the tag's -Y axis, hence the minus sign.
   */
  public static Pose2d tagRelativePose(Pose2d tagPose, TagOffset offset) {
    Transform2d tagToRobot =
        new Transform2d(
            offset.forwardMeters(),
            -offset.leftMeters(),
            Rotation2d.k180deg.plus(offset.headingOffset()));
    return tagPose.transformBy(tagToRobot);
  }

  /**
   * Same as {@link #tagRelativePose} but returns {@code null} (meaning "do not drive") when the tag
   * is unknown or the goal would put the robot closer than {@code minStandoffMeters} to the tag.
   */
  public static Pose2d safeTagRelativePose(
      Pose2d tagPose, TagOffset offset, double minStandoffMeters) {
    if (tagPose == null || offset == null) return null;
    Pose2d goal = tagRelativePose(tagPose, offset);
    double standoff = goal.getTranslation().getDistance(tagPose.getTranslation());
    return standoff + 1e-9 < minStandoffMeters ? null : goal;
  }

  /** Smallest signed angle (radians, -π..π) to turn from {@code current} to {@code goal}. */
  public static double headingErrorRadians(Rotation2d goal, Rotation2d current) {
    // Rotation2d.minus already wraps the result, so 179° vs -179° is a 2° error, not 358°.
    return goal.minus(current).getRadians();
  }

  /** The heading that points the robot's front at {@code target}. */
  public static Rotation2d headingToFace(Translation2d robot, Translation2d target) {
    return target.minus(robot).getAngle();
  }

  /**
   * Field-relative velocity for orbiting a point.
   *
   * @param robot             robot position
   * @param center            point being orbited (the tag)
   * @param outwardSpeed      radial speed, positive = away from the center (radius correction)
   * @param leftSpeed         sideways speed to the robot's LEFT while it faces the center.
   *                          Positive = clockwise around the center seen from above.
   * @return field-relative velocity (m/s), or zero if robot and center are on top of each other
   */
  public static Translation2d orbitVelocity(
      Translation2d robot, Translation2d center, double outwardSpeed, double leftSpeed) {
    Translation2d fromCenter = robot.minus(center);
    double distance = fromCenter.getNorm();
    if (distance < 1e-6) return Translation2d.kZero;
    Translation2d outward = fromCenter.div(distance);
    // Facing the center means facing -outward; the robot's left is that rotated +90°.
    Translation2d robotLeft = new Translation2d(outward.getY(), -outward.getX());
    return outward.times(outwardSpeed).plus(robotLeft.times(leftSpeed));
  }

  /**
   * Turn rate needed just to keep facing the center while sliding sideways at {@code leftSpeed}
   * around a circle of {@code radius}. Adding this as a feedforward means the heading PID only has
   * to correct small errors.
   */
  public static double orbitYawRateFeedforward(double leftSpeed, double radiusMeters) {
    if (!(radiusMeters > 1e-6)) return 0.0;
    return -leftSpeed / radiusMeters; // sliding left = clockwise orbit = clockwise (negative) turn
  }

  /**
   * Mirror a blue-alliance pose to the red side by rotating 180° about the field center. Correct
   * for rotationally symmetric fields; CHECK YOUR GAME MANUAL, some years are mirrored instead.
   */
  public static Pose2d flipToRed(Pose2d bluePose, double fieldLengthMeters, double fieldWidthMeters) {
    return new Pose2d(
        fieldLengthMeters - bluePose.getX(),
        fieldWidthMeters - bluePose.getY(),
        bluePose.getRotation().plus(Rotation2d.k180deg));
  }

  /**
   * Simulation helper: what tx (degrees) a forward-facing camera at the robot center would report
   * for a tag, or NaN if the camera could not see it (outside the field of view, too far, or
   * looking at the back of the tag).
   */
  public static double simulatedTxDegrees(
      Pose2d robot, Pose2d tag, double halfFovDegrees, double maxRangeMeters) {
    Translation2d robotToTag = tag.getTranslation().minus(robot.getTranslation());
    double distance = robotToTag.getNorm();
    if (distance < 1e-6 || distance > maxRangeMeters) return Double.NaN;
    // The tag's face points along its heading; the robot must be on that side to see it.
    Translation2d tagFacing = new Translation2d(1.0, tag.getRotation());
    if (tagFacing.getX() * -robotToTag.getX() + tagFacing.getY() * -robotToTag.getY() <= 0) {
      return Double.NaN;
    }
    double bearingLeftDeg = robotToTag.getAngle().minus(robot.getRotation()).getDegrees();
    if (Math.abs(bearingLeftDeg) > halfFovDegrees) return Double.NaN;
    return -bearingLeftDeg; // Limelight tx is positive to the right
  }
}
