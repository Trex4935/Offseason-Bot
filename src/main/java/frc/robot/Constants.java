// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  /**
   * Everything the portable {@code frc.robot.vision} package needs. Copy this whole class into
   * another robot's Constants.java, then change the camera names, tag IDs, offsets and gains.
   *
   * <p>Units: meters, radians, seconds unless the name says otherwise. Field poses use WPILib's
   * blue-alliance origin (+X toward the red wall, +Y left, counter-clockwise positive).
   */
  public static class VisionConstants {
    // ---------------- Cameras ----------------
    /** Limelight hostnames exactly as shown in the Limelight web UI (no ".local"). */
    public static final String[] kLimelightNames = {"limelight-bow", "limelight-intake"};
    /** Name of a Limelight 4 whose built-in IMU should be managed, or "" if none. */
    public static final String kImuLimelightName = "limelight-bow";
    /** LL4 IMU assist strength used in IMU mode 4 (internal IMU + external assist). */
    public static final double kImuAssistAlpha = 0.001;

    // ---------------- Field map ----------------
    /**
     * AprilTag layout JSON in src/main/deploy. Leave "" to use WPILib's built-in field for the
     * current season. It must describe the same tags as the .fmap uploaded to the Limelight.
     */
    public static final String kFieldLayoutFile = "hallway-28.json";
    /** Tag used by the example bindings in RobotContainer. */
    public static final int kTrainingTagId = 28;

    // ---------------- Pose fusion (MegaTag2 -> CTRE pose estimator) ----------------
    /** Reject a camera frame older than this. */
    public static final double kMaxMeasurementAgeSeconds = 0.5;
    /** Reject frames whose average tag distance is at least this far. */
    public static final double kMaxTagDistanceMeters = 5.0;
    /** MegaTag2 relies on the gyro; reject frames while spinning faster than this. */
    public static final double kMaxYawRateRadPerSec = 2 * Math.PI;
    /** Reject a frame that disagrees with the current estimate by more than this. */
    public static final double kMaxPoseJumpMeters = 2.5;
    /** XY standard deviation = this * average tag distance / tag count. Bigger = trust less. */
    public static final double kXyStdDevPerMeter = 0.1;
    /** Commands treat the pose as trusted only if vision was accepted this recently. */
    public static final double kTrustedPoseTimeoutSeconds = 0.5;
    /** Seed the robot pose once from a stable MegaTag1 solve while the robot is still. */
    public static final boolean kSeedPoseFromMegaTag1 = true;

    // ---------------- Target observations (tx / ty) ----------------
    /** A tag sighting older than this counts as "target lost". */
    public static final double kTargetTimeoutSeconds = 0.25;
    /** Simulation only: fake camera field of view (half-angle) and range. */
    public static final double kSimCameraHalfFovDegrees = 29.8;
    public static final double kSimCameraMaxRangeMeters = 6.0;

    // ---------------- Tag lock (driver translates, robot aims) ----------------
    /** (rad/s) per radian of camera tx error. */
    public static final double kTagLockP = 2.0;
    public static final double kTagLockD = 0.05;
    public static final double kTagLockMaxOmegaRadPerSec = 1.0;

    // ---------------- Drive to pose ----------------
    /** (m/s) per meter of distance error. */
    public static final double kDriveP = 0.8;
    public static final double kDriveD = 0.02;
    public static final double kHeadingP = 2.0;
    public static final double kHeadingD = 0.04;
    public static final double kDriveMaxSpeedMetersPerSec = 0.5;
    public static final double kDriveMaxOmegaRadPerSec = 0.8;
    public static final double kPositionToleranceMeters = 0.08;
    public static final double kHeadingToleranceRadians = Math.toRadians(4);

    public static final double kTagGoalForwardMeters = 1.0;
    public static final double kTagGoalLeftMeters = 0.0;
    public static final double kTagGoalHeadingOffsetRadians = 0.0;
    public static final double kMinTagStandoffMeters = Math.hypot(0.84 / 2, 0.84 / 2) + 0.15;

    public static final double kOrbitRadiusMeters = 1.0;
    public static final double kOrbitMinRadiusMeters = kMinTagStandoffMeters;
    public static final double kOrbitMaxSpeedMetersPerSec = 0.5;
    public static final double kOrbitRadialP = 1.0;
    public static final double kOrbitRadialD = 0.02;
    public static final double kOrbitMaxRadialSpeedMetersPerSec = 0.3;
  }
}
