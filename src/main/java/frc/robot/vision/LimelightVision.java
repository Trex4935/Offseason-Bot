package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.vision.LimelightHelpers.PoseEstimate;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

/**
 * Reads one or more Limelights and feeds the CTRE pose estimator. Every loop it:
 *
 * <ol>
 *   <li>Sends the robot heading to each Limelight (MegaTag2 needs it).
 *   <li>Records which tags each camera sees ({@link TagObservation}s, for aiming).
 *   <li>Seeds the pose once from a stable MegaTag1 solve, if the heading is not known yet.
 *   <li>Filters MegaTag2 poses and passes good ones to {@code drivetrain.addVisionMeasurement}.
 * </ol>
 *
 * Commands only READ from this class, so they do not need to require it.
 *
 * <p>In simulation there is no camera: tag sightings are faked from the simulated pose and the
 * field map, and the (perfect) simulated odometry is treated as trusted.
 */
public class LimelightVision extends SubsystemBase {
  private final CommandSwerveDrivetrain drivetrain;
  private final String[] cameras;
  private final AprilTagFieldLayout fieldLayout;
  private final boolean simulated = RobotBase.isSimulation();

  private final Map<Integer, TagObservation> latestByTag = new HashMap<>();
  private final Map<String, Double> lastAcceptedTimestamp = new HashMap<>();
  private final BootstrapStability bootstrap = new BootstrapStability();

  private boolean headingKnown;
  private double headingKnownSinceSeconds = Double.NEGATIVE_INFINITY;
  private double lastAcceptedPoseSeconds = Double.NEGATIVE_INFINITY;
  private double lastBootstrapTimestamp = Double.NEGATIVE_INFINITY;
  private int imuMode = -1;
  private long acceptedCount;
  private long rejectedCount;

  /**
   * @param drivetrain the existing Tuner X drivetrain
   * @param cameraNames Limelight hostnames, e.g. {@code VisionConstants.kLimelightNames}
   */
  public LimelightVision(CommandSwerveDrivetrain drivetrain, String... cameraNames) {
    this.drivetrain = drivetrain;
    this.cameras = cameraNames.clone();
    this.fieldLayout = loadFieldLayout(VisionConstants.kFieldLayoutFile);
    if (simulated) markHeadingKnown();
  }

  // ======================= What commands use =======================

  /** True when the pose estimate has been confirmed by vision recently enough to navigate by. */
  public boolean isPoseTrusted() {
    if (simulated) return true;
    return headingKnown
        && Timer.getFPGATimestamp() - lastAcceptedPoseSeconds
            <= VisionConstants.kTrustedPoseTimeoutSeconds;
  }

  /** True once the robot's field heading is known (seeded by vision or by {@link #markHeadingKnown}). */
  public boolean isHeadingKnown() {
    return headingKnown;
  }

  /** All fresh tag sightings from every camera (newest per tag ID). */
  public List<TagObservation> getFreshObservations() {
    double now = Timer.getFPGATimestamp();
    List<TagObservation> fresh = new ArrayList<>();
    for (TagObservation o : latestByTag.values()) {
      if (o.isFresh(now, VisionConstants.kTargetTimeoutSeconds)) fresh.add(o);
    }
    return Collections.unmodifiableList(fresh);
  }

  /** The fresh sighting of one tag, if any camera sees it right now. */
  public Optional<TagObservation> getObservation(int tagId) {
    return getFreshObservations().stream().filter(o -> o.id() == tagId).findFirst();
  }

  public boolean hasTarget(int tagId) {
    return getObservation(tagId).isPresent();
  }

  /** A tag's floor-projected field pose from the field map; empty if the map lacks that tag. */
  public Optional<Pose2d> getTagPose(int tagId) {
    if (fieldLayout == null) return Optional.empty();
    return fieldLayout.getTagPose(tagId).map(p -> p.toPose2d());
  }

  /** The loaded field map, or null if it failed to load. */
  public AprilTagFieldLayout getFieldLayout() {
    return fieldLayout;
  }

  /**
   * Tell vision the gyro heading is already correct in field coordinates, e.g. right after
   * autonomous resets the pose to a known starting position.
   */
  public void markHeadingKnown() {
    headingKnown = true;
    headingKnownSinceSeconds = Timer.getFPGATimestamp();
  }

  /** Forget the heading and allow MegaTag1 to seed the pose again (robot must be still). */
  public void requestReseed() {
    headingKnown = simulated;
    bootstrap.reset();
  }

  // ======================= Loop =======================

  @Override
  public void periodic() {
    var state = drivetrain.getState();
    double now = Timer.getFPGATimestamp();

    if (simulated) {
      updateSimulatedObservations(state.Pose, now);
    } else {
      updateImuMode(now);
      for (String camera : cameras) {
        // MegaTag2 needs our blue-origin heading BEFORE it solves the next frame.
        LimelightHelpers.SetRobotOrientation(
            camera,
            state.Pose.getRotation().getDegrees(),
            Math.toDegrees(state.Speeds.omegaRadiansPerSecond),
            0, 0, 0, 0);
        readTagObservations(camera, now);
      }
      if (!headingKnown && VisionConstants.kSeedPoseFromMegaTag1) {
        trySeedFromMegaTag1(state.Speeds.vxMetersPerSecond, state.Speeds.vyMetersPerSecond,
            state.Speeds.omegaRadiansPerSecond, now);
      }
      for (String camera : cameras) {
        fuseMegaTag2(camera, state.Pose, state.Speeds.omegaRadiansPerSecond, now);
      }
    }

    SmartDashboard.putBoolean("Vision/HeadingKnown", headingKnown);
    SmartDashboard.putBoolean("Vision/PoseTrusted", isPoseTrusted());
    SmartDashboard.putNumber("Vision/AcceptedCount", acceptedCount);
    SmartDashboard.putNumber("Vision/RejectedCount", rejectedCount);
    SmartDashboard.putNumber("Vision/VisibleTagCount", getFreshObservations().size());
    SmartDashboard.putNumber("Vision/LimelightIMUMode", imuMode);
  }

  // ======================= Acquisition =======================

  /** Reads the "rawfiducials" array: 7 numbers per tag [id, txnc, tync, ta, distCam, distRobot, ambiguity]. */
  private void readTagObservations(String camera, double now) {
    TimestampedDoubleArray raw =
        LimelightHelpers.getLimelightDoubleArrayEntry(camera, "rawfiducials").getAtomic();
    double[] v = raw.value;
    if (v == null || v.length == 0 || v.length % 7 != 0 || raw.timestamp <= 0) return;
    double latencyMs =
        LimelightHelpers.getLatency_Pipeline(camera) + LimelightHelpers.getLatency_Capture(camera);
    // NetworkTables timestamps are microseconds on the FPGA clock on a roboRIO.
    double captureTime = raw.timestamp / 1e6 - latencyMs / 1000.0;
    for (int i = 0; i < v.length; i += 7) {
      record(new TagObservation((int) v[i], v[i + 1], v[i + 2], v[i + 4], captureTime, camera), now);
    }
  }

  private void record(TagObservation o, double now) {
    if (!o.isFresh(now, VisionConstants.kTargetTimeoutSeconds)) return;
    TagObservation previous = latestByTag.get(o.id());
    if (previous == null || o.timestampSeconds() >= previous.timestampSeconds()) {
      latestByTag.put(o.id(), o);
    }
  }

  private void updateSimulatedObservations(Pose2d robotPose, double now) {
    if (fieldLayout == null) return;
    for (AprilTag tag : fieldLayout.getTags()) {
      double tx = AlignMath.simulatedTxDegrees(robotPose, tag.pose.toPose2d(),
          VisionConstants.kSimCameraHalfFovDegrees, VisionConstants.kSimCameraMaxRangeMeters);
      if (Double.isFinite(tx)) {
        double distance = robotPose.getTranslation().getDistance(tag.pose.toPose2d().getTranslation());
        record(new TagObservation(tag.ID, tx, 0.0, distance, now, "sim"), now);
      }
    }
  }

  // ======================= Pose fusion =======================

  /** Use MegaTag1 (which solves heading on its own) once, to give MegaTag2 a correct heading. */
  private void trySeedFromMegaTag1(double vx, double vy, double omega, double now) {
    for (String camera : cameras) {
      PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(camera);
      if (mt1 == null || mt1.pose == null || mt1.tagCount <= 0
          || mt1.timestampSeconds <= lastBootstrapTimestamp) {
        continue;
      }
      double ambiguity = 1.0;
      if (mt1.rawFiducials != null && mt1.rawFiducials.length > 0) {
        ambiguity = 0.0;
        for (var f : mt1.rawFiducials) ambiguity = Math.max(ambiguity, f.ambiguity);
      }
      int frames = bootstrap.observe(mt1.pose, mt1.timestampSeconds, now, mt1.tagCount,
          ambiguity, mt1.avgTagDist, Math.hypot(vx, vy), omega);
      lastBootstrapTimestamp = mt1.timestampSeconds;
      SmartDashboard.putNumber("Vision/Seed/StableFrames", frames);
      if (frames >= bootstrap.requiredFrames(mt1.tagCount)) {
        drivetrain.resetPose(mt1.pose);
        markHeadingKnown();
        bootstrap.reset();
        SmartDashboard.putString("Vision/Seed/Source", camera + " MegaTag1 x" + mt1.tagCount);
        return;
      }
    }
  }

  private void fuseMegaTag2(String camera, Pose2d currentPose, double yawRate, double now) {
    PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(camera);
    if (mt2 == null) {
      reject(camera, "No data");
      return;
    }
    String reason = VisionMeasurementFilter.rejectReason(mt2.pose, mt2.timestampSeconds,
        mt2.tagCount, mt2.avgTagDist, now, lastAcceptedTimestamp.getOrDefault(camera, 0.0),
        currentPose, yawRate, headingKnown);
    if (reason != null) {
      reject(camera, reason);
      return;
    }
    // Limelight timestamps are FPGA time. The Tuner X CommandSwerveDrivetrain override converts
    // FPGA time to CTRE time (Utils.fpgaToCurrentTime), so pass it through unchanged.
    drivetrain.addVisionMeasurement(mt2.pose, mt2.timestampSeconds,
        VisionMeasurementFilter.stdDevs(mt2.avgTagDist, mt2.tagCount));
    lastAcceptedTimestamp.put(camera, mt2.timestampSeconds);
    lastAcceptedPoseSeconds = now;
    acceptedCount++;
    SmartDashboard.putString("Vision/" + camera + "/Status", "Accepted");
  }

  private void reject(String camera, String reason) {
    rejectedCount++;
    SmartDashboard.putString("Vision/" + camera + "/Status", reason);
  }

  /**
   * Limelight 4 only. Mode 1 = the camera's IMU copies our heading (while disabled or just after
   * seeding). Mode 4 = it uses its own IMU, gently corrected by ours (while driving).
   */
  private void updateImuMode(double now) {
    String imuCamera = VisionConstants.kImuLimelightName;
    if (imuCamera == null || imuCamera.isEmpty()) return;
    boolean settling = now - headingKnownSinceSeconds < 0.5;
    int desired = (DriverStation.isDisabled() || !headingKnown || settling) ? 1 : 4;
    if (desired != imuMode) {
      LimelightHelpers.SetIMUMode(imuCamera, desired);
      if (desired == 4) LimelightHelpers.SetIMUAssistAlpha(imuCamera, VisionConstants.kImuAssistAlpha);
      imuMode = desired;
    }
  }

  private static AprilTagFieldLayout loadFieldLayout(String deployFile) {
    try {
      AprilTagFieldLayout layout =
          (deployFile == null || deployFile.isBlank())
              ? AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)
              : new AprilTagFieldLayout(Filesystem.getDeployDirectory().toPath().resolve(deployFile));
      SmartDashboard.putString("Vision/FieldMap", "Loaded " + layout.getTags().size() + " tags");
      return layout;
    } catch (Exception e) {
      // No map = no tag poses = tag-relative commands simply refuse to move.
      DriverStation.reportError("Vision: could not load field layout '" + deployFile + "'", false);
      SmartDashboard.putString("Vision/FieldMap", "MISSING " + deployFile);
      return null;
    }
  }
}
