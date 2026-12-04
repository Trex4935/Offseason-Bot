package frc.robot.vision;

/**
 * One AprilTag seen by one camera in one frame.
 *
 * @param id              AprilTag ID
 * @param txDegrees       horizontal angle from the camera center to the tag. Limelight convention:
 *                        POSITIVE = tag is to the RIGHT of center.
 * @param tyDegrees       vertical angle, positive = up
 * @param distanceMeters  camera-reported distance to the tag (NaN if unknown)
 * @param timestampSeconds FPGA time when the image was captured (latency already removed)
 * @param camera          which Limelight saw it
 */
public record TagObservation(
    int id,
    double txDegrees,
    double tyDegrees,
    double distanceMeters,
    double timestampSeconds,
    String camera) {

  /** True if this sighting is recent enough to act on, and its numbers are usable. */
  public boolean isFresh(double nowSeconds, double timeoutSeconds) {
    double age = nowSeconds - timestampSeconds;
    return id > 0
        && Double.isFinite(txDegrees)
        && Double.isFinite(timestampSeconds)
        && age <= timeoutSeconds
        && age >= -0.05; // small allowance for clock jitter; anything further "in the future" is bad data
  }
}
