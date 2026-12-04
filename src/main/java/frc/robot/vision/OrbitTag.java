package frc.robot.vision;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Circles an AprilTag at a fixed distance while always facing it. The driver's stick slides the
 * robot left/right around the circle; the command holds the radius and the heading.
 *
 * <p>Needs a trusted field pose (camera angles alone cannot measure the radius). If the pose stops
 * being trusted or the tag is unknown, the robot holds still.
 */
public class OrbitTag extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final Supplier<Pose2d> centerSupplier;
  private final BooleanSupplier poseTrusted;
  private final DoubleSupplier leftSpeed;
  private final double requestedRadius;
  private double radius;
  private final PIDController radiusPid =
      new PIDController(VisionConstants.kOrbitRadialP, 0, VisionConstants.kOrbitRadialD);
  private final PIDController headingPid =
      new PIDController(VisionConstants.kHeadingP, 0, VisionConstants.kHeadingD);
  private final SwerveRequest.FieldCentric request =
      new SwerveRequest.FieldCentric().withForwardPerspective(ForwardPerspectiveValue.BlueAlliance);

  /**
   * @param centerSupplier field pose of the tag to orbit; {@code null} = unknown, hold still
   * @param poseTrusted    e.g. {@code vision::isPoseTrusted}
   * @param radiusMeters   orbit radius; 0 or less = keep the distance the robot started at
   * @param leftSpeed      driver input (m/s): positive slides to the robot's left while it faces
   *                       the tag (clockwise around the tag seen from above)
   */
  public OrbitTag(CommandSwerveDrivetrain drivetrain, Supplier<Pose2d> centerSupplier,
      BooleanSupplier poseTrusted, double radiusMeters, DoubleSupplier leftSpeed) {
    this.drivetrain = drivetrain;
    this.centerSupplier = centerSupplier;
    this.poseTrusted = poseTrusted;
    this.requestedRadius = radiusMeters;
    this.leftSpeed = leftSpeed;
    headingPid.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    radiusPid.reset();
    headingPid.reset();
    radius = requestedRadius > 0 ? Math.max(requestedRadius, VisionConstants.kOrbitMinRadiusMeters)
        : Double.NaN; // captured on the first valid loop
  }

  @Override
  public void execute() {
    Pose2d center = centerSupplier.get();
    Pose2d robot = drivetrain.getState().Pose;
    if (center == null || !poseTrusted.getAsBoolean()) {
      SmartDashboard.putString("Vision/Orbit/Status", center == null ? "No tag pose" : "Pose not trusted");
      stop();
      return;
    }
    double distance = robot.getTranslation().getDistance(center.getTranslation());
    if (Double.isNaN(radius)) radius = Math.max(distance, VisionConstants.kOrbitMinRadiusMeters);
    SmartDashboard.putString("Vision/Orbit/Status", "Orbiting");
    SmartDashboard.putNumber("Vision/Orbit/RadiusError", distance - radius);

    double outward = MathUtil.clamp(radiusPid.calculate(distance, radius),
        -VisionConstants.kOrbitMaxRadialSpeedMetersPerSec,
        VisionConstants.kOrbitMaxRadialSpeedMetersPerSec);
    double left = MathUtil.clamp(leftSpeed.getAsDouble(),
        -VisionConstants.kOrbitMaxSpeedMetersPerSec, VisionConstants.kOrbitMaxSpeedMetersPerSec);
    Translation2d velocity =
        AlignMath.orbitVelocity(robot.getTranslation(), center.getTranslation(), outward, left);

    // Feedforward turns at exactly the orbit rate; the PID only cleans up the leftover error.
    double faceTag = AlignMath.headingToFace(robot.getTranslation(), center.getTranslation()).getRadians();
    double omega = MathUtil.clamp(
        AlignMath.orbitYawRateFeedforward(left, distance)
            + headingPid.calculate(robot.getRotation().getRadians(), faceTag),
        -VisionConstants.kDriveMaxOmegaRadPerSec, VisionConstants.kDriveMaxOmegaRadPerSec);

    drivetrain.setControl(request
        .withVelocityX(velocity.getX())
        .withVelocityY(velocity.getY())
        .withRotationalRate(omega));
  }

  private void stop() {
    drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
  }

  @Override
  public void end(boolean interrupted) {
    stop();
  }
}
