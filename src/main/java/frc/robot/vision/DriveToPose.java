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
import java.util.function.Supplier;

/**
 * Drives in a straight line to a field-relative {@link Pose2d} and finishes when it arrives.
 *
 * <p>Use it for a preset field pose, or for a tag-relative pose by passing
 * {@code () -> AlignMath.safeTagRelativePose(...)}. If the goal supplier returns {@code null}, or
 * {@code poseTrusted} is false, the robot holds still and waits instead of guessing.
 */
public class DriveToPose extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final Supplier<Pose2d> goalSupplier;
  private final BooleanSupplier poseTrusted;
  private final PIDController distancePid =
      new PIDController(VisionConstants.kDriveP, 0, VisionConstants.kDriveD);
  private final PIDController headingPid =
      new PIDController(VisionConstants.kHeadingP, 0, VisionConstants.kHeadingD);
  // BlueAlliance perspective: our velocities are in field coordinates, NOT driver coordinates.
  // With the default OperatorPerspective the robot would drive backwards on the red alliance.
  private final SwerveRequest.FieldCentric request =
      new SwerveRequest.FieldCentric().withForwardPerspective(ForwardPerspectiveValue.BlueAlliance);
  private boolean atGoal;

  /**
   * @param goalSupplier blue-origin goal pose, re-read every loop; {@code null} = "no valid goal"
   * @param poseTrusted  e.g. {@code vision::isPoseTrusted}; false = hold still
   */
  public DriveToPose(CommandSwerveDrivetrain drivetrain, Supplier<Pose2d> goalSupplier,
      BooleanSupplier poseTrusted) {
    this.drivetrain = drivetrain;
    this.goalSupplier = goalSupplier;
    this.poseTrusted = poseTrusted;
    headingPid.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    distancePid.reset();
    headingPid.reset();
    atGoal = false;
  }

  @Override
  public void execute() {
    Pose2d goal = goalSupplier.get();
    Pose2d pose = drivetrain.getState().Pose;
    if (goal == null || !poseTrusted.getAsBoolean()) {
      SmartDashboard.putString("Vision/DriveToPose/Status", goal == null ? "No goal" : "Pose not trusted");
      stop();
      return;
    }

    // [x, y, degrees]: AdvantageScope/Glass can draw this as a pose on the field.
    SmartDashboard.putNumberArray("Vision/DriveToPose/Goal",
        new double[] {goal.getX(), goal.getY(), goal.getRotation().getDegrees()});
    Translation2d error = goal.getTranslation().minus(pose.getTranslation());
    double distance = error.getNorm();
    double headingError = AlignMath.headingErrorRadians(goal.getRotation(), pose.getRotation());
    SmartDashboard.putNumber("Vision/DriveToPose/DistanceError", distance);
    SmartDashboard.putNumber("Vision/DriveToPose/HeadingErrorDeg", Math.toDegrees(headingError));

    if (distance <= VisionConstants.kPositionToleranceMeters
        && Math.abs(headingError) <= VisionConstants.kHeadingToleranceRadians) {
      SmartDashboard.putString("Vision/DriveToPose/Status", "At goal");
      atGoal = true;
      stop();
      return;
    }
    SmartDashboard.putString("Vision/DriveToPose/Status", "Driving");

    // One PID on straight-line distance, pointed along the error vector, so the robot drives a
    // straight line instead of an "L" shape.
    double speed = MathUtil.clamp(-distancePid.calculate(distance, 0.0),
        0.0, VisionConstants.kDriveMaxSpeedMetersPerSec);
    Translation2d velocity = distance > 1e-6 ? error.div(distance).times(speed) : Translation2d.kZero;
    double omega = MathUtil.clamp(
        headingPid.calculate(pose.getRotation().getRadians(), goal.getRotation().getRadians()),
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
  public boolean isFinished() {
    return atGoal;
  }

  @Override
  public void end(boolean interrupted) {
    stop();
  }
}
