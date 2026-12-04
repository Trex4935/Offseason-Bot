package frc.robot.vision;

import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import java.util.function.DoubleSupplier;

/**
 * Driver-assisted tag lock: the driver keeps full control of translation, and the robot turns to
 * keep an AprilTag centered in the camera. If the tag is lost the driver's own rotation stick takes
 * over again, so nothing ever "freezes".
 *
 * <p>Uses only the camera's tx angle, so it works even if the field pose is wrong. Translation is
 * field-centric from the driver's perspective, exactly like the Tuner X default drive command.
 */
public class TagLockDrive extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final LimelightVision vision;
  private final TagTargetSelector selector;
  private final DoubleSupplier velocityX, velocityY, driverOmega;
  private final PIDController aimPid =
      new PIDController(VisionConstants.kTagLockP, 0, VisionConstants.kTagLockD);
  private final SwerveRequest.FieldCentric request = new SwerveRequest.FieldCentric();

  /**
   * @param tagId       tag to aim at, or 0 for "whichever tag is most centered"
   * @param velocityX   driver forward speed (m/s), same as your default drive command
   * @param velocityY   driver left speed (m/s)
   * @param driverOmega driver rotation (rad/s) used while no tag is visible
   */
  public TagLockDrive(CommandSwerveDrivetrain drivetrain, LimelightVision vision, int tagId,
      DoubleSupplier velocityX, DoubleSupplier velocityY, DoubleSupplier driverOmega) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    this.selector = new TagTargetSelector(tagId);
    this.velocityX = velocityX;
    this.velocityY = velocityY;
    this.driverOmega = driverOmega;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    aimPid.reset();
    selector.reset();
  }

  @Override
  public void execute() {
    TagObservation target = selector.select(vision.getFreshObservations());
    double omega;
    if (target == null) {
      omega = driverOmega.getAsDouble(); // target lost: hand rotation back to the driver
      aimPid.reset();
    } else {
      // Drive tx to zero. tx > 0 (tag to the right) gives a negative output = turn right.
      omega = MathUtil.clamp(
          aimPid.calculate(Math.toRadians(target.txDegrees()), 0.0),
          -VisionConstants.kTagLockMaxOmegaRadPerSec,
          VisionConstants.kTagLockMaxOmegaRadPerSec);
    }
    SmartDashboard.putNumber("Vision/TagLock/TargetId", target == null ? -1 : target.id());
    drivetrain.setControl(request
        .withVelocityX(velocityX.getAsDouble())
        .withVelocityY(velocityY.getAsDouble())
        .withRotationalRate(omega));
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
  }
}
