// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Newton;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.autonomous.Path;
import frc.robot.subsystems.RobotVisualizer;
import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.climb.ClimbConstants;
import frc.robot.subsystems.climb.ClimbSubsystem;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.EndEffectorSubsystem;
import frc.robot.subsystems.groundIntake.GroundIntakeConstants;
import frc.robot.subsystems.groundIntake.GroundIntakeSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import frc.robot.subsystems.swerve.TunerConstants_Comp;

public class RobotContainer {
  private final SwerveSubsystem swerve = TunerConstants_Comp.createDrivetrain();
  private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final ArmSubsystem arm = new ArmSubsystem();
  private final GroundIntakeSubsystem groundIntake = new GroundIntakeSubsystem();
  private final EndEffectorSubsystem endEffector = new EndEffectorSubsystem();
  private final ClimbSubsystem climb = new ClimbSubsystem();
  private final RobotVisualizer robotVisualizer = new RobotVisualizer(elevator, arm, groundIntake);

  private final CommandXboxController controller = new CommandXboxController(0);
  private final SendableChooser <Command> autoChooser = new SendableChooser<Command>();
  public RobotContainer() {
    configureBindings();
    autoChooser.addOption("2 Cycle Auto",new Path() );
    SmartDashboard.putData("autonomous", autoChooser);
  }

  private void configureBindings() {
    swerve.setDefaultCommand(swerve.defaultDrive(controller));

    /********************
     * Button Bindings
     ********************/
    controller.a().onTrue(elevator.runHeight(0.3));
    controller.b().onTrue(elevator.runHeight(.75));
    controller.x().onTrue(elevator.runHeight(0));

    // TODO 1: press left bumper: set arm angle to 120
    controller.leftBumper().onTrue(arm.runAngle(120));
    // TODO 2: press right bumper -> set arm angle to -90
    controller.rightBumper().onTrue(arm.runAngle(-90));
    // TODO 3: press start -> score L4 Coral
    // vvvvvvvvvvvvvvvvvvvvv COMPLETE THE COMMAND COMPOSITION IN scoreL4Coral() METHOD BELOW FIRST vvvvvvvvvvvvvvvvvvvvv
  }
    public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  /********************
   * Command Compositions
   ********************/
  public Command scoreL4Coral() {
    return Commands.sequence(
      Commands.parallel(
        elevator.runHeight(ElevatorConstants.L4_PREP_POSITION),
        arm.runAngle(ArmConstants.L4_PREP_POSITION)
      ),
      endEffector.runSpin(EndEffectorConstants.VOLTAGE_L4),
      Commands.waitSeconds(0.05),
      Commands.parallel(
        elevator.runHeight(ElevatorConstants.STOW_METER),
        arm.runAngle(ArmConstants.ARM_STOW_ANGLE),
        endEffector.runVoltage(0)
      )
    ).withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
  }
    
public Command climb() {
  return Commands.sequence(
    Commands.parallel(
      elevator.runHeight(0),
      arm.runAngle(ArmConstants.PREP_CLIMB_ANGLE),
      groundIntake.setAngleAndAmp(GroundIntakeConstants.CLIMB_ANGLE, 0, 0),
      endEffector.runVoltage(0)),
  climb.runPosition(ClimbConstants.LATCH_CLIMB_POSITION),
  Commands.idle()
  ).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Climb");
}

        // TODO:
        // Command 1: In parallel: (Commands.parallel())
        //     Command 1a: extend elevator to ElevatorConstants.L4_PREP_POSITION
        //     Command 1b: rotate arm to ArmConstants.L4_PREP_POSITION
        // Command 2: Spin endeffector at EndEffectorConstants.VOLTAGE_L4
        // Command 3: Wait 0.05 seconds (Commands.waitSeconds())
        // Command 4: In parallel:
        //     Command 4a: retract elevator to ElevatorConstants.STOW_METER
        //     Command 4b: rotate arm to ArmConstants.ARM_STOW_ANGLE
        //     Command 4c: spin endeffector at 0 volts
        
  }
