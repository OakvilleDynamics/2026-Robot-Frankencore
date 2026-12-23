// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.misc.Hub;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandJoystick;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // Robot subsystems and commands are defined here...
  private final Hub m_Hub = new Hub();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  final CommandXboxController m_Driver_Controller =
      new CommandXboxController(OperatorConstants.kDRIVER_CONTROLLER);
  final CommandJoystick m_Copilot_Controller =
      new CommandJoystick(OperatorConstants.kCOPILOT_CONTROLLER);

  // Swerve drivetrain subsystem
  // private final SimDrivetrain m_simSwerve = new SimDrivetrain(new Pose2d());

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.

  // private final LoggedNetworkChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    configureDefaultCommands();

    // Create the NamedCommands that will be used in PathPlanner

    // Have the autoChooser pull in all PathPlanner autos as options
    // autoChooser = new LoggedNetworkChooser<Command>("Auto Choices",
    // AutoBuilder.buildAutoChooser());

    // Set the default auto (do nothing)
    // autoChooser.addDefault("Do Nothing", Commands.none());

    Logger.recordOutput("Hub/Active", m_Hub.isHubActive());
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link org.wpilib.command2.button.CommandGenericHID}'s
   * subclasses for {@link CommandXboxController Xbox}/{@link
   * org.wpilib.command2.button.CommandPS4Controller PS4} controllers or {@link
   * org.wpilib.command2.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings() {
    // Driver Controller binds (Xbox)
    // A, B, X, Y buttons
    m_Driver_Controller.a().onTrue(Commands.none());
    m_Driver_Controller.b().onTrue(Commands.none());
    m_Driver_Controller.x().onTrue(Commands.none());
    m_Driver_Controller.y().onTrue(Commands.none());

    // Bumpers
    m_Driver_Controller.leftBumper().onTrue(Commands.none()).onFalse(Commands.none());
    m_Driver_Controller.rightBumper().onTrue(Commands.none());

    // Triggers
    m_Driver_Controller.leftTrigger().onTrue(Commands.none());
    m_Driver_Controller.rightTrigger().onTrue(Commands.none());

    // POV (D-pad)
    m_Driver_Controller.dpadUp().onTrue(Commands.none());
    m_Driver_Controller.dpadDown().onTrue(Commands.none());
    m_Driver_Controller.dpadLeft().onTrue(Commands.none());
    m_Driver_Controller.dpadRight().onTrue(Commands.none());

    // Start/Back buttons
    m_Driver_Controller.menu().onTrue(Commands.none());
    // m_Driver_Controller.view().onTrue(new InstantCommand(() -> m_swerve.zeroGyro()));

    // Copilot Controller binds (Joystick)
    m_Copilot_Controller.getHID().button(1).onTrue(Commands.none());
    m_Copilot_Controller.getHID().button(2).onTrue(Commands.none());
    m_Copilot_Controller.getHID().button(3).onTrue(Commands.none());
    m_Copilot_Controller.getHID().button(4).onTrue(Commands.none());
  }

  /** This method sets subsystem commands */
  private void configureDefaultCommands() {
    // Default drive command: run every scheduler cycle in teleop
    // m_swerve.setDefaultCommand(normalDrive);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  // public Command getAutonomousCommand() {
  // Pass in the selected auto from the SmartDashboard as our desired autonomous command
  // return autoChooser.get();
  // }
}
