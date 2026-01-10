// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import swervelib.SwerveInputStream;

import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import edu.wpi.first.wpilibj2.command.Commands;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();
  private final SwerveSubsystem driveBase = new SwerveSubsystem(); 

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    driveBase.setDefaultCommand(driveFieldOrientedAgularVelocity);
  }

  SwerveInputStream driveAgularVelocity = SwerveInputStream.of(driveBase.getSwerveDrive(),
                                                                () -> -m_driverController.getLeftY(),
                                                                () -> -m_driverController.getLeftX())
                                                                .withControllerRotationAxis(()-> - m_driverController.getRightX())
                                                                .deadband(OperatorConstants.DEADBAND)
                                                                .scaleTranslation(0.5)
                                                                .allianceRelativeControl(true);

  SwerveInputStream driveDirectAngle = driveAgularVelocity.copy().withControllerHeadingAxis(m_driverController::getRightX, 
                                                                                            m_driverController::getRightY)
                                                                                            .headingWhile(true);
  Command driveFieldOrientedDirectAngle = driveBase.driveFieldOriented(driveDirectAngle);//not used i think

  Command driveFieldOrientedAgularVelocity = driveBase.driveFieldOriented(driveAgularVelocity);

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)

        .onTrue(new ExampleCommand(m_exampleSubsystem));
    
    m_driverController.leftBumper().whileTrue(driveBase.driveOnLeftCorner(driveAgularVelocity));

    m_driverController.rightBumper().whileTrue(driveBase.driveOnRightCorner(driveAgularVelocity));
    m_driverController.rightBumper().onTrue(Commands.runOnce(driveBase::StartingGyroAngleAndWheels));



    m_driverController.y().onTrue(Commands.runOnce(driveBase::findClosestReef));
    m_driverController.y().whileTrue(driveBase.driveToClosestReef());    
    
    m_driverController.x().onTrue(Commands.runOnce(driveBase::addFakeVisionReading));
    
    m_driverController.a().whileTrue(driveBase.driveToStart());
    //north south
    m_driverController.povUp().whileTrue(driveBase.driveToAngle(0, driveAgularVelocity));
    m_driverController.povDown().whileTrue(driveBase.driveToAngle(180, driveAgularVelocity));
    // Right left
    m_driverController.povRight().whileTrue(driveBase.driveToAngle(-90, driveAgularVelocity));
    m_driverController.povLeft().whileTrue(driveBase.driveToAngle(90, driveAgularVelocity));
    
    m_driverController.pov(315).whileTrue(driveBase.driveToAngle(45, driveAgularVelocity));
    m_driverController.pov(45).whileTrue(driveBase.driveToAngle(-45, driveAgularVelocity));

    m_driverController.pov(225).whileTrue(driveBase.driveToAngle(135, driveAgularVelocity));
    m_driverController.pov(135).whileTrue(driveBase.driveToAngle(-135, driveAgularVelocity));
    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    m_driverController.b().whileTrue(driveBase.driveTo());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return driveBase.getAutonomousCommand("New New Auto");
  }
}
