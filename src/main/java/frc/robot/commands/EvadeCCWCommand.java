// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import swervelib.SwerveDrive;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;

/** An example command that uses an example subsystem. */
public class EvadeCCWCommand extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final SwerveSubsystem swerve;

  private double xRobotSpeeds;
  private double yRobotSpeeds;
  private double slopeOfNormalLine;
  private SwerveDrive swerveDrive;
  private Translation2d[] moduleLoc;

  private double backleftX;
  private double backrightX;
  private double frontleftX;
  private double frontrightX;

  private double backleftY;
  private double backrightY;
  private double frontleftY;
  private double frontrightY;

  private boolean backleft = false;
  private boolean backright = false;
  private boolean frontleft = false;
  private boolean frontright = false;
  /**
   * Creates a new ExampleCommand.
   *
   * @param subsystem The subsystem used by this command.
   */
  public EvadeCCWCommand(SwerveSubsystem subsystem) {
    swerve = subsystem;
    swerveDrive = swerve.getSwerveDrive();
    moduleLoc = swerveDrive.swerveDriveConfiguration.moduleLocationsMeters;
    backleftX = moduleLoc[0].getX();
    backrightX = moduleLoc[1].getX();
    frontleftX = moduleLoc[2].getX();
    frontrightX = moduleLoc[3].getX();

    backleftY = moduleLoc[0].getY();
    backrightY = moduleLoc[1].getY();
    frontleftY = moduleLoc[2].getY();
    frontrightY = moduleLoc[3].getY();

    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(subsystem);

  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    
    xRobotSpeeds = swerveDrive.getRobotVelocity().vxMetersPerSecond;
    yRobotSpeeds = swerveDrive.getRobotVelocity().vyMetersPerSecond;

    slopeOfNormalLine = -(xRobotSpeeds/yRobotSpeeds);

    if (yRobotSpeeds > slopeOfNormalLine*xRobotSpeeds ){ // direction is above normal line
      if (backleftY > slopeOfNormalLine*backleftX){
        backleft = true;
      }
      if (backrightY > slopeOfNormalLine*backrightX){
        backright = true;
      }
      if (frontleftY > slopeOfNormalLine*frontleftX){
        frontleft = true;
      }
      if (frontrightY > slopeOfNormalLine*frontrightX){
        frontright = true;
      }
      if(Math.atan2(yRobotSpeeds, xRobotSpeeds) - Math.atan2(backleftY, backleftX) > 0){

      }

    } 
    else { // below
      if (backleftY < slopeOfNormalLine*backleftX){
        backleft = true;
      }
      if (backrightY < slopeOfNormalLine*backrightX){
        backright = true;
      }
      if (frontleftY < slopeOfNormalLine*frontleftX){
        frontleft = true;
      }
      if (frontrightY < slopeOfNormalLine*frontrightX){
        frontright = true;
      }
    }



    

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
