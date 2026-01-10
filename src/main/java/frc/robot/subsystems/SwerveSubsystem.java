// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import java.io.File;
import java.util.function.Supplier;

import javax.print.event.PrintJobListener;

import com.studica.frc.AHRS;

import java.util.Arrays;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import swervelib.parser.SwerveParser;
import swervelib.SwerveDrive;
import swervelib.SwerveInputStream;
import swervelib.motors.SwerveMotor;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import swervelib.SwerveModule;
import frc.robot.subsystems.Vision.Cameras;

import org.dyn4j.geometry.Rotation;
import org.photonvision.targeting.PhotonPipelineResult;
import org.w3c.dom.Element;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;


public class SwerveSubsystem extends SubsystemBase {
  
  //AHRS navx;
  File directory = new File(Filesystem.getDeployDirectory(),"swerve");
  SwerveDrive  swerveDrive;

  /**
   * Enable vision odometry updates while driving.
   */
  private final boolean     visionDriveTest = true;
  /**
   * PhotonVision class to keep an accurate odometry.
   */
  private       Vision      vision;

  SwerveModule backLeftModule;
  SwerveModule backRightModule;
  SwerveModule frontLeftModule;
  SwerveModule frontRightModule;

  SwerveMotor backLeftDriveMoter;
  SwerveMotor backRightDriveMoter;
  SwerveMotor frontLeftDriveMoter;
  SwerveMotor frontRightDriveMoter;

  
  SwerveMotor backLeftAngleMoter;
  SwerveMotor backRightAngleMoter;
  SwerveMotor frontLeftAngleMoter;
  SwerveMotor frontRightAngleMoter;

  private double startingGyroAngle;
  private int step = 1;
  private Pose2d closestFoundToReef;
  private ChassisSpeeds disirChassisSpeeds = new ChassisSpeeds();
  private Pose2d[] posesReef = {new Pose2d(2, 6, new Rotation2d(0)), new Pose2d(6, 6, new Rotation2d(0)), 
    new Pose2d(6, 2, new Rotation2d(0)), new Pose2d(2, 2, new Rotation2d(0))};

  private Pose2d[] speaker = {new Pose2d(15, 5.4, new Rotation2d(Math.toRadians(180))), 
                              new Pose2d(1, 1, new Rotation2d(Math.toRadians(50))), 
                              new Pose2d(12, 2.5, new Rotation2d(Math.toRadians(180))),
                              new Pose2d(11.3, 6.2, new Rotation2d(Math.toRadians(180)))};
  int[] wheel = {0, 0};

  Translation2d[] moduleLoc;

  ProfiledPIDController translationalPIDController;
  ProfiledPIDController rotationalPIDController;

  SwerveInputStream swerveInputStream;
  
    public SwerveSubsystem() {
      try
    {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.MAX_SPEED, 
                                                                  new Pose2d(new Translation2d(Meter.of(1),
                                                                                              Meter.of(1)),
                                                                              Rotation2d.fromDegrees(0)));
      // Alternative method if you don't want to supply the conversion factor via JSON files.
      // swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed, angleConversionFactor, driveConversionFactor);
    } catch (Exception e)
    {
      throw new RuntimeException(e);
    }
    if (visionDriveTest)
    {
      setupPhotonVision();
      // Stop the odometry thread if we are using vision that way we can synchronize updates better.
      swerveDrive.stopOdometryThread();
    }
    setupPathPlanner();
    moduleLoc = swerveDrive.swerveDriveConfiguration.moduleLocationsMeters;
    
    //navx = (AHRS)swerveDrive.getGyro().getIMU();
    backLeftModule = swerveDrive.getModules()[2];
    backRightModule = swerveDrive.getModules()[3];
    frontLeftModule = swerveDrive.getModules()[0];
    frontRightModule = swerveDrive.getModules()[1];

    backLeftDriveMoter = backLeftModule.getDriveMotor();
    backRightDriveMoter = backRightModule.getDriveMotor();
    frontLeftDriveMoter = frontLeftModule.getDriveMotor();
    frontRightDriveMoter = frontRightModule.getDriveMotor();

    backLeftAngleMoter = backLeftModule.getAngleMotor();
    backRightAngleMoter = backRightModule.getAngleMotor();
    frontLeftAngleMoter = frontLeftModule.getAngleMotor();
    frontRightAngleMoter = frontRightModule.getAngleMotor();
    
    translationalPIDController = new ProfiledPIDController(1, 0, 0, new Constraints(2, 4.5));
    rotationalPIDController = new ProfiledPIDController(1, 0, 0, new Constraints(2, 4.5));
    
    swerveInputStream = new SwerveInputStream(swerveDrive, () -> 0, () -> 0, () -> 0);
    swerveInputStream.driveToPoseEnabled(true);

    swerveDrive.setHeadingCorrection(true); // Heading correction should only be used while controlling the robot via angle.
    swerveDrive.setCosineCompensator(true); // Disables cosine compensation for simulations since it causes discrepancies not seen in real life.
    }

  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command driveTo() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return run(
        () -> {
          driveToPose2d(new Pose2d(15, 5.3, new Rotation2d(Math.PI*2)));          
        });
  }

  /**
   * An example method querying a boolean state of the s28ubsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
     // When vision is enabled we must manually update odometry in SwerveDrive
     if (visionDriveTest)
     {
       swerveDrive.updateOdometry();
       vision.updatePoseEstimation(swerveDrive);
     }
    SmartDashboard.putNumber("chass dif", swerveDrive.getRobotVelocity().minus(disirChassisSpeeds).vxMetersPerSecond);
    //SmartDashboard.putNumber("gyro angle", navx.getAngle());
    SmartDashboard.putNumber("gyro angle", swerveDrive.getYaw().getDegrees());
    
    SmartDashboard.putNumber("backLeftModule", backLeftModule.getAbsolutePosition());
    SmartDashboard.putNumber("backRightModule", backRightModule.getAbsolutePosition());
    SmartDashboard.putNumber("frontLeftModule", frontLeftModule.getAbsolutePosition());
    SmartDashboard.putNumber("frontRightModule", frontRightModule.getAbsolutePosition());

    SmartDashboard.putNumber("backLeftDriveMoter", backLeftDriveMoter.getPosition());
    SmartDashboard.putNumber("backRightDriveMotor", backRightDriveMoter.getPosition());
    SmartDashboard.putNumber("frontLeftDriveMotor", frontLeftDriveMoter.getPosition());
    SmartDashboard.putNumber("frontRightDriveMotor", frontRightDriveMoter.getPosition());


    SmartDashboard.putNumber("odY", swerveDrive.getPose().getY());
    SmartDashboard.putNumber("odX", swerveDrive.getPose().getX());
  
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }

  /**
   * Setup the photon vision class.
   */
  public void setupPhotonVision()
  {
    vision = new Vision(swerveDrive::getPose, swerveDrive.field);
  }

  /**
   * number one in SS
   * 
   * @param velocity
   */
  public void driveFieldOriented(ChassisSpeeds velocity) {
    swerveDrive.driveFieldOriented(velocity);
    disirChassisSpeeds = velocity;
  }
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity){
    return run(() -> {
      swerveDrive.driveFieldOriented(velocity.get());
    });
  }
  public Command driveOnLeftCorner(Supplier<ChassisSpeeds> velocity){
    return run(() -> {
      swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
      -3,
      true,
      false,
      new Translation2d(0.3683, 0.3683));
      //swerveDrive.drive(velocity.get(), new Translation2d(1, 1));
    });
  }


  public Command driveOnRightCorner(Supplier<ChassisSpeeds> velocity){
    final double[] xModulePose = {moduleLoc[0].getX(), moduleLoc[1].getX(), moduleLoc[2].getX(), moduleLoc[3].getX()};
    final double[] yModulePose = {moduleLoc[0].getY(), moduleLoc[1].getY(), moduleLoc[2].getY(), moduleLoc[3].getY()};
    return run(() -> {
      SmartDashboard.putString("wheels", Arrays.toString(wheel));
      SmartDashboard.putNumber("x", xModulePose[0]);
      if (step == 1){
        if(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle) < 90){
          System.out.println("step 1");
          System.out.println(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle));
          swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
          3,
          true,
          false,
          new Translation2d(xModulePose[wheel[0]], yModulePose[wheel[0]]));

        } else{
          step = 2;
        }
      }

      if (step == 2){
        if((angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle + 90) < 90)){
          System.out.println("step 2");
          System.out.println(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle+90));
          swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
          3,
          true,
          false,
          new Translation2d(xModulePose[wheel[0]], yModulePose[wheel[0]]));
        }else{
          step = 3;
        }
      }

      if (step == 3){
        if(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle + 180) < 90){
          System.out.println("step 3");
          System.out.println(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle+180));
          swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
          3,
          true,
          false,
          new Translation2d(xModulePose[wheel[1]], yModulePose[wheel[1]]));

        } else{
          step = 4;
        }
      }
      if (step == 4){
        if(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle + 270) < 90){
          System.out.println("step 4");
          System.out.println(angleSubtractDegrees(swerveDrive.getYaw().getDegrees(), startingGyroAngle+270));
          swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
          3,
          true,
          false,
          new Translation2d(xModulePose[wheel[1]], yModulePose[wheel[1]]));

        }  else{
          step = 5;
        }
      }

      if (step == 5){
        swerveDrive.drive(new Translation2d(velocity.get().vxMetersPerSecond, velocity.get().vyMetersPerSecond),
        0,
        true,
        false,
        new Translation2d(0, 0));
    }
      //swerveDrive.drive(velocity.get(), new Translation2d(1, 1));
    });
  }
  
  /**
   * finds the gyro angle when starting evading and what wheels to spin on
   * @return a command that sets the fields startingGyroAngle and wheel
   */
  public void StartingGyroAngleAndWheels(){
    startingGyroAngle = swerveDrive.getYaw().getDegrees();
    step = 1;
    double xRobotSpeeds = swerveDrive.getRobotVelocity().vxMetersPerSecond;
    double yRobotSpeeds = swerveDrive.getRobotVelocity().vyMetersPerSecond;
    //angleOfTheRobotIsTravelingRobotRelative
    double angleOfTheRobotIsTravelingRobotRelative = Math.atan2(yRobotSpeeds, xRobotSpeeds)*180/Math.PI;
    SmartDashboard.putNumber("Vangle", angleOfTheRobotIsTravelingRobotRelative);

    //back left - velocity back
    if(angleOfTheRobotIsTravelingRobotRelative > 135 || angleOfTheRobotIsTravelingRobotRelative < -135){
        wheel[0] = 2;//the first wheel to turn on
        wheel[1] = 0;//the second wheel to turn on
    }//back right - to the right
    else if(angleOfTheRobotIsTravelingRobotRelative > -135 && angleOfTheRobotIsTravelingRobotRelative < -45){
        wheel[0] = 3;//the first wheel to turn on
        wheel[1] = 2;//the secont wheel to turn on
    }//front left - to the left
    else if(angleOfTheRobotIsTravelingRobotRelative < 135 && angleOfTheRobotIsTravelingRobotRelative > 45){
        wheel[0] = 0;//the first wheel to turn on
        wheel[1] = 1;//the secont wheel to turn on
    }//front right - foward
    else if(angleOfTheRobotIsTravelingRobotRelative > -45 && angleOfTheRobotIsTravelingRobotRelative < 45){
        wheel[0] = 1;//the first wheel to turn on
        wheel[1] = 3;//the secont wheel to turn on
    }
  }

  public void setupPathPlanner()
  {
    
    // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
    RobotConfig config;
    try
    {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;
      // Configure AutoBuilder last
      AutoBuilder.configure(
          swerveDrive::getPose,
          // Robot pose supplier
          swerveDrive::resetOdometry,
          // Method to reset odometry (will be called if your auto has a starting pose)
          swerveDrive::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            if (enableFeedforward)
            {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces()
                               );
            } else
            {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
          new PPHolonomicDriveController(
              // PPHolonomicController is the built in path following controller for holonomic drive trains
              new PIDConstants(5.0, 0.0, 0.0),
              // Translation PID constants
              new PIDConstants(5.0, 0.0, 0.0)
              // Rotation PID constants
          ),
          config,
          // The robot configuration
          () -> {
            
            // Boolean supplier that controls when the path will be mirrored for the red alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent())
            {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
          // Reference to this subsystem to set requirements
                           );

    } catch (Exception e)
    {
      // Handle exception as needed
      e.printStackTrace();
    }
    //Preload PathPlanner Path finding
    // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
    PathfindingCommand.warmupCommand().schedule();
  }
  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }
  /**
   * Get the path follower with events.
   *
   * @param pathName PathPlanner path name.
   * @return {@link AutoBuilder#followPath(PathPlannerPath)} path command.
   */
  public Command getAutonomousCommand(String pathName)
  {
    // Create a path following command using AutoBuilder. This will also trigger event markers.
    return new PathPlannerAuto(pathName);
  }
  /**
   * 
   * @param x
   * @param y
   * @return
   */
  public static double floorMod(double x, double y) {
    double result = (x - Math.floor(x / y) * y);
    return result == y ? 0 : result;
  }
  /**
   * Returns the difference of two angles considering wrap.
   * Subracts angle2 from angle1
   * @param angle1 in radians
   * @param angle2 in radians
   * @return radian value between -pi and + pi
   */
  public static double angleSubtract(double angle1, double angle2){
    return floorMod((angle1-angle2)+Math.PI, 2*Math.PI)-Math.PI;
  }
  /**
   * Returns the difference of two angles considering wrap.
   * Subracts angle2 from angle1
   * @param angle1 in degrees
   * @param angle2 in degrees
   * @return degrees value between -180 and +180
   */
  public static double angleSubtractDegrees(double angle1, double angle2){
    return floorMod((angle1-angle2)+180, 360)-180;
  }

  public void goRobert(){
    System.out.println("robert is cool");
    SmartDashboard.putString("what robert is", "robert is cool");
    for(Translation2d wh : moduleLoc){
      System.out.println(wh.getX() + "X " + wh.getY() + "Y");
    }
  }


  /**
   * Add a fake vision reading for testing purposes.
   */
  public void addFakeVisionReading()
  {
    swerveDrive.addVisionMeasurement(new Pose2d(10, 10, Rotation2d.fromDegrees(65)), Timer.getFPGATimestamp());
  }

  /**
   * find the distance between two pose2ds
   * 
   * @param firstPosition
   * @param secondPosition
   * @return  returns the hypotenuse
   */
  public double getDistanceBetween(Pose2d firstPosition, Pose2d secondPosition){
    double xDifference = firstPosition.getX()-secondPosition.getX();
    double yDiffference = firstPosition.getY()-secondPosition.getY();
    return Math.abs(Math.sqrt((xDifference*xDifference)+(yDiffference*yDiffference)));
  }
  /**
  * Gets the closest Pose2d to the current pose
  * @param current current Pose2d
  * @param Pose2dArray an array of poses to search
  * @return return the closest Pose2d
  */
  public Pose2d getClosestPose2d(Pose2d current, Pose2d[] Pose2dArray){
    int element = 0;
    double closestSoFar = getDistanceBetween(Pose2dArray[0], current);
    for(int i = 0; i < Pose2dArray.length; i++){
      if(getDistanceBetween(Pose2dArray[i], current) < closestSoFar){
        element = i;
        // the new closest0
        closestSoFar = getDistanceBetween(Pose2dArray[i], current);
      }
    }
    return Pose2dArray[element];
  }
  /**
   * Drives to a poseA
   * @param desiredPose Pose2d to drive to
   * @return a command to drive to pose2d
   */
  public Command driveA(Pose2d desiredPose){
    return run(
        () -> {
      driveToPose2d(desiredPose);
    });
  }

  /**
   * Drives to a posefirst
   * @param desiredPose Pose2d to drive to
   */
  public void driveToPose2d(Pose2d desiredPose){
    double xError = desiredPose.getX() - swerveDrive.getPose().getX();
    double x = (xError * 2) +  (0.1 * Math.signum(xError));
    
    double yError = desiredPose.getY() - swerveDrive.getPose().getY();
    double y = (yError * 2) +  (0.1 * Math.signum(yError));

    double zError = angleSubtract(desiredPose.getRotation().getRadians(), swerveDrive.getPose().getRotation().getRadians());
    double z = (zError * 2.5) +  (0.2 * Math.signum(zError));
    if (getDistanceBetween(swerveDrive.getPose(), desiredPose) > 0.03 || 
        angleSubtract(desiredPose.getRotation().getRadians(), swerveDrive.getPose().getRotation().getRadians()) > 0.0349066){
      swerveDrive.driveFieldOriented(new ChassisSpeeds(x, y, z));
           
    }
    else{
      swerveDrive.driveFieldOriented(new ChassisSpeeds(0, 0, 0));
      
    }
  }
  
  public void findClosestReef(){    
    closestFoundToReef = getClosestPose2d(swerveDrive.getPose(), speaker);
    System.out.println(closestFoundToReef);
  }
  public Command driveToClosestReef(){
    return run(
        () -> {
      driveToPose2d(closestFoundToReef);
    });
  }
  public Command driveToStart(){
    return run(
        () -> {
      //driveToPose2d(new Pose2d(1, 1, new Rotation2d(0)));
      swerveDrive.driveFieldOriented(new ChassisSpeeds(1, 0, 0));
    });
  }
  public Command driveToAngle(double desiredAngle, Supplier<ChassisSpeeds> velocity){
    return run(
        () -> {
      
      double zError = angleSubtractDegrees(desiredAngle, swerveDrive.getPose().getRotation().getDegrees());
      double z = (zError * 0.1) +  (0.1 * Math.signum(zError));

      if (Math.abs(angleSubtractDegrees(swerveDrive.getPose().getRotation().getDegrees(), desiredAngle)) > 2){
        swerveDrive.driveFieldOriented(new ChassisSpeeds(velocity.get().vxMetersPerSecond, 
                                                         velocity.get().vyMetersPerSecond, z));
        
      }
      else{
        System.out.println("else");
        swerveDrive.driveFieldOriented(new ChassisSpeeds(velocity.get().vxMetersPerSecond, 
                                                         velocity.get().vyMetersPerSecond, 0));
      }
    });
  }


}
