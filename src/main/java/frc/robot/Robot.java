package frc.robot;

import static edu.wpi.first.units.Units.Radians;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.lib.CustomSwerveModule;
import frc.robot.util.Controls;
import frc.robot.util.Dashboard;

public class Robot extends LoggedRobot {
  // * Initializes Xbox Controller Object
  private XboxController DriverPad = Controls.getDriver();
  //private XboxController OperatorPad = Controls.getOperator();
    
  // Conveyor motors
  private final SparkMax leadscrew = new SparkMax(47, MotorType.kBrushless);
  private final SparkMax conveyor = new SparkMax(43, MotorType.kBrushless);
  private final SparkMax conveyor2 = new SparkMax(45, MotorType.kBrushless);

  // * Initializes Pigeon (Velocity/Gyro Info Provider)
  private final Pigeon2 pigeon = new Pigeon2(20);
  
  // * Declares Swerve Module Instruction Set
  private SwerveModuleState[] moduleStates;
  private SwerveModuleState[] moduleStates2;
  
  public Robot() {
    // * Starts The Connection To The Logger (AdvantageScope)
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();
    
    Dashboard.init();
  }

  // * Creates Kinematics Object:
  // * Stores Wheel Distances From Robot Center (in meters)
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d(0.314325, 0.2492375), // Front Left
      new Translation2d(0.314325, -0.2492375), // Front Right
      new Translation2d(-0.314325, 0.2492375), // Rear Left
      new Translation2d(-0.314325, -0.2492375) // Rear Right
  );

  // * Places Initialized Swerve Modules In An Array For Easy Access
  private final CustomSwerveModule[] modules = new CustomSwerveModule[] {
      new CustomSwerveModule(1, "Front Left"),
      new CustomSwerveModule(2, "Front right"),
      new CustomSwerveModule(3, "Rear Left"),
      new CustomSwerveModule(4, "Rear right")
  };

   private boolean yawToggle = false;
  @Override
  public void teleopPeriodic() {
    /// * Controller Input * ///
    
    // * Swaps Controllers Based On Dashboard Toggle
    Controls.update();
    DriverPad = Controls.getDriver();
    //OperatorPad = Controls.getOperator();
    
     if (DriverPad.getYButtonPressed()) {
       yawToggle = !yawToggle;
       pigeon.setYaw(yawToggle ? 180 : 0);
     }

    /// * Driving * ///
    
    // * Gets Joystick Values
    double vx = -DriverPad.getLeftY() *0.5; // Forward/Backward movement
    double vy = -DriverPad.getLeftX() *0.5; // Strafing movement
    double omega = -DriverPad.getRightX() * 0.5; // Rotational movement
    
    boolean babyMode = Dashboard.babyMode.getBoolean(false);
    if (babyMode) {
      vx *= 0.3;
      vy *= 0.3;
      omega *= -0.4;
    }

    boolean reverseControls = Dashboard.reverseControls.getBoolean(false);
    if (reverseControls) {
      vx *= -1;
      vy *= -1;
      omega *= -1;
    }

    // * Converts Pigeon Angle To Usable Rotation Data
    double robotAngle = pigeon.getYaw().getValue().in(Radians);
    Rotation2d robotRotations = Rotation2d.fromRadians(robotAngle);
    
    // * Converts Joystick Inputs Into Field Relative Movement Data
    ChassisSpeeds chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
      vx, vy, omega, robotRotations
    );
     //ChassisSpeeds chassisSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(vx, vy, omega, robotRotations);
    
    // * Decodes Movement Data Into Swerve Module Instructions (States)
    moduleStates = kinematics.toSwerveModuleStates(
        chassisSpeeds
    );

    // * Limits Wheel Rotation Speed To Limit Battery Strain
    // * Uncomment If Experiencing Brownout Issues
    if (Dashboard.desaturateDrivetrain.getBoolean(false)) {
      SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, 1);
    }

    // * Sends General Driving Diagnostics To Logger
    Logger.recordOutput("RobotRotation", pigeon.getRotation2d()); // Pigeon

    // Rotation Data
    Logger.recordOutput("ChassisSpeeds", chassisSpeeds); // Directional Movement Data
    Logger.recordOutput("ModuleStates", moduleStates); // Individual Module States

    // * Passes Instructions To Each Swerve Module
    int i = 0;
    for (SwerveModuleState state : moduleStates) {
      modules[i++].updateState(state);
    }
    //*Conveyor motor controls

    //get triggers to move the conveyor
    double rightTriggerAux = -DriverPad.getRightTriggerAxis();
    double leftTriggerAux = DriverPad.getLeftTriggerAxis();
    conveyor.set((rightTriggerAux < 0) ? rightTriggerAux*0.5 : leftTriggerAux*0.5);
    conveyor2.set((rightTriggerAux < 0) ? rightTriggerAux*0.5 : leftTriggerAux*0.5);
    //Get bunpers for the up and down
    boolean RightBumperButton = DriverPad.getRightBumperButton();
    boolean LeftBumperbutton = DriverPad.getLeftBumperButton();
    if(RightBumperButton){
      leadscrew.set(0.03);
    }
    else if(LeftBumperbutton){
      leadscrew.set(-0.03);
    }
    else leadscrew.set(0);
    //test
  }

  @Override
  public void autonomousInit() {
    // ! COMMENT ME TO DISABLE WHEEL ALIGNMENT RESET
    // for (CustomSwerveModule module : modules) {
    //   module.resetEncoders();
    // }  
    long start = System.currentTimeMillis();
    if(System.currentTimeMillis() - start < 3000)
      {for(CustomSwerveModule module : modules) {
        module.setDriveSpeed(0.1);
      }
      }
    else{
      for(CustomSwerveModule module : modules) {
        module.setDriveSpeed(0);
      }
    }
  }
 @Override 
 public void autonomousPeriodic() {
  
     
 }

  @Override
  public void testInit() {
    // ! COMMENT ME TO DISABLE PIGEON RESET
    pigeon.reset();
  }

  @Override
  public void testPeriodic() {
    SwerveModuleState alignedState = new SwerveModuleState();
    alignedState.angle = Rotation2d.fromRotations(0);
    alignedState.speedMetersPerSecond = 0;
    leadscrew.set(0);
    conveyor.set(0);
    for (CustomSwerveModule module : modules) {
      module.updateState(alignedState);
    }
  }
}