package frc.robot;

import static edu.wpi.first.units.Units.Radians;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import edu.wpi.first.math.controller.PIDController;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.lib.CustomSwerveModule;
import frc.robot.util.Controls;
import frc.robot.util.Dashboard;
import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Twist2d;



public class Robot extends LoggedRobot {
  // * Initializes Xbox Controller Object
  private XboxController DriverPad = Controls.getDriver();
  //private XboxController OperatorPad = Controls.getOperator();
    
  // * Initializes Pigeon (Velocity/Gyro Info Provider)
  private final Pigeon2 pigeon = new Pigeon2(20);
  
  // * Declares Swerve Module Instruction Set
  private SwerveModuleState[] moduleStates;
  private Pose2d robotPose = new Pose2d();

  //Testing motors
  private final SparkMax testMotor = new SparkMax(42, MotorType.kBrushless);
  private final SparkMaxSim testMotorSim = new SparkMaxSim(testMotor, DCMotor.getNEO(1));

  //PIDs
  private final PIDController testMotorpid = new PIDController(1,0,0);
  private final PIDController driveXPid = new PIDController(1, 0, 0);
  private final PIDController driveYPid = new PIDController (1, 0, 0 );

  //Forward auto driving
  private boolean moving = false;
  private double mvx;
  private double mvy;

  public Robot() {
    testMotorpid.setTolerance(0.1);
    driveXPid.setTolerance(0.1);
    driveYPid.setTolerance(0.1);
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
    double vx = -DriverPad.getLeftY(); // Forward/Backward movement
    double vy = -DriverPad.getLeftX(); // Strafing movement
    double omega = -DriverPad.getRightX(); // Rotational movement
    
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

        //goal: rotate 90 degrees, move 4 meters forward 2 meters left
    boolean aButton = DriverPad.getAButtonPressed();
    if(aButton && !moving)
    {
      moving = true;
      mvx=robotPose.getX()+4;
      mvy=robotPose.getY()+2;
    }
    Logger.recordOutput("autoXgoal", driveXPid.getSetpoint());
    Logger.recordOutput("autoYgoal", driveYPid.getSetpoint());
    
    if(moving)
      {
        vx = MathUtil.clamp(driveXPid.calculate(robotPose.getX(), mvx), -1, 1);
        Logger.recordOutput("autoXPos", driveXPid.getError());
        vy = MathUtil.clamp(driveYPid.calculate(robotPose.getY(), mvy), -1, 1);
        Logger.recordOutput("autoYPos", driveYPid.getError());
        if(driveXPid.atSetpoint() && driveYPid.atSetpoint()){
          moving = false;
          vx=0;
          vy=0;
          driveYPid.reset();
          driveXPid.reset();
        }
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

    robotPose = robotPose.exp(
      new Twist2d(
            chassisSpeeds.vxMetersPerSecond * 0.02,
            chassisSpeeds.vyMetersPerSecond * 0.02,
            chassisSpeeds.omegaRadiansPerSecond * 0.02
      )
    );
    Logger.recordOutput("RobotPose", robotPose);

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

    boolean rightBumper = DriverPad.getRightBumperButton();
    boolean leftBumper = DriverPad.getLeftBumperButton();
    
    
    if(rightBumper){

        testMotor.set(MathUtil.clamp(testMotorpid.calculate(testMotor.getEncoder().getPosition(), 5), -0.03, 0.03));
    }
    else if(leftBumper) {
      testMotor.set(MathUtil.clamp(testMotorpid.calculate(testMotor.getEncoder().getPosition(), 0),-0.03, 0.03));
    }
    else {testMotor.set(0);
      testMotorpid.reset();}

    
    Logger.recordOutput("Test Constraints Motor", testMotor.getEncoder().getPosition());


    
    // * Passes Instructions To Each Swerve Module
    int i = 0;
    for (SwerveModuleState state : moduleStates) {
      modules[i++].updateState(state);
    }
  }

  @Override
  public void simulationPeriodic() {
    double simulatedVelocityRPM = testMotorSim.getAppliedOutput() * 5676.0;
    testMotorSim.iterate(simulatedVelocityRPM, 12.0, 0.02);

    pigeon.getSimState().setRawYaw(robotPose.getRotation().getDegrees());
  }

  @Override
  public void autonomousInit() {
    // ! COMMENT ME TO DISABLE WHEEL ALIGNMENT RESET
    // for (CustomSwerveModule module : modules) {
    //   module.resetEncoders();
    // }  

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
    for (CustomSwerveModule module : modules) {
      module.updateState(alignedState);
    }
  }
}