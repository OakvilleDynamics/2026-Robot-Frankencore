// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.DrivebaseConstants.ModuleConstants;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
// import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

/** Represents a swerve drive style drivetrain. */
public class Drivetrain extends SubsystemBase {
  private final TunableBoolean m_resetOdometry = Tunables.addBoolean("Reset Odometry", false);
  private final TunableBoolean m_setXFormation = Tunables.addBoolean("Set X Formation", false);
  private final TunableBoolean m_stopAllModules = Tunables.addBoolean("Stop All Modules", false);

  public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second
  public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S1);
  public static final Pigeon2 pigeon = new Pigeon2(1, CAN_BUS);

  private final SwerveModule m_frontLeft =
      new SwerveModule(
          ModuleConstants.FrontLeftModule.FRONT_LEFT_SWERVE_BUS_ID,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_DRIVE_MOTOR_ID,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_AZIMUTH_MOTOR_ID,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_ENCODER_PORT,
          ModuleConstants.ENCODER_TICKS_PER_ROTATION,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_ENCODER_OFFSET,
          "Front Left",
          ModuleConstants.FrontLeftModule.FRONT_LEFT_DRIVE_MOTOR_INVERTED,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_AZIMUTH_MOTOR_INVERTED,
          ModuleConstants.FrontLeftModule.FRONT_LEFT_AZIMUTH_ENCODER_INVERTED);

  private final SwerveModule m_frontRight =
      new SwerveModule(
          ModuleConstants.FrontRightModule.FRONT_RIGHT_SWERVE_BUS_ID,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_DRIVE_MOTOR_ID,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_AZIMUTH_MOTOR_ID,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_ENCODER_PORT,
          ModuleConstants.ENCODER_TICKS_PER_ROTATION,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_ENCODER_OFFSET,
          "Front Right",
          ModuleConstants.FrontRightModule.FRONT_RIGHT_DRIVE_MOTOR_INVERTED,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_AZIMUTH_MOTOR_INVERTED,
          ModuleConstants.FrontRightModule.FRONT_RIGHT_AZIMUTH_ENCODER_INVERTED);

  private final SwerveModule m_backLeft =
      new SwerveModule(
          ModuleConstants.BackLeftModule.BACK_LEFT_SWERVE_BUS_ID,
          ModuleConstants.BackLeftModule.BACK_LEFT_DRIVE_MOTOR_ID,
          ModuleConstants.BackLeftModule.BACK_LEFT_AZIMUTH_MOTOR_ID,
          ModuleConstants.BackLeftModule.BACK_LEFT_ENCODER_PORT,
          ModuleConstants.ENCODER_TICKS_PER_ROTATION,
          ModuleConstants.BackLeftModule.BACK_LEFT_ENCODER_OFFSET,
          "Back Left",
          ModuleConstants.BackLeftModule.BACK_LEFT_DRIVE_MOTOR_INVERTED,
          ModuleConstants.BackLeftModule.BACK_LEFT_AZIMUTH_MOTOR_INVERTED,
          ModuleConstants.BackLeftModule.BACK_LEFT_AZIMUTH_ENCODER_INVERTED);

  private final SwerveModule m_backRight =
      new SwerveModule(
          ModuleConstants.BackRightModule.BACK_RIGHT_SWERVE_BUS_ID,
          ModuleConstants.BackRightModule.BACK_RIGHT_DRIVE_MOTOR_ID,
          ModuleConstants.BackRightModule.BACK_RIGHT_AZIMUTH_MOTOR_ID,
          ModuleConstants.BackRightModule.BACK_RIGHT_ENCODER_PORT,
          ModuleConstants.ENCODER_TICKS_PER_ROTATION,
          ModuleConstants.BackRightModule.BACK_RIGHT_ENCODER_OFFSET,
          "Back Right",
          ModuleConstants.BackRightModule.BACK_RIGHT_DRIVE_MOTOR_INVERTED,
          ModuleConstants.BackRightModule.BACK_RIGHT_AZIMUTH_MOTOR_INVERTED,
          ModuleConstants.BackRightModule.BACK_RIGHT_AZIMUTH_ENCODER_INVERTED);

  private final Supplier<Rotation2d> m_gyroSupplier;

  private final SwerveDriveKinematics m_kinematics =
      new SwerveDriveKinematics(
          DrivebaseConstants.FRONT_LEFT_LOCATION, DrivebaseConstants.FRONT_RIGHT_LOCATION,
          DrivebaseConstants.BACK_LEFT_LOCATION, DrivebaseConstants.BACK_RIGHT_LOCATION);

  private final SwerveDriveOdometry m_odometry;

  private final SwerveModulePosition[] m_lastPos;

  private final SwerveDrivePoseEstimator poseEstimator;

  /*
  private RobotConfig config =
      new RobotConfig(
          Constants.ROBOT_MASS,
          Constants.ROBOT_MOI,
          new ModuleConfig(
              DrivebaseConstants.WHEEL_DIAMETER_INCHES,
              DrivebaseConstants.TOP_SPEED_METERS_PER_SEC,
              DrivebaseConstants.WHEEL_FRICTION_COEFFICIENT,
              DCMotor.getKrakenX60(1).withReduction(DrivebaseConstants.DRIVE_GEAR_RATIO),
              DrivebaseConstants.MAX_DRIVE_CURRENT_SUPPLY_AMPS,
              1));
    */

  private final TelemetryTable m_driveTelemetry = Telemetry.getTable("SwerveDrive");

  /**
   * Constructs the Drivetrain with a supplier that returns the current robot heading.
   *
   * @param gyroSupplier A lambda or method reference that returns current heading as Rotation2d
   * @param initialPose The initial pose of the robot
   */
  public Drivetrain(Supplier<Rotation2d> gyroSupplier, Pose2d initialPose) {
    System.out.println("[Swerve] Initializing Swerve Drive...");

    this.m_gyroSupplier = gyroSupplier;

    m_odometry =
        new SwerveDriveOdometry(
            m_kinematics,
            m_gyroSupplier.get(),
            new SwerveModulePosition[] {
              m_frontLeft.getSwervePosition(),
              m_frontRight.getSwervePosition(),
              m_backLeft.getSwervePosition(),
              m_backRight.getSwervePosition()
            },
            initialPose);

    m_lastPos =
        new SwerveModulePosition[] {
          m_frontLeft.getSwervePosition(),
          m_frontRight.getSwervePosition(),
          m_backLeft.getSwervePosition(),
          m_backRight.getSwervePosition()
        };

    poseEstimator =
        new SwerveDrivePoseEstimator(m_kinematics, m_gyroSupplier.get(), m_lastPos, initialPose);

    /*
    // Configure AutoBuilder last
    AutoBuilder.configure(
        // Robot pose supplier
        this::getPose,
        // Method to reset odometry (will be called if your auto has a starting pose)
        this::resetOdometry,
        // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
        this::getChassisSpeeds,
        // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds.
        // Also optionally outputs individual module feedforwards
        (speeds, feedforwards) -> driveVelocity(speeds),
        // PPHolonomicController is the built in path following controller for holonomic drive
        // trains
        new PPHolonomicDriveController(
            new PIDConstants(5.0, 0.0, 0.0), // Translation PID constants
            new PIDConstants(5.0, 0.0, 0.0) // Rotation PID constants
            ),
        // The robot configuration
        config,
        () -> {
          // Boolean supplier that controls when the path will be mirrored for the red alliance
          // This will flip the path being followed to the red side of the field.
          // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

          var alliance = DriverStation.getAlliance();
          if (alliance.isPresent()) {
            return alliance.get() == DriverStation.Alliance.Red;
          }
          return false;
        },
        // Reference to this subsystem to set requirements
        this);
    */

    // Add swerve module states to Elastic
    m_driveTelemetry.log("Front Left Angle", m_frontLeft.getSwervePosition().angle.getDegrees());
    m_driveTelemetry.log("Front Left Velocity", m_frontLeft.getSwerveState().velocity);

    m_driveTelemetry.log("Front Right Angle", m_frontRight.getSwervePosition().angle.getDegrees());
    m_driveTelemetry.log("Front Right Velocity", m_frontRight.getSwerveState().velocity);

    m_driveTelemetry.log("Back Left Angle", m_backLeft.getSwervePosition().angle.getDegrees());
    m_driveTelemetry.log("Back Left Velocity", m_backLeft.getSwerveState().velocity);

    m_driveTelemetry.log("Back Right Angle", m_backRight.getSwervePosition().angle.getDegrees());
    m_driveTelemetry.log("Back Right Velocity", m_backRight.getSwerveState().velocity);

    m_driveTelemetry.log("Robot Angle", m_gyroSupplier.get().getDegrees());

    System.out.println("[Swerve] Swerve Drive Initialized!");
  }

  /**
   * Drives the robot using desired speeds and rotation.
   *
   * @param xSpeed Speed in the X direction (forward).
   * @param ySpeed Speed in the Y direction (sideways).
   * @param rot Angular speed (radians/sec).
   * @param fieldRelative Whether movement should be relative to the field.
   * @param periodSeconds The loop period (dt).
   */
  public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
    var chassisVelocities = new ChassisVelocities(xSpeed, ySpeed, rot);

    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(pigeon.getRotation2d());
    }

    chassisVelocities = chassisVelocities.discretize(periodSeconds);

    // Prevent over-speed by scaling wheel speeds to the configured maximum
    var velocities =
        SwerveDriveKinematics.desaturateWheelVelocities(
            m_kinematics.toWheelVelocities(chassisVelocities),
            DrivebaseConstants.TOP_SPEED_METERS_PER_SEC);

    m_frontLeft.setDesiredState(velocities[0]);
    m_frontRight.setDesiredState(velocities[1]);
    m_backLeft.setDesiredState(velocities[2]);
    m_backRight.setDesiredState(velocities[3]);
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    m_odometry.update(
        m_gyroSupplier.get(),
        new SwerveModulePosition[] {
          m_frontLeft.getSwervePosition(),
          m_frontRight.getSwervePosition(),
          m_backLeft.getSwervePosition(),
          m_backRight.getSwervePosition()
        });
  }

  /** Gets the current robot pose */
  public Pose2d getPose() {
    return m_odometry.getPose();
  }

  /** Resets the odometry to a specific pose */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(
        m_gyroSupplier.get(),
        new SwerveModulePosition[] {
          m_frontLeft.getSwervePosition(),
          m_frontRight.getSwervePosition(),
          m_backLeft.getSwervePosition(),
          m_backRight.getSwervePosition()
        },
        pose);
  }

  /** Stops all swerve modules */
  public void stopModules() {
    m_frontLeft.stop();
    m_frontRight.stop();
    m_backLeft.stop();
    m_backRight.stop();
  }

  /** Sets all modules to X formation for defense */
  public void setX() {
    m_frontLeft.setAzimuthOnly(Rotation2d.fromDegrees(45));
    m_frontRight.setAzimuthOnly(Rotation2d.fromDegrees(-45));
    m_backLeft.setAzimuthOnly(Rotation2d.fromDegrees(-45));
    m_backRight.setAzimuthOnly(Rotation2d.fromDegrees(45));
  }

  /** Gets current chassis speeds */
  public ChassisVelocities getChassisVelocities() {
    return m_kinematics.toChassisVelocities(
        m_frontLeft.getSwerveState(),
        m_frontRight.getSwerveState(),
        m_backLeft.getSwerveState(),
        m_backRight.getSwerveState());
  }

  /** Zeros the gyro to reset the robot's heading to zero. */
  public void zeroGyro() {
    pigeon.setYaw(0.0);
  }

  /** Should be called periodically to update odometry and telemetry */
  public void periodic() {
    // Update odometry
    updateOdometry();

    // Update module calibration info
    m_frontLeft.updateLogger();
    m_frontRight.updateLogger();
    m_backLeft.updateLogger();
    m_backRight.updateLogger();

    // Robot pose information
    Pose2d currentPose = getPose();
    Logger.recordOutput("Robot X (m)", currentPose.getX());
    Logger.recordOutput("Robot Y (m)", currentPose.getY());
    Logger.recordOutput("Robot Rotation (deg)", currentPose.getRotation().getDegrees());

    // Gyro information
    Logger.recordOutput("Gyro Angle (deg)", m_gyroSupplier.get().getDegrees());

    // Current chassis speeds
    ChassisVelocities speeds = getChassisVelocities();
    Logger.recordOutput("Chassis X Speed (m/s)", speeds.vx);
    Logger.recordOutput("Chassis Y Speed (m/s)", speeds.vy);
    Logger.recordOutput("Chassis Angular Speed (rad/s)", speeds.omega);

    // Module states for debugging
    Logger.recordOutput("FL Speed (m/s)", m_frontLeft.getSwerveState().velocity);
    Logger.recordOutput("FL Angle (deg)", m_frontLeft.getSwerveState().angle.getDegrees());

    Logger.recordOutput("FR Speed (m/s)", m_frontRight.getSwerveState().velocity);
    Logger.recordOutput("FR Angle (deg)", m_frontRight.getSwerveState().angle.getDegrees());

    Logger.recordOutput("BL Speed (m/s)", m_backLeft.getSwerveState().velocity);
    Logger.recordOutput("BL Angle (deg)", m_backLeft.getSwerveState().angle.getDegrees());

    Logger.recordOutput("BR Speed (m/s)", m_backRight.getSwerveState().velocity);
    Logger.recordOutput("BR Angle (deg)", m_backRight.getSwerveState().angle.getDegrees());

    // Control buttons
    handleDashboardButtons();
  }

  /** Handle dashboard button inputs */
  private void handleDashboardButtons() {
    if (m_resetOdometry.get()) {
      resetOdometry(new Pose2d());
      m_resetOdometry.set(false);
      System.out.println("Odometry reset to origin");
    }

    if (m_setXFormation.get()) {
      setX();
      m_setXFormation.set(false);
      System.out.println("Set to X formation");
    }

    if (m_stopAllModules.get()) {
      stopModules();
      m_stopAllModules.set(false);
      System.out.println("All modules stopped");
    }
  }

  /**
   * Adds a vision measurement to update the robot's pose
   *
   * @param visionMeasurement Adds a measurement from a vision coprocessor
   * @param timestamp The timestamp of the vision measurement in seconds
   * @param stdDevs Standard deviations of the pose estimate (x position in meters, y position in
   *     meters, and heading in radians).
   */
  public void addVisionMeasurement(
      Pose2d visionMeasurement, double timestamp, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(visionMeasurement, timestamp, stdDevs);
  }
}
