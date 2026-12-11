// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swerve;

import static com.thrifty.core.MotorConfig.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.thrifty.core.Motor.AbsoluteEncoderType;
import com.thrifty.core.Motor.Direction;
import com.thrifty.core.Motor.FeedbackSensorType;
import com.thrifty.core.Motor.MotorType;
import com.thrifty.core.Motor.Slot;
import com.thrifty.core.MotorConfigBatch;
import com.thrifty.core.MotorControl;
import com.thrifty.nova.*;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.DrivebaseConstants.ModuleConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.rotation.AnalogEncoder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.units.Units;

public class SwerveModule {
  // Motors
  private final TalonFX m_driveMotor;
  private final Nova m_azimuthMotor;

  // Motor configs
  private final TalonFXConfiguration c_driveMotorConfig = new TalonFXConfiguration();

  // Encoder (only used for Thrifty absolute encoder)
  private final AnalogEncoder re_thriftyEncoder;

  // Encoder configuration
  private final double v_encoderTicksPerRevolution;
  // Used only for Thrifty encoder (RoboRIO reading), Nova just stores for persistence
  private double v_encoderOffsetTicks;
  private final String v_moduleName;

  // Per-module inversion configuration
  private final InvertedValue v_driveInverted;
  private final boolean v_azimuthInverted;
  private final boolean v_azimuthEncoderInverted;

  // PID controller for Thrifty encoder (RIO-side control)
  private final PIDController v_turningPID = new PIDController(0.6075, 0.0, 0.01);
  private Rotation2d v_desiredAngle = new Rotation2d();

  private final double m_couplingRatio;

  // PID controller for Thrifty encoder (RIO-side control)
  private final PIDController m_turningPID = new PIDController(0.5, 0.0, 0.05);
  private Rotation2d m_desiredAngle = new Rotation2d();

  // (removed unused m_hasCheckedSavedOffset flag)

  // Drive motor conversion factors

  private static final int NEO_ENCODER_TICKS_PER_REV = 42;

  // The azimuth encoder turns with the module, so its error is in module rotations.
  private static final double AZIMUTH_ALLOWABLE_ERROR_ROTATIONS =
      DrivebaseConstants.AZIMUTH_DEADBAND_DEG / 360.0;

  private static final double DRIVE_TICKS_TO_METERS =
      (DrivebaseConstants.WHEEL_DIAMETER_METERS * Math.PI)
          / (NEO_ENCODER_TICKS_PER_REV * DrivebaseConstants.DRIVE_GEAR_RATIO);

  public SwerveModule(
      int busId,
      int driveMotorId,
      int azimuthMotorId,
      int encoderPort,
      double encoderTicksPerRevolution,
      double constantsOffset,
      String moduleName,
      boolean driveInverted,
      boolean azimuthInverted,
      boolean azimuthEncoderInverted) {

    v_moduleName = moduleName;
    v_encoderTicksPerRevolution = encoderTicksPerRevolution;
    // Shoutout CTRE for making an inverted value not a standard boolean
    if (driveInverted == false) {
      v_driveInverted = InvertedValue.CounterClockwise_Positive;
    } else {
      v_driveInverted = InvertedValue.Clockwise_Positive;
    }

    v_azimuthInverted = azimuthInverted;
    v_azimuthEncoderInverted = azimuthEncoderInverted;
    // Drive inversion also flips the reported position, so the forward-frame ratio applies as is.
    m_couplingRatio = DrivebaseConstants.COUPLING_RATIO;

    // Initialize motors
    m_driveMotor = new TalonFX(driveMotorId, new CANBus(CANPort.CAN_S1));
    m_azimuthMotor = new Nova(busId, azimuthMotorId, MotorType.NEO);
    // Set full range and expected zero so ticks map 1:1 with the configured encoder
    // Only the Thrifty absolute encoder is read here; unused ports may repeat and collide.
    re_thriftyEncoder =
        ModuleConstants.ENCODER_SELECTED == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER
            ? new AnalogEncoder(encoderPort, v_encoderTicksPerRevolution, 0.0)
            : null;

    configureDriveMotor();
    configureAzimuthMotor(constantsOffset);
    // initializeOffset(encoderOffsetTicks);

    // Configure turning PID for continuous input (-180 to 180 degrees)
    m_turningPID.enableContinuousInput(-Math.PI, Math.PI);
    m_turningPID.setTolerance(AZIMUTH_ALLOWABLE_ERROR_ROTATIONS);
    System.out.println(v_moduleName + " module initialized successfully");
  }

  /** Configure the drive motor with PID and feedforward */
  private void configureDriveMotor() {
    System.out.println("[Swerve] Configuring " + v_moduleName + " drive motor...");
    // Factory reset drive motor
    m_driveMotor.getConfigurator().apply(new TalonFXConfiguration());

    // Configure drive PID and feedforward
    // PID tuned for rotation units instead of ticks (scaled up by NEO_ENCODER_TICKS_PER_REV = 42)
    c_driveMotorConfig.Slot0.kP = 0.1;
    c_driveMotorConfig.Slot0.kI = 0.0;
    c_driveMotorConfig.Slot0.kD = 0.0;

    // Set feedforward based on mechanism characteristics:
    // FF = 1.0 / maxRevPerSec (for velocity control in rotations/sec)
    double estimatedMaxMps = DrivebaseConstants.TOP_SPEED_METERS_PER_SEC;
    double maxRevPerSec =
        estimatedMaxMps
            / (DrivebaseConstants.WHEEL_DIAMETER_METERS
                * Math.PI
                / DrivebaseConstants.DRIVE_GEAR_RATIO);
    // m_driveMotor.pid0.setFF(1.0 / maxRevPerSec);
    c_driveMotorConfig.MotorOutput.Inverted = v_driveInverted;

    // Set current limits
    c_driveMotorConfig.CurrentLimits.StatorCurrentLimit =
        DrivebaseConstants.MAX_DRIVE_CURRENT_STATOR_AMPS;
    c_driveMotorConfig.CurrentLimits.SupplyCurrentLimit =
        DrivebaseConstants.MAX_DRIVE_CURRENT_SUPPLY_AMPS;

    // Apply motor configuration
    m_driveMotor.getConfigurator().apply(c_driveMotorConfig);

    System.out.println("[Swerve] " + v_moduleName + " drive motor configured successfully!");
  }

  /**
   * Configure the azimuth motor based on encoder type
   *
   * @param constantsOffset Takes in the offset of the encoder in rotations
   */
  private void configureAzimuthMotor(double constantsOffset) {
    System.out.println("[Swerve] Configuring " + v_moduleName + " azimuth motor...");
    // Create a config batch
    MotorConfigBatch configs =
        new MotorConfigBatch(
            // factoryReset(),
            useSlot(Slot.SLOT0),
            feedbackSensor(FeedbackSensorType.ABS),
            absWrapping(true),
            absoluteDirection(directionOf(v_azimuthEncoderInverted)),
            brakeMode(true));

    switch (ModuleConstants.ENCODER_SELECTED) {
      case REDUX_ENCODER:
        // Tuned with the Thrifty 10-pin encoder; untested with this one.
        configs.add(
            absoluteEncoderType(AbsoluteEncoderType.REDUX_ENCODER),
            pid0(25, 0, 200, 0, 0, AZIMUTH_ALLOWABLE_ERROR_ROTATIONS));

        break;

      case SRX_MAG_ENCODER:
        // Tuned with the Thrifty 10-pin encoder; untested with this one.
        configs.add(
            absoluteEncoderType(AbsoluteEncoderType.SRX_MAG_ENCODER),
            pid0(25, 0, 200, 0, 0, AZIMUTH_ALLOWABLE_ERROR_ROTATIONS));
        break;

      case REV_ENCODER:
        // Tuned with the Thrifty 10-pin encoder; untested with this one.
        configs.add(
            absoluteEncoderType(AbsoluteEncoderType.REV_ENCODER),
            pid0(25, 0, 200, 0, 0, AZIMUTH_ALLOWABLE_ERROR_ROTATIONS));

        break;

      case THRIFTY_ABSOLUTE_ENCODER:
        // No motor controller configuration needed - using RIO PID
        break;

      case THRIFTY_10PIN_ENCODER:
        configs.add(
            absoluteEncoderType(AbsoluteEncoderType.THRIFTY_10_PIN_ENCODER),
            pid0(25, 0, 200, 0, 0, AZIMUTH_ALLOWABLE_ERROR_ROTATIONS));

        break;

      default:
        System.err.println("Unknown encoder type for " + v_moduleName);
        break;
    }

    // Handle Offset

    // For controller-handled encoders (Redux/SRX/REV), invert motor direction.
    if (ModuleConstants.ENCODER_SELECTED
        != DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      configs.add(direction(directionOf(v_azimuthInverted)));
    }

    if (ModuleConstants.ENCODER_SELECTED
        == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      // Thrifty encoder: Use constants for initial setup, will check saved values
      // later in periodic
      v_encoderOffsetTicks = constantsOffset;
      System.out.println(
          v_moduleName
              + " Thrifty encoder initialized with constants: "
              + ticksToDegrees(constantsOffset)
              + " degrees");
    } else {
      // Redux/SRX/REV: Set constants to Nova if provided, otherwise Nova will use
      // whatever is saved
      configs.add(absOffset(constantsOffset));
      System.out.println(
          v_moduleName
              + " Nova encoder set to constants: "
              + rotationsToDegrees(constantsOffset)
              + " degrees");

      // Nova handles offset automatically, Java doesn't need to track it
      v_encoderOffsetTicks = 0;
    }

    m_azimuthMotor.configureMotor(configs);
    System.out.println("[Swerve] " + v_moduleName + " azimuth motor configured successfully!");
  }

  /** Get raw encoder reading in ticks */
  @Deprecated
  private double getRawEncoderTicks() {
    double raw;
    if (ModuleConstants.ENCODER_SELECTED
        == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      raw = re_thriftyEncoder.get();
    } else {
      raw = m_azimuthMotor.status().getAbsPosition() / v_encoderTicksPerRevolution;
    }
    // For THRIFTY_ABSOLUTE_ENCODER, use azimuthInverted to invert
    // sensor phase when required; otherwise, motor controller manages this.
    if (ModuleConstants.ENCODER_SELECTED == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER
        && v_azimuthInverted) {
      return -raw;
    }
    return raw;
  }

  /** Get current encoder position in rotations, accounting for offset */
  public double getEncoderPosition() {
    if (ModuleConstants.ENCODER_SELECTED
        == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      double raw = re_thriftyEncoder.get();

      // For THRIFTY_ABSOLUTE_ENCODER, use azimuthInverted to invert
      // sensor phase when required; otherwise, motor controller manages this.
      if (v_azimuthInverted) {
        raw = -raw;
      }
      // Thrifty encoder: motor controller doesn't apply offset, so we do it in software
      double adjustedTicks = raw - v_encoderOffsetTicks;
      return ticksToRotations(adjustedTicks);
    } else {
      return m_azimuthMotor.status().getAbsPosition();
    }
  }

  /** Get current swerve module state */
  public SwerveModuleVelocity getSwerveState() {
    double velocityRevPerSec = m_driveMotor.getVelocity().getValueAsDouble();
    double velocityMPS =
        velocityRevPerSec
            * (DrivebaseConstants.WHEEL_DIAMETER_METERS * Math.PI)
            / DrivebaseConstants.DRIVE_GEAR_RATIO;
    return new SwerveModuleVelocity(velocityMPS, Rotation2d.fromRotations(getEncoderPosition()));
  }

  /** Get current swerve module position */
  public SwerveModulePosition getSwervePosition() {
    double positionRotations = m_driveMotor.getPosition().getValueAsDouble();
    double positionMeters =
        positionRotations
            * (DrivebaseConstants.WHEEL_DIAMETER_METERS * Math.PI)
            / DrivebaseConstants.DRIVE_GEAR_RATIO;
    return new SwerveModulePosition(positionMeters, Rotation2d.fromRotations(getEncoderPosition()));
  }

  /** Set the desired state for this swerve module */
  public void setDesiredState(SwerveModuleVelocity desiredState) {
    // Skip optimization and hold position when not actually moving
    if (Math.abs(desiredState.velocity) < 0.01) {
      m_driveMotor.setThrottle(0);
      return;
    }

    // desiredState = desiredState.optimize(currentAngle);
    desiredState = optimize(desiredState);

    // Steering turns the drive motor with it; add that so the wheel keeps its speed.
    double targetRevPerSec =
        desiredState.velocity
                / (DrivebaseConstants.WHEEL_DIAMETER_METERS * Math.PI)
                * DrivebaseConstants.DRIVE_GEAR_RATIO
            + m_couplingRatio * getModuleVelocityRotationsPerSec();
    m_driveMotor.setControl(new VelocityVoltage(targetRevPerSec));

    m_desiredAngle = desiredState.angle;
    setAzimuthPosition(desiredState.angle.getRotations());
  }

  // The motor encoder, unlike the absolute angle, does not wrap or jump on setZeroOffset.
  private double getModuleRotations() {
    return azimuthMotorToModuleSign()
        * m_azimuthMotor.status().getIntPosition()
        / DrivebaseConstants.AZIMUTH_GEAR_RATIO;
  }

  private double getModuleVelocityRotationsPerSec() {
    return azimuthMotorToModuleSign()
        * m_azimuthMotor.status().getIntVelocity()
        / DrivebaseConstants.AZIMUTH_GEAR_RATIO;
  }

  // The azimuth loop keeps the motor's positive direction CCW. The Thrifty absolute
  // path never sets the motor direction and negates the encoder instead.
  private double azimuthMotorToModuleSign() {
    return ModuleConstants.ENCODER_SELECTED
                == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER
            && v_azimuthInverted
        ? -1.0
        : 1.0;
  }

  private SwerveModuleVelocity optimize(SwerveModuleVelocity desiredState) {
    // Both angles into [0, 1) so the difference below is well defined. The current
    // angle can be negative on the Thrifty encoder, which subtracts its offset in
    // software, so it needs wrapping too.
    double currAz = wrapToOne(getEncoderPosition());
    double desiredAz = wrapToOne(desiredState.angle.getRotations());

    // Shortest signed path from desired to current, in [-0.5, 0.5).
    double error = wrapToOne(currAz - desiredAz);
    if (error > 0.5) {
      error -= 1.0;
    }

    double velocity = desiredState.velocity;

    // More than a quarter turn away: aim the module the opposite way and drive in
    // reverse instead, which is never more than a quarter turn of travel.
    if (Math.abs(error) > 0.25) {
      desiredAz = wrapToOne(desiredAz + 0.5);
      velocity = -velocity;
    }

    if (desiredAz > 0.5) {
      desiredAz -= 1;
    }

    return new SwerveModuleVelocity(velocity, Rotation2d.fromRotations(desiredAz));
  }

  /**
   * Wraps rotations into the range [0, 1).
   *
   * <p>Examples: 1.2 -> 0.2 -0.1 -> 0.9 1.0 -> 0.0
   */
  private static double wrapToOne(double rotations) {
    rotations %= 1.0;

    if (rotations < 0.0) {
      rotations += 1.0;
    }

    return rotations;
  }

  /**
   * Point the module at an angle without driving. setDesiredState ignores anything under the
   * velocity deadband, so formations like X need this.
   */
  public void setAzimuthOnly(Rotation2d angle) {
    m_driveMotor.setThrottle(0);
    m_desiredAngle = angle;
    setAzimuthPosition(wrapToOne(angle.getRotations()));
  }

  /** Set azimuth motor to target angle in rotations */
  private void setAzimuthPosition(double targetRotations) {
    m_azimuthMotor.control(MotorControl.voltagePosition(targetRotations));
  }

  /** Set current position as the new zero offset */
  public void setZeroOffset() {
    double currentRawTicks = getRawEncoderTicks();

    if (ModuleConstants.ENCODER_SELECTED
        == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      // Thrifty encoder: Read through RoboRIO AnalogEncoder, not Nova
      // Java does "position = raw - offset"
      // To make current position = 0: 0 = raw - offset, so offset = raw
      v_encoderOffsetTicks = currentRawTicks;

      // Save to Nova for persistence, but Nova doesn't use it for Thrifty encoder
      // control
      // (This is just for storing the value between code deploys)
      // setAbsOffset expects ticks (as int)
      m_azimuthMotor.configure(absOffset((int) currentRawTicks));

      System.out.println(
          v_moduleName
              + " Thrifty encoder zeroed. Java offset: "
              + currentRawTicks
              + " ticks ("
              + ticksToDegrees(currentRawTicks)
              + " degrees)");
    } else {
      // Redux/SRX/REV: Nova automatically applies offset to readings
      // Nova does "position = raw + offset"
      // To make current position = 0: 0 = raw + offset, so offset = -raw
      // setAbsOffset expects ticks (as int)
      int newOffset = -(int) currentRawTicks;
      m_azimuthMotor.configure(absOffset(newOffset));

      System.out.println(
          v_moduleName
              + " Nova encoder zeroed. Raw: "
              + (int) currentRawTicks
              + " ticks, Nova offset: "
              + newOffset
              + " ticks");
    }

    // Verify the zero worked by checking position
    System.out.println(
        v_moduleName
            + " Position after zero: "
            + Math.toDegrees(getEncoderPosition())
            + " degrees");
  }

  /** Stop both motors */
  public void stop() {
    m_driveMotor.setThrottle(0.0);
    m_azimuthMotor.setThrottle(0.0);
  }

  /** Update SmartDashboard with module information and handle zero button */
  public void updateLogger() {
    String moduleAbbr = "";

    if (v_moduleName.contains("Front Left")) {
      moduleAbbr = "FL";
    } else if (v_moduleName.contains("Front Right")) {
      moduleAbbr = "FR";
    } else if (v_moduleName.contains("Back Left")) {
      moduleAbbr = "BL";
    } else if (v_moduleName.contains("Back Right")) {
      moduleAbbr = "BR";
    }

    // Display encoder values
    Logger.recordOutput("Swerve/" + moduleAbbr + "/Raw Encoder (ticks)", getRawEncoderTicks());
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Position (deg)",
        Math.toDegrees(getEncoderPosition()),
        Units.Degrees);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Position (rad)", getEncoderPosition(), Units.Radians);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Desired Angle (rad)",
        v_desiredAngle.getRadians(),
        Units.Radians);

    // Display offset info based on encoder type
    if (ModuleConstants.ENCODER_SELECTED
        == DrivebaseConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
      Logger.recordOutput("Swerve/" + moduleAbbr + "/Java Offset (ticks)", v_encoderOffsetTicks);
      Logger.recordOutput(
          "Swerve/" + moduleAbbr + "/Java Offset (deg)",
          ticksToDegrees(v_encoderOffsetTicks),
          Units.Degrees);
    }

    // Raw encoder readings from ThriftyNova (in rotations, 0-1 range)
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Raw getPositionAbs (rotations)",
        m_azimuthMotor.status().getAbsPosition(),
        Units.Rotations);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Raw getPosition (rotations)",
        m_azimuthMotor.status().getPosition(),
        Units.Rotations);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Raw getPositionInternal (rotations)",
        m_azimuthMotor.status().getIntPosition(),
        Units.Rotations);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Raw as Ticks (x4096)",
        m_azimuthMotor.status().getAbsPosition() * v_encoderTicksPerRevolution);

    // Display drive motor info
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Drive Velocity",
        getSwerveState().velocity,
        Units.MetersPerSecond);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Drive Position", getSwervePosition().distance, Units.Meters);

    // Drive motor health info
    Logger.recordOutput("Swerve/" + moduleAbbr + "/Drive Motor Output", m_driveMotor.getThrottle());
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Drive Motor Stator Current",
        m_driveMotor.getStatorCurrent().getValueAsDouble(),
        Units.Amps);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Drive Motor Torque Current",
        m_driveMotor.getTorqueCurrent().getValueAsDouble(),
        Units.Amps);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Drive Motor Temperature",
        m_driveMotor.getDeviceTemp().getValueAsDouble(),
        Units.Celsius);

    // Angle motor health info
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Azimuth Motor Output", m_azimuthMotor.getThrottle());
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Azimuth Motor Current",
        m_azimuthMotor.status().getStatorCurrent(),
        Units.Amps);
    Logger.recordOutput(
        "Swerve/" + moduleAbbr + "/Azimuth Motor Temperature",
        m_azimuthMotor.status().getTemperature(),
        Units.Celsius);
  }

  private static Direction directionOf(boolean inverted) {
    return inverted ? Direction.COUNTER_CLOCKWISE : Direction.CLOCKWISE;
  }

  // Utility methods for unit conversions
  private double ticksToRadians(double ticks) {
    return (ticks / v_encoderTicksPerRevolution) * (2 * Math.PI);
  }

  private double ticksToDegrees(double ticks) {
    return (ticks / v_encoderTicksPerRevolution) * 360.0;
  }

  private double ticksToRotations(double ticks) {
    return (ticks / v_encoderTicksPerRevolution);
  }

  private double rotationsToDegrees(double rotations) {
    return rotations * 360;
  }
}
