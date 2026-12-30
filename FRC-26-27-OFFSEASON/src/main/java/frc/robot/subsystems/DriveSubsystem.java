// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);
  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset);
  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kBackLeftChassisAngularOffset);
  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kBackRightChassisAngularOffset);
  private final Pigeon2 m_pigeon = new Pigeon2(Constants.Identification.pigeonId, "rio");
  private final Field2d m_field = new Field2d();
  private final SwerveDrivePoseEstimator m_poseEstimator = new SwerveDrivePoseEstimator(
    DriveConstants.kDriveKinematics, 
    m_pigeon.getRotation2d(), 
    new SwerveModulePosition[] {
      m_frontLeft.getPosition(),
      m_frontRight.getPosition(),
      m_rearLeft.getPosition(),
      m_rearRight.getPosition()
    },
    new Pose2d()
  );
  private double m_totalDistanceMeters = 0.0;
  private Pose2d m_lastPose = new Pose2d();
  private Rotation2d m_wheelOdometryHeading = new Rotation2d();
  public Rotation2d getWheelOdometryHeading() {
    return m_wheelOdometryHeading;
  }
  private Translation2d m_distanceOrigin = new Translation2d();
  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      m_frontLeft.getPosition(),
      m_frontRight.getPosition(),
      m_rearLeft.getPosition(),
      m_rearRight.getPosition()
    };
  }
  private SwerveModulePosition[] m_previousModulePositions = getModulePositions();

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {
    // Optimize CAN bus usage on the "rio" bus
    m_pigeon.optimizeBusUtilization();
    m_pigeon.getYaw().setUpdateFrequency(50); // 50 Hz matches WPILib's 20 ms loop
    m_pigeon.getAngularVelocityZWorld().setUpdateFrequency(50);
    
    // Usage reporting for MAXSwerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);

    SmartDashboard.putData("Field", m_field);

    // Elastic Swerve Drive visualization
    SmartDashboard.putData("Swerve Drive", new Sendable() {
      @Override
      public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("SwerveDrive");
        builder.addDoubleProperty("Front Left Angle", () -> m_frontLeft.getState().angle.getRadians(), null);
        builder.addDoubleProperty("Front Left Velocity", () -> m_frontLeft.getState().speedMetersPerSecond, null);
        builder.addDoubleProperty("Front Right Angle", () -> m_frontRight.getState().angle.getRadians(), null);
        builder.addDoubleProperty("Front Right Velocity", () -> m_frontRight.getState().speedMetersPerSecond, null);
        builder.addDoubleProperty("Back Left Angle", () -> m_rearLeft.getState().angle.getRadians(), null);
        builder.addDoubleProperty("Back Left Velocity", () -> m_rearLeft.getState().speedMetersPerSecond, null);
        builder.addDoubleProperty("Back Right Angle", () -> m_rearRight.getState().angle.getRadians(), null);
        builder.addDoubleProperty("Back Right Velocity", () -> m_rearRight.getState().speedMetersPerSecond, null);
        builder.addDoubleProperty("Robot Angle", () -> m_pigeon.getRotation2d().getRadians(), null);
      }
    });

    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      throw new RuntimeException("Missing PathPlanner GUI settings", e);
    }

    AutoBuilder.configure(
      this::getPose,
      this::resetOdometry,
      this::getRobotRelativeSpeeds,
      (speeds, feedforwards) -> driveRobotRelative(speeds),
      new PPHolonomicDriveController(
        new PIDConstants(8.0, 0.0, 0.0), new PIDConstants(7.0, 0.0, 0.0)
      ),
      config,
      () -> {
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
          return alliance.get() == DriverStation.Alliance.Red;
        }
        return false;
      },
      this
    );
  }

  @Override
  public void periodic() {
    // Update wheel odometry
    m_poseEstimator.update(
      m_pigeon.getRotation2d(),
      getModulePositions()
    );
    // Get the estimated robot position
    Pose2d currentPose = getPose();
    // Update robot and wheel positions on Field2d
    m_field.setRobotPose(currentPose);
    // Calculate hypotenuse (straight line displacement)
    double deltaX = currentPose.getX() - m_distanceOrigin.getX();
    double deltaY = currentPose.getY() - m_distanceOrigin.getY();
    double hypotenuseMeters = Math.hypot(deltaX, deltaY);
    // Calculate total path distance
    m_totalDistanceMeters += currentPose.getTranslation().getDistance(m_lastPose.getTranslation());
    m_lastPose = currentPose;
    // Display wheel-based heading
    updateWheelOdometryHeading();

    // Round all the values we want to display
    double roundedPigeonHeading = Math.round((m_pigeon.getRotation2d().getDegrees() * 100.00) / 100.00);
    double wheelOdomHeading = Math.round((m_wheelOdometryHeading.getDegrees() * 100.00) / 100.00);
    double estimatedRobotHeading = Math.round((currentPose.getRotation().getDegrees() * 100.00) / 100.00);
    double robotPoseX = Math.round((Units.metersToInches(currentPose.getX()) * 1000.0) / 1000.0);
    double robotPoseY = Math.round((Units.metersToInches(currentPose.getY()) * 1000.0) / 1000.0);
    double hypotenuseDistance = Math.round((Units.metersToInches(hypotenuseMeters) * 1000.0) / 1000.0);
    double totalPathDistance = Math.round((Units.metersToInches(m_totalDistanceMeters) * 1000.0) / 1000.0);

    // Display Pigeon measurements
    SmartDashboard.putNumber("Pigeon Heading (deg)", roundedPigeonHeading);
    // Display wheel-only odometry heading
    SmartDashboard.putNumber("Wheel Odom Heading (deg)", wheelOdomHeading);
    // Display pose estimator measurements (both Pigeon and wheel odometry)
    SmartDashboard.putNumber("Estimated Robot Heading (deg)", estimatedRobotHeading);
    SmartDashboard.putNumber("Robot Pose X Coordinate (in)", robotPoseX);
    SmartDashboard.putNumber("Robot Pose Y Coordinate (in)", robotPoseY);
    SmartDashboard.putNumber("Hypotenuse Distance (in)", hypotenuseDistance);
    SmartDashboard.putNumber("Total Path Distance (in)", totalPathDistance);
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_poseEstimator.getEstimatedPosition();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    m_poseEstimator.resetPosition(m_pigeon.getRotation2d(), getModulePositions(), pose);
    m_lastPose = pose;
    m_totalDistanceMeters = 0.0;
    m_distanceOrigin = pose.getTranslation();
  }

  /*
   * Resets the straight line distance origin to the robot's current position
   */
  public void resetStraightDistance() {
    m_distanceOrigin = getPose().getTranslation();
  }

  /**
   * Returns the current robot-relative ChassisSpeeds for PathPlanner
   */
  public ChassisSpeeds getRobotRelativeSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(
      m_frontLeft.getState(),
      m_frontRight.getState(),
      m_rearLeft.getState(),
      m_rearRight.getState());
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed        Speed of the robot in the x direction (forward).
   * @param ySpeed        Speed of the robot in the y direction (sideways).
   * @param rot           Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.
   */

  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    // Convert the commanded speeds into the correct units for the drivetrain
    double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

    var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered,
                Rotation2d.fromDegrees(m_pigeon.getRotation2d().getDegrees()))
            : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the swerve ModuleStates.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    Translation2d currentTranslation = getPose().getTranslation();
    m_pigeon.reset();
    m_poseEstimator.resetPosition(
      m_pigeon.getRotation2d(),
      getModulePositions(),
      new Pose2d(currentTranslation, new Rotation2d())
    );
  }

  /**
   * Returns the heading of the robot.
   *
   * @return the robot's heading in degrees, from -180 to 180
   */
  public double getHeading() {
    return m_pigeon.getRotation2d().getDegrees();
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return The turn rate of the robot, in degrees per second
   */
  public double getTurnRate() {
    return m_pigeon.getAngularVelocityZWorld().getValueAsDouble() * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }

  private void updateWheelOdometryHeading() {
    SwerveModulePosition[] currentPositions = getModulePositions();
    // Calculate the change in each wheel's position
    SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moduleDeltas[i] = new SwerveModulePosition(
        currentPositions[i].distanceMeters - m_previousModulePositions[i].distanceMeters, currentPositions[i].angle
      );
    }
    // Calculate robot movement from wheel measurements
    ChassisSpeeds wheelSpeeds = 
      DriveConstants.kDriveKinematics.toChassisSpeeds(
        new SwerveModuleState(moduleDeltas[0].distanceMeters, moduleDeltas[0].angle),
        new SwerveModuleState(moduleDeltas[1].distanceMeters, moduleDeltas[1].angle),
        new SwerveModuleState(moduleDeltas[2].distanceMeters, moduleDeltas[2].angle),
        new SwerveModuleState(moduleDeltas[3].distanceMeters, moduleDeltas[3].angle)
      );
    // Integrate rotational movement
    m_wheelOdometryHeading = m_wheelOdometryHeading.plus(Rotation2d.fromRadians(wheelSpeeds.omegaRadiansPerSecond));
    // Save current wheel positions
    m_previousModulePositions = currentPositions;
  }

  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds) {
    m_poseEstimator.addVisionMeasurement(visionPose, timestampSeconds);
  }
}

