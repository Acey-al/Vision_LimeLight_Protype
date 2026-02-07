package frc.robot;

import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.AnalogGyro;

/** Represents a swerve drive style drivetrain. */
public class Drivetrain {
  public static final double kMaxSpeed = 3.0; // 3 meters per second
  public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second

  // Robot geometry: positions of each wheel relative to robot center (meters)
  private final Translation2d m_frontLeftLocation = new Translation2d(0.381, 0.381);
  private final Translation2d m_frontRightLocation = new Translation2d(0.381, -0.381);
  private final Translation2d m_backLeftLocation = new Translation2d(-0.381, 0.381);
  private final Translation2d m_backRightLocation = new Translation2d(-0.381, -0.381);

  // Swerve modules (assumes a SwerveModule class exists in the project)
  private final SwerveModule m_frontLeft = new SwerveModule(1, 2, 0, 1, 2, 3);
  private final SwerveModule m_frontRight = new SwerveModule(3, 4, 4, 5, 6, 7);
  private final SwerveModule m_backLeft = new SwerveModule(5, 6, 8, 9, 10, 11);
  private final SwerveModule m_backRight = new SwerveModule(7, 8, 12, 13, 14, 15);

  private final AnalogGyro m_gyro = new AnalogGyro(0);

  private final SwerveDriveKinematics m_kinematics =
      new SwerveDriveKinematics(
          m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation);

  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          m_kinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_backLeft.getPosition(),
            m_backRight.getPosition()
          });

  public Drivetrain() {
    m_gyro.reset();
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */
  public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
    ChassisSpeeds chassis =
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rot, m_gyro.getRotation2d())
            : new ChassisSpeeds(xSpeed, ySpeed, rot);

    // discretize to respect control loop period like the original code did
    ChassisSpeeds chassisDiscrete = ChassisSpeeds.discretize(chassis, periodSeconds);

    // compute per-module states (manual helper)
    var swerveModuleStates = computeSwerveModuleStates(chassisDiscrete);

    // command modules
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_backLeft.setDesiredState(swerveModuleStates[2]);
    m_backRight.setDesiredState(swerveModuleStates[3]);
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    m_odometry.update(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_backLeft.getPosition(),
          m_backRight.getPosition()
        });
  }

  /**
   * Compute swerve module states from chassis speeds without using SwerveDriveKinematics
   * (manual inverse kinematics). Returns states in the order: frontLeft, frontRight,
   * backLeft, backRight.
   */
  private SwerveModuleState[] computeSwerveModuleStates(ChassisSpeeds chassisSpeeds) {
    Translation2d[] wheelLocations =
        new Translation2d[] {
          m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation
        };

    SwerveModuleState[] states = new SwerveModuleState[4];
    double maxSpeedSeen = 0.0;

    // For each wheel: v_wheel = v_chassis + omega x r_wheel
    // omega x r = omega * (-r_y, r_x) if omega is rotation about +Z and
    // chassis vx is forward, vy is left.
    for (int i = 0; i < 4; i++) {
      double rx = wheelLocations[i].getX();
      double ry = wheelLocations[i].getY();

      // rotational component
      double rotVx = -chassisSpeeds.omegaRadPerSec * ry;
      double rotVy = chassisSpeeds.omegaRadPerSec * rx;

      // total wheel velocity components
      double wheelVx = chassisSpeeds.vxMetersPerSecond + rotVx;
      double wheelVy = chassisSpeeds.vyMetersPerSecond + rotVy;

      double wheelSpeed = Math.hypot(wheelVx, wheelVy);
      double wheelAngle = Math.atan2(wheelVy, wheelVx); // radians

      states[i] = new SwerveModuleState(wheelSpeed, new Rotation2d(wheelAngle));
      if (wheelSpeed > maxSpeedSeen) {
        maxSpeedSeen = wheelSpeed;
      }
    }

    // Desaturate / normalize speeds if any exceed kMaxSpeed
    if (maxSpeedSeen > kMaxSpeed) {
      double scale = kMaxSpeed / maxSpeedSeen;
      for (int i = 0; i < 4; i++) {
        states[i] = new SwerveModuleState(states[i].speedMetersPerSecond * scale, states[i].angle);
      }
    }

    return states;
  }
}
