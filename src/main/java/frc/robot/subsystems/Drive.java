// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.InvertedValue;

import dev.doglog.DogLog;
import edu.wpi.first.math.estimator.MecanumDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

public class Drive extends SubsystemBase {
  ChassisSpeeds desiredSpeeds = new ChassisSpeeds();
  //raduis is 15
  MecanumDriveKinematics kinematics = new MecanumDriveKinematics(
      // Front left
      new Translation2d(Constants.DriveConstants.wx, Constants.DriveConstants.wy),
      // Front right
      new Translation2d(Constants.DriveConstants.wx, -Constants.DriveConstants.wy),
      // Back left
      new Translation2d(-Constants.DriveConstants.wx, Constants.DriveConstants.wy),
      // Back right
      new Translation2d(-Constants.DriveConstants.wx, -Constants.DriveConstants.wy)
      );
  MecanumDrivePoseEstimator pose;

  Pigeon2 gyro;
  DrivePod fl = new DrivePod(Constants.DriveConstants.kFrontLeftMotor, InvertedValue.CounterClockwise_Positive);
  DrivePod fr = new DrivePod(Constants.DriveConstants.kFrontRightMotor, InvertedValue.Clockwise_Positive);
  DrivePod bl = new DrivePod(Constants.DriveConstants.kBackLeftMotor, InvertedValue.CounterClockwise_Positive);
  DrivePod br = new DrivePod(Constants.DriveConstants.kBackRightMotor, InvertedValue.Clockwise_Positive);
  
  MecanumDriveWheelPositions positions = new MecanumDriveWheelPositions(
    fl.getPos(),
    fr.getPos(),
    bl.getPos(),
    br.getPos()
  );
  
  public Drive (Pigeon2 gyro) {
    this.gyro = gyro;
    
    this.pose = new MecanumDrivePoseEstimator(kinematics, gyro.getRotation2d(), positions, new Pose2d());
  
    fl.setDriveFeedforward(0.01, 0.1);
    fr.setDriveFeedforward(0.01, 0.1);
    bl.setDriveFeedforward(0.01, 0.1);
    br.setDriveFeedforward(0.01, 0.1);

    LimelightHelpers.SetIMUMode("", 2);
  }
    
  /** Creates a new Drive. */
  public void runVelocity(double vx, double vy, double omega) {
    desiredSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        vx,
        vy,
        omega,
        pose.getEstimatedPosition().getRotation()
        );
    DogLog.log("drive/desiredSpeeds", desiredSpeeds);
  }


  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    MecanumDriveWheelSpeeds speeds = kinematics.toWheelSpeeds(desiredSpeeds);
    
    DogLog.log("drive/DesiredWheelSpeeds", speeds);

    fl.setVelocity(speeds.frontLeftMetersPerSecond);
    fr.setVelocity(speeds.frontRightMetersPerSecond);
    bl.setVelocity(speeds.rearLeftMetersPerSecond);
    br.setVelocity(speeds.rearRightMetersPerSecond);

    fl.update();
    fr.update();
    bl.update();
    br.update();

    MecanumDriveWheelPositions positions = new MecanumDriveWheelPositions(
      fl.getPos(),
      fr.getPos(),
      bl.getPos(),
      br.getPos()
    );

    MecanumDriveWheelSpeeds currentSpeeds = new MecanumDriveWheelSpeeds(
      fl.getVel(),
      fr.getVel(),
      bl.getVel(),
      br.getVel()
    );

    DogLog.log("drive/WheelPositions", positions);
    DogLog.log("drive/WheelSpeeds", currentSpeeds);

    PoseEstimate visionPose;
    if (DriverStation.getAlliance().get() == Alliance.Red) {
      visionPose = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("");
    } else {
      visionPose = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2("");
    }
    
    pose.update(gyro.getRotation2d(), positions);
    if (visionPose != null && visionPose.tagCount != 0) {
      DogLog.log("drive/visionPose", visionPose.pose);
      pose.addVisionMeasurement(visionPose.pose, visionPose.timestampSeconds);
    }
    DogLog.log("drive/pose", pose.getEstimatedPosition());
  }
}
