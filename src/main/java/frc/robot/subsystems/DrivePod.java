package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

public class DrivePod {
    TalonFX motor;
    StatusSignal<Angle> motorPosition;
    StatusSignal<AngularVelocity> motorVelocity;
    TalonFXConfiguration driveConfig;
    

    DrivePod (int id, InvertedValue inverted) {
        motor = new TalonFX(id);
        motorPosition = motor.getPosition();
        motorVelocity = motor.getVelocity();

        driveConfig = new TalonFXConfiguration();
        driveConfig.Feedback.SensorToMechanismRatio = 12;
        driveConfig.MotorOutput.Inverted = inverted;
        motor.getConfigurator().apply(driveConfig);
    }

    public void setDrivePID(double p, double i, double d) {
        driveConfig.Slot0.kP = p;
        driveConfig.Slot0.kI = i;
        driveConfig.Slot0.kD = d;
        motor.getConfigurator().apply(driveConfig);
    }

    public void setDriveFeedforward(double ks, double kv) {
        driveConfig.Slot0.kS = ks;
        driveConfig.Slot0.kV = kv;  
        motor.getConfigurator().apply(driveConfig);
    }

    public void setVelocity(double velocity) {
        motor.setControl(new VelocityDutyCycle(velocity));
    }

    public void update() {
        BaseStatusSignal.refreshAll(
            motorPosition,
            motorVelocity
        );
    }

    public double getPos() {
        return Units.rotationsToRadians(motorPosition.getValueAsDouble()) * 0.1524; //wheel radius in meters;
    }

    public double getVel() {
        return Units.rotationsPerMinuteToRadiansPerSecond(motorVelocity.getValueAsDouble()) * 0.1524;
    }
}
