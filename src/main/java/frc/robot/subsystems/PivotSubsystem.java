package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix.sensors.CANCoder;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkMax;

import frc.robot.Constants;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PivotSubsystem extends SubsystemBase{
    /**
     * Follower is right, leader is left
     */

     SparkMax left = new SparkMax(Constants.IDS.LEFT, MotorType.kBrushless);
     SparkMax right = new SparkMax(Constants.IDS.RIGHT, MotorType.kBrushless);
     CANcoder encoder = new CANcoder(Constants.IDS.ENCODER);

     PIDController controller = new PIDController(0.001,0,0);

    //  int kp = 0;
    //  int ki = 0;
    //  int kd = 0;

    //  double setPointDegrees = 0.0;

    //  double sumError = 0.0;
    //  double previousError = 0.0;


     public PivotSubsystem(){


        left.configure(
            new SparkMaxConfig().inverted(true), 
            SparkBase.ResetMode.kResetSafeParameters, 
            SparkBase.PersistMode.kPersistParameters);
        right.configure(
            new SparkMaxConfig().follow(left, true),
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters);
        encoder.getConfigurator()
            .apply(
                new MagnetSensorConfigs().withMagnetOffset(Rotations.of(0.5)).withAbsoluteSensorDiscontinuityPoint(Rotations.of(1))
            );
        SmartDashboard.putData("PID Controller", controller);
     }

     @Override
     public void periodic(){
        // double error = setPointDegrees - encoder.getAbsolutePosition().getValue().in(Degrees);
        // double proportional = kp * error;
        // double integral = (sumError += error) * ki;
        // double derivitave = kd * (error - previousError);

        // right.set(proportional + integral + derivitave);
        // controller.setP(SmartDashboard.getNumber("kp", controller.getP()));
        // controller.setI(SmartDashboard.getNumber("ki", controller.getI()));
        // controller.setD(SmartDashboard.getNumber("kd", controller.getD()));

        right.set(controller.calculate(encoder.getAbsolutePosition().getValue().in(Degrees)));
        // SmartDashboard.putNumber("kp", controller.getP());
        // SmartDashboard.putNumber("ki", controller.getI());
        // SmartDashboard.putNumber("kid", controller.getD());

     } //runs a lot

     public void setSetpoint(double setpoint){
        controller.setSetpoint(setpoint);
     }

}
