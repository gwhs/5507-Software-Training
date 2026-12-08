// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.concurrent.ConcurrentHashMap;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import dev.doglog.DogLog;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;


/** Add your docs here. */
public class RollerSubsystem extends SubsystemBase{
    private final TalonFX motor;
    private final TalonFX motor2;

    private final Alert motorNotConnected = new Alert("Roller Motor Not Connected", AlertType.kError);
    private final Alert motor2NotConnected = new Alert("Roller Motor 2 Not Connected", AlertType.kError);

    private final StatusSignal<Voltage> motorVoltage;
    private final StatusSignal<Temperature> motorTemp;
    private final StatusSignal<Current> motorStatorCurrent;
    
    private final StatusSignal<Voltage> motor2Voltage;
    private final StatusSignal<Temperature> motor2Temp;
    private final StatusSignal<Current> motor2StatorCurrent;
    private final StatusSignal<Boolean> isGamePieceDeteched;

    private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0);
    private final Follower followerRequest = new Follower(40, MotorAlignmentValue.Opposed);

    private final CANrange canRange;
    public final Trigger hasGamePiece;

    public RollerSubsystem(CANBus canBus) {
        motor = new TalonFX(40, canBus);
        motor2 = new TalonFX(43, canBus);

        canRange = new CANrange(42, canBus);

        hasGamePiece = new Trigger(() -> canRange.getIsDetected().getValue());


        isGamePieceDeteched = canRange.getIsDetected();

        TalonFXConfiguration config = new TalonFXConfiguration();


        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 40;

        motor.getConfigurator().apply(config);
        motor2.getConfigurator().apply(config);

         motorVoltage = motor.getMotorVoltage();
         motorTemp =  motor.getDeviceTemp();
         motorStatorCurrent = motor.getStatorCurrent();

         motor2Voltage = motor2.getMotorVoltage();
         motor2Temp =  motor2.getDeviceTemp();
         motor2StatorCurrent = motor2.getStatorCurrent();

        BaseStatusSignal.setUpdateFrequencyForAll(50, motorTemp, motorStatorCurrent, motor2Temp, motor2StatorCurrent);
        BaseStatusSignal.setUpdateFrequencyForAll(250, motorVoltage, motor2Voltage, motor.getTorqueCurrent(), motor2.getTorqueCurrent());
        BaseStatusSignal.setUpdateFrequencyForAll(100, isGamePieceDeteched);

        CANrangeConfiguration canRangeConfig = new CANrangeConfiguration();
        canRangeConfig.ProximityParams.ProximityThreshold = 0.1;
        canRangeConfig.ProximityParams.ProximityHysteresis = 0.01;
        canRangeConfig.ProximityParams.MinSignalStrengthForValidMeasurement = 5000;

        canRange.getConfigurator().apply(canRangeConfig);    

    }
  @Override
  public void periodic() {
            // This method will be called once per scheduler run
        motorNotConnected.set(!motor.isConnected()); 
        motor2NotConnected.set(!motor2.isConnected());
        
        BaseStatusSignal.refreshAll(motorVoltage, motorTemp, motorStatorCurrent, motor2Voltage, motor2Temp, motor2StatorCurrent, isGamePieceDeteched);

        DogLog.log("Roller/Motor Voltage", motorVoltage.getValueAsDouble());
        DogLog.log("Roller/Motor Temperature", motorTemp.getValueAsDouble());
        DogLog.log("Roller/Motor Stator Current", motorStatorCurrent.getValueAsDouble());

        DogLog.log("Roller/Motor2 Voltage", motor2Voltage.getValueAsDouble());
        DogLog.log("Roller/Motor2 Temperature", motor2Temp.getValueAsDouble());
        DogLog.log("Roller/Motor2 Stator Current", motor2StatorCurrent.getValueAsDouble());

}

  public Command runVoltage(double volt) {
    return this.runOnce(() -> {
      motor.setVoltage(volt);
      motor2.setControl(followerRequest);
      });
    }

  public Command runCurrent(double amp, double dutyCycle) {
    return this.runOnce(() -> {
        motor.setControl(torqueCurrentRequest.withOutput(amp).withMaxAbsDutyCycle(dutyCycle));
        motor2.setControl(followerRequest);
    });
  }
}