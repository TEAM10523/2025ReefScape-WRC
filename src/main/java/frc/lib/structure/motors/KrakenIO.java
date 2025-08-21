package frc.lib.structure.motors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.StatusSignal.SignalMeasurement;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class KrakenIO implements MotorIO {
  TalonFX motor;
  MotorConfig config;
  StatusSignal<Angle> position;
  SignalMeasurement<Angle> referenceSignalPosition;
  StatusSignal<AngularVelocity> velocity;
  StatusSignal<Voltage> appliedVolts;
  StatusSignal<Current> supplyCurrent;
  StatusSignal<Current> torqueCurrent;
  StatusSignal<AngularAcceleration> acceleration;
  StatusSignal<Temperature> temperature;
  PositionTorqueCurrentFOC positionTorqueCurrentFOC = new PositionTorqueCurrentFOC(0.);
  VelocityTorqueCurrentFOC velocityTorqueCurrentFOC = new VelocityTorqueCurrentFOC(0.);
  public MotorInputs inputs = new MotorInputs();

  // Control inputs for logging
  private double targetPosition = 0.0;
  private double targetVelocity = 0.0;
  private double targetAcceleration = 0.0;
  private double feedforward = 0.0;

  public KrakenIO(MotorConfig config) {
    setConfig(config);
  }

  @Override
  public void set(MotorRequest request) {
    // Store control inputs for logging
    targetPosition = request.position;
    targetVelocity = request.velocity;
    targetAcceleration = request.acceleration;
    feedforward = request.feedforward;

    // Log control inputs
    Logger.recordOutput("Motor/" + config.name + "/TargetPosition", targetPosition);
    Logger.recordOutput("Motor/" + config.name + "/TargetVelocity", targetVelocity);
    Logger.recordOutput("Motor/" + config.name + "/TargetAcceleration", targetAcceleration);
    Logger.recordOutput("Motor/" + config.name + "/Feedforward", feedforward);

    if (!Double.isNaN(request.position))
      motor.setControl(
          positionTorqueCurrentFOC
              .withPosition(request.position / (2. * Math.PI))
              .withVelocity(request.velocity / (2. * Math.PI))
              .withFeedForward(
                  request.feedforward * config.kT)); // feedforward is already in torque (Nm)
    else
      motor.setControl(
          velocityTorqueCurrentFOC
              .withVelocity(request.velocity / (2. * Math.PI))
              .withAcceleration(request.acceleration / (2. * Math.PI))
              .withFeedForward(
                  request.feedforward * config.kT)); // feedforward is already in torque (Nm)
  }

  @Override
  public void setConfig(MotorConfig config) {
    motor = new TalonFX(config.ID, config.canbus);
    this.config = config;
    var talonFXConfigurator = motor.getConfigurator();
    var talonFXConfigs = new TalonFXConfiguration();
    talonFXConfigs.Slot0.kP = config.kP;
    talonFXConfigs.Slot0.kI = config.kI;
    talonFXConfigs.Slot0.kD = config.kD;
    talonFXConfigs.Slot0.kS = config.kS;
    talonFXConfigs.Slot0.kG = config.kG;
    talonFXConfigs.Slot0.kV = config.kV;
    talonFXConfigs.Slot0.kA = config.kA;
    talonFXConfigs.MotionMagic.MotionMagicAcceleration = config.maxAcc;
    talonFXConfigs.MotionMagic.MotionMagicCruiseVelocity = config.maxVel;
    talonFXConfigs.Feedback.SensorToMechanismRatio = config.gearRatio;
    talonFXConfigs.MotorOutput.Inverted =
        config.reversed
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    talonFXConfigs.MotorOutput.NeutralMode =
        config.isBreak ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = config.supplyCurrentLimitEnabled;
    talonFXConfigs.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimit;
    talonFXConfigs.CurrentLimits.SupplyCurrentLowerTime = config.supplyCurrentLimitLowerTime;
    talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = config.statorCurrentLimitEnabled;
    talonFXConfigs.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimit;
    talonFXConfigurator.apply(talonFXConfigs);
    position = motor.getPosition();
    referenceSignalPosition = position.getDataCopy();
    velocity = motor.getVelocity();
    appliedVolts = motor.getMotorVoltage();
    supplyCurrent = motor.getSupplyCurrent();
    torqueCurrent = motor.getTorqueCurrent();
    acceleration = motor.getAcceleration();
    temperature = motor.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(
        config.updateFrequency,
        position,
        velocity,
        appliedVolts,
        supplyCurrent,
        torqueCurrent,
        acceleration,
        temperature);
    // BaseStatusSignal.waitForAll(0, null)
    // motor.optimizeBusUtilization();

    // Log configuration
    Logger.recordOutput("Motor/" + config.name + "/Config", config.toString());
  }

  @Override
  public void updateInputs(MotorInputs inputs) {

    // Refresh all signals first - this is crucial for reading Phoenix 6 signals
    var refreshResult =
        BaseStatusSignal.refreshAll(
            position,
            velocity,
            appliedVolts,
            supplyCurrent,
            torqueCurrent,
            acceleration,
            temperature);

    inputs.connected = refreshResult.isOK();

    // Debug output for connection issues
    if (!inputs.connected) {
      System.out.println(
          "KrakenIO "
              + config.name
              + " (ID: "
              + config.ID
              + ") - Signal refresh failed: "
              + refreshResult);
    }

    // If inner synchronized mode is enabled, wait for all signals
    if (config.isInnerSyncronized)
      BaseStatusSignal.waitForAll(
          0.010,
          position,
          velocity,
          appliedVolts,
          supplyCurrent,
          torqueCurrent,
          acceleration,
          temperature);

    inputs.position = position.getValueAsDouble();
    inputs.velocity = velocity.getValueAsDouble();
    inputs.current = supplyCurrent.getValueAsDouble();
    inputs.acceleration = acceleration.getValueAsDouble();
    inputs.temperature = temperature.getValueAsDouble();
    inputs.latency = position.getAllTimestamps().getBestTimestamp().getLatency();

    // Debug output for position reading issues
    if (inputs.position == 0.0 && inputs.connected) {
      System.out.println(
          "KrakenIO "
              + config.name
              + " (ID: "
              + config.ID
              + ") - Position is 0.0 but motor is connected");
    }

    // Log all motor data
    logMotorData(inputs);
  }

  private void logMotorData(MotorInputs inputs) {
    String motorName = config.name;

    // Log motor state
    Logger.recordOutput("Motor/" + motorName + "/Position", inputs.position * 2. * Math.PI);
    Logger.recordOutput("Motor/" + motorName + "/Velocity", inputs.velocity);
    Logger.recordOutput("Motor/" + motorName + "/Acceleration", inputs.acceleration);
    Logger.recordOutput("Motor/" + motorName + "/Current", inputs.current);
    Logger.recordOutput("Motor/" + motorName + "/Temperature", inputs.temperature);
    Logger.recordOutput("Motor/" + motorName + "/Latency", inputs.latency);
    Logger.recordOutput("Motor/" + motorName + "/Connected", inputs.connected);

    // Log additional motor data from TalonFX
    Logger.recordOutput("Motor/" + motorName + "/AppliedVoltage", appliedVolts.getValueAsDouble());
    Logger.recordOutput("Motor/" + motorName + "/TorqueCurrent", torqueCurrent.getValueAsDouble());

    // Log control errors
    double positionError = targetPosition - inputs.position;
    double velocityError = targetVelocity - inputs.velocity;
    Logger.recordOutput("Motor/" + motorName + "/PositionError", positionError);
    Logger.recordOutput("Motor/" + motorName + "/VelocityError", velocityError);

    // Log PID gains
    Logger.recordOutput("Motor/" + motorName + "/kP", config.kP);
    Logger.recordOutput("Motor/" + motorName + "/kI", config.kI);
    Logger.recordOutput("Motor/" + motorName + "/kD", config.kD);
    Logger.recordOutput("Motor/" + motorName + "/kS", config.kS);
    Logger.recordOutput("Motor/" + motorName + "/kG", config.kG);
    Logger.recordOutput("Motor/" + motorName + "/kV", config.kV);
    Logger.recordOutput("Motor/" + motorName + "/kA", config.kA);
    Logger.recordOutput("Motor/" + motorName + "/kT", config.kT);
    Logger.recordOutput("Motor/" + motorName + "/GearRatio", config.gearRatio);

    // Log motor limits
    Logger.recordOutput("Motor/" + motorName + "/MaxVelocity", config.maxVel);
    Logger.recordOutput("Motor/" + motorName + "/MaxAcceleration", config.maxAcc);
    Logger.recordOutput("Motor/" + motorName + "/SupplyCurrentLimit", config.supplyCurrentLimit);
    Logger.recordOutput("Motor/" + motorName + "/StatorCurrentLimit", config.statorCurrentLimit);

    // Log motor configuration details
    Logger.recordOutput("Motor/" + motorName + "/MotorID", config.ID);
    Logger.recordOutput("Motor/" + motorName + "/CanBus", config.canbus);
    Logger.recordOutput("Motor/" + motorName + "/Reversed", config.reversed);
    Logger.recordOutput("Motor/" + motorName + "/IsBreak", config.isBreak);
    Logger.recordOutput("Motor/" + motorName + "/UpdateFrequency", config.updateFrequency);
    Logger.recordOutput("Motor/" + motorName + "/IsInnerSynchronized", config.isInnerSyncronized);
  }

  @Override
  public ArrayList<StatusSignal<?>> getStatusSignals() {
    return new ArrayList<>(
        List.of(
            position,
            velocity,
            appliedVolts,
            supplyCurrent,
            torqueCurrent,
            acceleration,
            temperature));
  }

  @Override
  public MotorInputs get() {
    // Implement Kraken-specific logic to retrieve motor inputs here
    return inputs;
  }

  @Override
  public void setPosition(double position) {
    // Reset motor encoder position using Phoenix 6's setPosition method
    // Position is in rotations, so we don't need to convert
    motor.setPosition(position);

    // Log the position reset
    Logger.recordOutput("Motor/" + config.name + "/PositionReset", position);
  }
}
