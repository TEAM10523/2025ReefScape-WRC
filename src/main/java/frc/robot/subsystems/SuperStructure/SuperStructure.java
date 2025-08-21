package frc.robot.subsystems.SuperStructure;

import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.structure.mechanisms.LinearMechanism;
import frc.lib.structure.mechanisms.MechanismSystem;
import frc.lib.structure.mechanisms.RotatingMechanism;
import frc.lib.structure.mechanisms.SetPoint;
import frc.lib.structure.mechanisms.SetpointGroup;
import frc.lib.structure.mechanisms.SetpointGroupGenerator;
import frc.lib.structure.mechanisms.SetpointGroupJsonLoader;
import frc.lib.structure.motors.KrakenIO;
import frc.lib.structure.motors.KrakenSimIO;
import frc.lib.structure.motors.MotorIO;
import frc.lib.structure.physics.physicalProperties;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.Constants.SuperStructureConstants;
import frc.robot.subsystems.SuperStructure.arm.Arm;
import frc.robot.subsystems.SuperStructure.arm.ArmConstants;
import frc.robot.subsystems.SuperStructure.elevator.Elevator;
import frc.robot.subsystems.SuperStructure.elevator.ElevatorConstants;
import frc.robot.subsystems.SuperStructure.intake.Intake;
import frc.robot.subsystems.SuperStructure.intake.IntakeConstants;
import frc.robot.subsystems.SuperStructure.wrist.Wrist;
import frc.robot.util.BlackholePlanner.Setpoint2d;
import frc.robot.util.BlackholePlanner.Trajectory2d;
import java.io.File;
import java.io.IOException;
import org.ejml.simple.SimpleMatrix;
import org.littletonrobotics.junction.AutoLogOutput;

public class SuperStructure extends SubsystemBase {
  private final Arm arm;
  private final Elevator elevator;
  private final Wrist wrist;
  private final Intake intake;

  private upperFeedFoward upperfeedfoward;
  private final MechanismSystem mechSystem;
  private final LinearMechanism<?, ?, ?> mechElevator;
  private final RotatingMechanism<?, ?, ?> mechArm;

  // Trajectory generation and playback
  private SetpointGroup currentTrajectory;
  private double trajectoryStartTime;
  private boolean isFollowingTrajectory = false;
  private MotorIO ArmIO;
  private MotorIO ElevatorIO;

  // load trajectories
  Trajectory2d Rest2Gnd = new Trajectory2d("Rest2GndIntake", 1);

  Trajectory2d Rest2L1 = new Trajectory2d("Rest2L1", 1);
  Trajectory2d Rest2L2 = new Trajectory2d("Rest2L2", 1);
  Trajectory2d Rest2L3 = new Trajectory2d("Rest2L3", 1);
  Trajectory2d Rest2L4 = new Trajectory2d("Rest2L4", 1);

  Trajectory2d ScoreL2 = new Trajectory2d("ScoreL2", 1);
  Trajectory2d ScoreL3 = new Trajectory2d("ScoreL3", 1);
  Trajectory2d ScoreL4 = new Trajectory2d("ScoreL4", 1);

  Trajectory2d Rest2RemoveL2 = new Trajectory2d("Rest2RemoveL2", 1);
  Trajectory2d Rest2RemoveL3 = new Trajectory2d("Rest2RemoveL3", 1);

  Trajectory2d RemoveL2 = new Trajectory2d("RemoveL2", 1);
  Trajectory2d RemoveL3 = new Trajectory2d("RemoveL3", 1);
  @AutoLogOutput double[] torque;

  public SuperStructure(Arm arm, Elevator elevator, Wrist wrist, Intake intake) {
    this.arm = arm;
    this.elevator = elevator;
    this.wrist = wrist;
    this.intake = intake;
    this.upperfeedfoward =
        new upperFeedFoward(
            ArmConstants._armConfig,
            ElevatorConstants._elevatorConfig,
            IntakeConstants._intakeConfig);

    // Build singularityRobot mechanism system for Elevator+Arm coupling
    mechSystem = new MechanismSystem("WRCUpper");
    // Elevator physical properties
    SimpleMatrix elevCG =
        new SimpleMatrix(
            3,
            1,
            true,
            0,
            0,
            ElevatorConstants.elevatorInitialPositin
                + ElevatorConstants.elevatorMaximumPositin / 2.0);
    SimpleMatrix elevMOI = new SimpleMatrix(3, 3);
    elevMOI.zero();
    physicalProperties elevPhys =
        new physicalProperties(
            ElevatorConstants._elevatorConfig.elevatorMass,
            elevCG,
            elevMOI,
            java.util.Optional.empty());
    SimpleMatrix elevAxis = new SimpleMatrix(3, 1, true, 0, 0, 1);
    SimpleMatrix elevStart = new SimpleMatrix(3, 1);
    elevStart.zero();
    mechElevator = new LinearMechanism<>("Elevator", elevPhys, elevAxis, elevStart);
    // Set sprocket radius for elevator (from ElevatorConstants)
    mechElevator.setSprocketRadius(ElevatorConstants.sprocketRadius);

    // Arm physical properties
    SimpleMatrix armCG = new SimpleMatrix(3, 1, true, ArmConstants.armLength / 2.0, 0, 0);
    SimpleMatrix armMOI = new SimpleMatrix(3, 3);
    armMOI.zero();
    armMOI.set(1, 1, ArmConstants.jkMetersSquared);
    physicalProperties armPhys =
        new physicalProperties(
            ArmConstants._armConfig.armMass, armCG, armMOI, java.util.Optional.empty());
    SimpleMatrix armAxis = new SimpleMatrix(3, 1, true, 0, 1, 0);
    SimpleMatrix pivot = new SimpleMatrix(3, 1);
    pivot.zero();
    mechArm = new RotatingMechanism<>("Arm", armPhys, armAxis, pivot);
    if (Constants.currentMode == Mode.SIM) {
      mechArm.registerMotor(
          new KrakenSimIO(ArmConstants.getArmMotorConfig()), ArmConstants.getArmMotorConfig());
      mechElevator.registerMotor(
          new KrakenSimIO(ElevatorConstants.getElevatorMotorConfig()),
          ElevatorConstants.getElevatorMotorConfig());
    } else {
      mechArm.registerMotor(
          new KrakenIO(ArmConstants.getArmMotorConfig()), ArmConstants.getArmMotorConfig());
      mechElevator.registerMotor(
          new KrakenIO(ElevatorConstants.getElevatorMotorConfig()),
          ElevatorConstants.getElevatorMotorConfig());
    }
    mechArm.resetPosition(Math.PI / 2.);
    mechSystem.addMechanism(mechElevator);
    mechSystem.addMechanism(mechArm);
    mechSystem.setParentChildRelation("Elevator", "Arm");
  }

  public void SetSetpoint2d(Setpoint2d _Setpoint2d, double wristAngle) {
    // Build a 1-sample group at t=0 and follow via mechanism system so we use the same path logic
    java.util.List<Double> times = java.util.List.of(0.0);
    java.util.Map<String, SetPoint> sp0 = new java.util.HashMap<>();
    sp0.put(
        "Elevator",
        new SetPoint(
            _Setpoint2d.x0,
            _Setpoint2d.v0,
            _Setpoint2d.a0,
            _Setpoint2d.ff0)); // allow external ff from path
    sp0.put("Arm", new SetPoint(_Setpoint2d.x1, _Setpoint2d.v1, _Setpoint2d.a1, _Setpoint2d.ff1));
    java.util.List<java.util.Map<String, SetPoint>> sps = java.util.List.of(sp0);
    SetpointGroup group = new SetpointGroup(times, sps);
    // Use external FF if provided in the setpoint2d
    boolean useExternalFF = !(Double.isNaN(_Setpoint2d.ff0) && Double.isNaN(_Setpoint2d.ff1));
    mechSystem.followSetpointGroupAtTime(group, 0.0, useExternalFF);
    wrist.runMotionMagicPosition(wristAngle);
  }

  public void SetMotionMagic(double elevatorHeight, double armAngle, double wristAngle) {
    // Generate trajectory from current state to target state
    java.util.Map<String, SetpointGroupGenerator.MechanismState> currentStates =
        new java.util.HashMap<>();
    java.util.Map<String, SetpointGroupGenerator.MechanismState> targetStates =
        new java.util.HashMap<>();
    java.util.Map<String, SetpointGroupGenerator.Constraints> constraints =
        new java.util.HashMap<>();

    // Get current states from mechanisms
    currentStates.put(
        "Elevator",
        new SetpointGroupGenerator.MechanismState(
            mechElevator.getCurrentPosition(), mechElevator.getVelocity()));
    currentStates.put(
        "Arm",
        new SetpointGroupGenerator.MechanismState(
            mechArm.getCurrentAngle(), mechArm.getAngularVelocity()));

    // Set target states
    targetStates.put("Elevator", new SetpointGroupGenerator.MechanismState(elevatorHeight, 0.0));
    targetStates.put("Arm", new SetpointGroupGenerator.MechanismState(armAngle, 0.0));

    // Set constraints (you may want to adjust these based on your robot's capabilities)
    constraints.put("Elevator", new SetpointGroupGenerator.Constraints(2.0, 4.0)); // 2 m/s, 4 m/s²
    constraints.put("Arm", new SetpointGroupGenerator.Constraints(3.0, 6.0)); // 3 rad/s, 6 rad/s²

    // Generate trajectory
    SetpointGroupGenerator generator = new SetpointGroupGenerator();
    currentTrajectory =
        generator.generate(currentStates, targetStates, constraints, 0.02); // 20ms sampling

    // Start trajectory playback
    trajectoryStartTime = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    isFollowingTrajectory = true;

    // Set wrist position immediately (wrist doesn't use trajectory)
    wrist.runMotionMagicPosition(wristAngle);
  }

  public void SetMotionMagic(SuperStructureConstants.UpperStructureState _upperStructureState) {
    SetMotionMagic(
        _upperStructureState.elevator_height,
        _upperStructureState.arm_theta,
        _upperStructureState.wrist_theta);
  }

  public void SetIntakeVoltage(double voltage) {
    intake.runVolts(voltage);
  }

  public void SetIntakeSpeed(double speed) {
    intake.runSetPoint(speed, 0);
  }

  public boolean atGoal() {
    return mechSystem.areAllMechanismsAtTarget() && wrist.atGoal();
  }

  @AutoLogOutput
  public boolean atGoal(SuperStructureConstants.UpperStructureState _State) {
    return elevator.atGoal(_State.elevator_height)
        && arm.atGoal(_State.arm_theta)
        && wrist.atGoal(_State.wrist_theta);
  }

  /**
   * Follow a trajectory from a SetpointGroup.
   *
   * @param trajectory The SetpointGroup to follow
   * @param wristAngle The wrist angle to set during trajectory following
   */
  public void followTraj(SetpointGroup trajectory, double wristAngle) {
    // Set the current trajectory and start following
    currentTrajectory = trajectory;
    trajectoryStartTime = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    isFollowingTrajectory = true;

    // Set wrist position immediately (wrist doesn't use trajectory)
    wrist.runMotionMagicPosition(wristAngle);

    System.out.println("Started following trajectory with " + trajectory.size() + " setpoints");
  }

  /**
   * Follow a trajectory from a SetpointGroup with default wrist angle (0.0).
   *
   * @param trajectory The SetpointGroup to follow
   */
  public void followTraj(SetpointGroup trajectory) {
    followTraj(trajectory, 0.0);
  }

  /**
   * Follow a trajectory from a JSON file in the deploy directory. The JSON file should be
   * compatible with SetpointGroupJsonLoader format.
   *
   * @param jsonFileName The name of the JSON file (without .json extension) in deploy directory
   * @param wristAngle The wrist angle to set during trajectory following
   * @return true if trajectory was successfully loaded and started, false otherwise
   */
  public boolean followTrajFromFile(String jsonFileName, double wristAngle) {
    try {
      // Get the path to the deploy directory
      File deployDirectory = Filesystem.getDeployDirectory();

      // Construct the full path to the JSON file
      File jsonFile = new File(deployDirectory, jsonFileName + ".json");

      // Check if file exists
      if (!jsonFile.exists()) {
        System.err.println("Trajectory file not found: " + jsonFile.getAbsolutePath());
        return false;
      }

      // Load the trajectory using SetpointGroupJsonLoader with proper unit conversion
      SetpointGroupJsonLoader loader =
          new SetpointGroupJsonLoader(
              ElevatorConstants.sprocketRadius,
              ElevatorConstants.elevatorGearRatio,
              ArmConstants.armGearRatio);
      SetpointGroup trajectory = loader.load(jsonFile);

      // Follow the loaded trajectory
      followTraj(trajectory, wristAngle);
      return true;

    } catch (IOException e) {
      System.err.println("Error loading trajectory file: " + e.getMessage());
      return false;
    } catch (Exception e) {
      System.err.println("Unexpected error while loading trajectory: " + e.getMessage());
      return false;
    }
  }

  /**
   * Follow a trajectory from a JSON file with default wrist angle (0.0).
   *
   * @param jsonFileName The name of the JSON file (without .json extension) in deploy directory
   * @return true if trajectory was successfully loaded and started, false otherwise
   */
  public boolean followTrajFromFile(String jsonFileName) {
    return followTrajFromFile(jsonFileName, 0.0);
  }

  /**
   * Load a trajectory from a JSON file using SetpointGroupJsonLoader. This is a static utility
   * method for easy trajectory loading.
   *
   * @param pathOrFilename The file path or filename
   * @return SetpointGroup loaded from the file, or null if loading failed
   */
  public static SetpointGroup loadTrajectory(String pathOrFilename) {
    try {
      SetpointGroupJsonLoader loader =
          new SetpointGroupJsonLoader(
              ElevatorConstants.sprocketRadius,
              ElevatorConstants.elevatorGearRatio,
              ArmConstants.armGearRatio);
      return loader.load(pathOrFilename);
    } catch (IOException e) {
      System.err.println("Error loading trajectory: " + e.getMessage());
      return null;
    } catch (Exception e) {
      System.err.println("Unexpected error loading trajectory: " + e.getMessage());
      return null;
    }
  }

  /**
   * Load a trajectory from a JSON file in the deploy directory. This is a static utility method for
   * easy trajectory loading.
   *
   * @param filename The filename (without .json extension) in deploy directory
   * @return SetpointGroup loaded from the file, or null if loading failed
   */
  public static SetpointGroup loadTrajectoryFromDeploy(String filename) {
    try {
      // Get the path to the deploy directory
      File deployDirectory = Filesystem.getDeployDirectory();

      // Construct the full path to the JSON file
      File jsonFile = new File(deployDirectory, filename + ".json");

      // Check if file exists
      if (!jsonFile.exists()) {
        System.err.println("Trajectory file not found: " + jsonFile.getAbsolutePath());
        return null;
      }

      SetpointGroupJsonLoader loader =
          new SetpointGroupJsonLoader(
              ElevatorConstants.sprocketRadius,
              ElevatorConstants.elevatorGearRatio,
              ArmConstants.armGearRatio);
      return loader.load(jsonFile);

    } catch (IOException e) {
      System.err.println("Error loading trajectory file: " + e.getMessage());
      return null;
    } catch (Exception e) {
      System.err.println("Unexpected error while loading trajectory: " + e.getMessage());
      return null;
    }
  }

  @Override
  public void periodic() {
    // Update mechanism states
    mechSystem.updateAllMechanismStates();

    // Follow trajectory if active
    if (isFollowingTrajectory && currentTrajectory != null) {
      double currentTime = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
      double elapsedTime = currentTime - trajectoryStartTime;

      // Check if trajectory is complete
      if (elapsedTime >= currentTrajectory.getTimeAtIndex(currentTrajectory.size() - 1)) {
        isFollowingTrajectory = false;
        // Set final setpoints to ensure we reach the target
        java.util.Map<String, SetPoint> finalSetpoints =
            currentTrajectory.getSetpointsAtIndex(currentTrajectory.size() - 1);
        mechSystem.applySetpointsWithSystemFeedforward(finalSetpoints);
      } else {
        // Follow trajectory at current time
        mechSystem.followSetpointGroupAtTime(currentTrajectory, elapsedTime);
      }
    }
  }

  /** Check if currently following a trajectory */
  public boolean isFollowingTrajectory() {
    return isFollowingTrajectory;
  }

  /** Stop trajectory following and hold current position */
  public void stopTrajectory() {
    isFollowingTrajectory = false;
    currentTrajectory = null;
  }
}
