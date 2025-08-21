package frc.lib.structure.motors;

import com.ctre.phoenix6.StatusSignal;
import frc.lib.structure.*;
import java.util.ArrayList;

public interface MotorIO extends sensor<MotorInputs>, actuator<MotorRequest> {
  default void set(MotorRequest request) {
    // Default implementation does nothing
  }

  default MotorInputs get() {
    return new MotorInputs();
  }

  default void updateInputs(MotorInputs inputs) {}

  default ArrayList<StatusSignal<?>> getStatusSignals() {
    return new ArrayList<>();
  }

  default void setConfig(MotorConfig config) {
    // Default implementation does nothing
  }

  /**
   * Reset motor encoder position to specified value
   *
   * @param position New position in rotations
   */
  default void setPosition(double position) {
    // Default implementation does nothing
  }
}
