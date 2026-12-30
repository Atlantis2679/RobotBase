package frc.robot.subsystems.swerve.io;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.LinearAcceleration;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

public interface ImuIO {
    @AutoLog
    public class ImuIOInputs {
        public boolean isConnected = false;
        public Angle yaw = Degrees.zero();
        public Angle pitch = Degrees.zero();
        public Angle roll = Degrees.zero();
        public LinearAcceleration xAcceleration = MetersPerSecondPerSecond.zero();
        public LinearAcceleration yAcceleration = MetersPerSecondPerSecond.zero();
        public LinearAcceleration zAcceleration = MetersPerSecondPerSecond.zero();
    }

    public void updateInputs(ImuIOInputs inputs);
}
