package frc.robot.subsystems.swerve.io;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

public interface SwerveModuleIO {
    @AutoLog
    public class SwerveModuleIOInputs {
        Angle turnAngle = Degrees.zero();
        Distance driveDistance = Meters.zero();
        LinearVelocity driveVelocity = MetersPerSecond.zero();
        Current driveCurrent = Amps.zero();
        Current turnCurrent = Amps.zero();
    }

    public void updateInputs(SwerveModuleIOInputs inputs);

    public void setDriveVoltage(Voltage voltage);
    public void setDriveVelocity(LinearVelocity speed);
    public abstract void setDriveCurrent(Current current);

    public abstract void setDesiredAngle(Angle angle);

    public abstract void setCoast();
}
