package frc.robot.subsystems.swerve.io;

import static frc.robot.RobotMap.CANBUS.CAN_AND_GYRO_ID;
import static frc.robot.subsystems.swerve.SwerveConstants.GYRO_CONNECTED_DEBOUNCE_TIME;
import static org.wpilib.units.Units.Gs;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import com.reduxrobotics.canandgyro.Canandgyro;

public class ImuIORedux implements ImuIO {
    private final Canandgyro gyro = new Canandgyro(CAN_AND_GYRO_ID.id(), CAN_AND_GYRO_ID.port());

    @Override
    public void updateInputs(ImuIOInputs inputs) {
        inputs.isConnected = gyro.isConnected(GYRO_CONNECTED_DEBOUNCE_TIME.in(Seconds)) && !gyro.isCalibrating();
        inputs.yaw = Rotations.of(gyro.getYaw());
        inputs.pitch = Rotations.of(gyro.getPitch());
        inputs.roll = Rotations.of(gyro.getRoll());
        inputs.xAcceleration = Gs.of(gyro.getAccelerationX());
        inputs.yAcceleration = Gs.of(gyro.getAccelerationY());
        inputs.zAcceleration = Gs.of(gyro.getAccelerationZ());
    }
}
