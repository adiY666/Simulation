package frc.robot.sim.swerve;

/**
 * Configuration for a single swerve module's hardware.
 */
public class SwerveModuleConfig {
    // Hardware IDs - Enforcing -1 as the universal placeholder
    public int driveMotorId = -1;
    public int turnMotorId = -1;
    public int encoderId = -1;

    // Physical Constants
    public double driveGearRatio = -1.0;
    public double turnGearRatio = -1.0;

    // PID Gains (Drive)
    public double drivekP = -1.0;
    public double drivekD = -1.0;
}
