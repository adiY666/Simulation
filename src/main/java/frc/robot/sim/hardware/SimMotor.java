package frc.robot.sim.hardware;

/**
 * Generic motor interface to decouple hardware from simulation logic.
 */
public interface SimMotor {
    /** Applies a physical voltage to the motor. */
    void setVoltage(double volts);

    /** Returns the current position of the motor in radians or meters. */
    double getPosition();

    /** Returns the current velocity of the motor in rad/s or m/s. */
    double getVelocity();

    /** Returns the applied voltage. */
    double getAppliedVoltage();
}