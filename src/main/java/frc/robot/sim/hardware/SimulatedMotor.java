package frc.robot.sim.hardware;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class SimulatedMotor implements SimMotor {
    private final DCMotorSim motorSim;
    private double appliedVoltage = 0.0;

    /**
     * Creates a state-space simulated motor with optional sensor noise.
     */
    public SimulatedMotor(DCMotor gearbox, double gearing, double jKgMetersSquared, double... stdDevs) {

        // 1. Generate the State-Space Plant mathematically
        LinearSystem<N2, N1, N2> plant = LinearSystemId.createDCMotorSystem(
                gearbox,
                jKgMetersSquared,
                gearing
        );

        // 2. Initialize the simulator using the plant and standard deviations for noise
        this.motorSim = new DCMotorSim(plant, gearbox, stdDevs);
    }

    @Override
    public void setVoltage(double volts) {
        this.appliedVoltage = volts;
        this.motorSim.setInputVoltage(volts);
    }

    public void update(double dtSeconds) {
        // Steps the physics simulation forward (usually 0.02 seconds for standard robot loop)
        this.motorSim.update(dtSeconds);
    }

    @Override
    public double getPosition() {
        return motorSim.getAngularPositionRad();
    }

    @Override
    public double getVelocity() {
        return motorSim.getAngularVelocityRadPerSec();
    }

    @Override
    public double getAppliedVoltage() {
        return this.appliedVoltage;
    }
}
