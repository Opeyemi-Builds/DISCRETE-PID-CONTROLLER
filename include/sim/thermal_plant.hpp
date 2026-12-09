#pragma once

// First-order thermal plant: tau_p * dT/dt = K*u - (T - T_ambient).
//
// Discretised exactly (zero-order hold) rather than with a numerical step, so
// it stays stable at any Ts and matches the continuous response at each sample.
class ThermalPlant {
public:
    ThermalPlant(double gain, double tau, double ambient, double ts);

    // Hold u for one sample period and return the new temperature.
    double step(double u);

    double temperature() const { return temperature_; }
    void reset() { temperature_ = ambient_; }

private:
    double gain_;
    double tau_;
    double ambient_;
    double ts_;
    double temperature_;
};
