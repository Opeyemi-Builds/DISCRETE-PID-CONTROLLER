#include "sim/thermal_plant.hpp"

#include <cmath>

ThermalPlant::ThermalPlant(double gain, double tau, double ambient, double ts)
    : gain_(gain), tau_(tau), ambient_(ambient), ts_(ts), temperature_(ambient) {}

double ThermalPlant::step(double u) {
    const double t_ss = ambient_ + gain_ * u;
    temperature_ = t_ss + (temperature_ - t_ss) * std::exp(-ts_ / tau_);
    return temperature_;
}
