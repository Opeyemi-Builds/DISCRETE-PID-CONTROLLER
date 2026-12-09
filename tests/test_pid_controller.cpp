// Unit tests for PIDController. No framework: a tiny registry plus a check()
// that records failures, so the binary exits non-zero if anything breaks.

#include "pid/pid_controller.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using TestFn = void (*)();

struct TestCase {
    const char* name;
    TestFn fn;
};

std::vector<TestCase>& registry() {
    static std::vector<TestCase> cases;
    return cases;
}

struct Registrar {
    Registrar(const char* name, TestFn fn) { registry().push_back({name, fn}); }
};

int failures = 0;

void check(bool ok, const char* what, int line) {
    if (!ok) {
        std::cerr << "  FAIL (line " << line << "): " << what << '\n';
        ++failures;
    }
}

bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

} // namespace

#define TEST(name)                              \
    static void name();                         \
    static Registrar reg_##name(#name, name);   \
    static void name()

TEST(constructor_validation) {
    bool threw = false;
    try {
        PIDController bad(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "Ts = 0 must throw", __LINE__);

    threw = false;
    try {
        PIDController bad(1.0, 0.0, 0.0, 0.1, 0.0, 100.0, 0.0);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "inverted output limits must throw", __LINE__);
}

int main() {
    for (const auto& test : registry()) {
        const int before = failures;
        test.fn();
        std::cout << (failures == before ? "[pass] " : "[FAIL] ") << test.name << '\n';
    }

    if (failures == 0) {
        std::cout << "\nall tests passed\n";
        return 0;
    }
    std::cerr << '\n' << failures << " check(s) failed\n";
    return 1;
}

TEST(proportional_response) {
    PidConfig cfg;
    cfg.kp = 2.0;
    cfg.ki = 0.0;
    cfg.kd = 0.0;
    cfg.ts = 0.1;
    cfg.tau = 0.0;
    cfg.min_output = -1e9;
    cfg.max_output = 1e9;

    PIDController pid(cfg);
    check(near(pid.update(10.0, 0.0), 20.0, 1e-9), "P = Kp * e", __LINE__);
    check(near(pid.update(10.0, 5.0), 10.0, 1e-9), "P follows the error", __LINE__);
}

TEST(integrator_accumulates) {
    PidConfig cfg;
    cfg.kp = 0.0;
    cfg.ki = 1.0;
    cfg.kd = 0.0;
    cfg.ts = 0.1;
    cfg.tau = 0.0;
    cfg.min_output = -1e9;
    cfg.max_output = 1e9;

    PIDController pid(cfg);
    for (int i = 0; i < 10; ++i) pid.update(1.0, 0.0);
    check(near(pid.integral(), 1.0, 1e-9), "I = Ki*Ts*e*N", __LINE__);
}

TEST(anti_windup_freezes_integral) {
    PidConfig cfg;
    cfg.kp = 10.0;
    cfg.ki = 1.0;
    cfg.kd = 0.0;
    cfg.ts = 0.1;
    cfg.tau = 0.0;
    cfg.min_output = 0.0;
    cfg.max_output = 100.0;

    PIDController pid(cfg);
    for (int i = 0; i < 100; ++i) pid.update(100.0, 0.0);
    check(near(pid.integral(), 0.0, 1e-9), "integral frozen while saturated", __LINE__);
    check(near(pid.lastOutput(), 100.0, 1e-9), "output clamped at the limit", __LINE__);
}

TEST(no_derivative_kick) {
    PidConfig cfg;
    cfg.kp = 0.0;
    cfg.ki = 0.0;
    cfg.kd = 1.0;
    cfg.ts = 0.1;
    cfg.tau = 0.0;
    cfg.min_output = -1e9;
    cfg.max_output = 1e9;

    PIDController pid(cfg);
    pid.update(0.0, 0.0);
    const double u = pid.update(100.0, 0.0);
    check(near(u, 0.0, 1e-9), "a setpoint step must not reach the derivative", __LINE__);
}

TEST(filter_attenuates_derivative) {
    PidConfig cfg;
    cfg.kp = 0.0;
    cfg.ki = 0.0;
    cfg.kd = 1.0;
    cfg.ts = 0.1;
    cfg.tau = 0.5;
    cfg.min_output = -1e9;
    cfg.max_output = 1e9;

    PIDController pid(cfg);
    pid.update(0.0, 0.0);
    const double u = pid.update(0.0, 1.0);

    const double alpha = 0.5 / (0.5 + 0.1);
    const double expected = (1.0 - alpha) * (-1.0 * 1.0 / 0.1);
    check(near(u, expected, 1e-9), "filter scales the raw derivative", __LINE__);
}
