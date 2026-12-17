#include "OriginalESIKF.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using livo::LidarObservation;
using livo::OriginalESIKF;
using livo::Prediction;
using livo::VisualObservation;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void nearValue(double actual, double expected, const char* label)
{
    if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-10)
        throw std::runtime_error(std::string(label) + ": expected " +
                                 std::to_string(expected) + ", got " + std::to_string(actual));
}

template<class Action>
void expectInvalid(Action action, const char* label)
{
    try {
        action();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(label);
}

StatesGroup initialState()
{
    StatesGroup state;
    state.cov.setIdentity();
    return state;
}

void expectUnchanged(const StatesGroup& state, const StatesGroup& prior)
{
    nearValue((state - prior).norm(), 0, "nominal state changed");
    nearValue((state.rot_end - prior.rot_end).norm(), 0, "rotation changed");
    nearValue((state.cov - prior.cov).norm(), 0, "covariance changed");
}

void predictImu()
{
    OriginalESIKF filter;
    auto state = initialState();
    state.pos_end << 1, 2, 3;
    state.vel_end << 3, -1, 0;
    state.gravity << 0, 0, -9.81;
    Prediction step;
    step.dt = 0.5;
    step.angularVelocity.z() = std::acos(-1.0);
    step.specificForce << 2, 0, 9.81;
    step.gyroVariance.x() = 4;
    step.accelVariance.x() = 3;
    step.gyroBiasVariance.z() = 0.8;
    step.accelBiasVariance.x() = 0.4;
    step.inverseExposureVariance = 0.8;
    filter.predict(state, step);

    // A quarter turn about z sends the body x acceleration to world y.
    nearValue(state.rot_end(1, 0), 1, "IMU rotation");
    nearValue((state.pos_end - V3D(2.5, 1.75, 3)).norm(), 0, "IMU position");
    nearValue((state.vel_end - V3D(3, 0, 0)).norm(), 0, "IMU velocity");
    nearValue(state.cov(3, 7), 0.5, "position-velocity coupling");
    nearValue(state.cov(2, 12), -0.5, "gyro bias sign");
    nearValue(state.cov(7, 13), -0.5, "accelerometer bias sign");
    nearValue(state.cov(7, 16), 0.5, "gravity sign");
    nearValue(state.cov(0, 0), 2.25, "gyro noise");
    // F and Q use the original rotation, before the quarter turn.
    nearValue(state.cov(7, 7), 1 + 0.25 * (9.81 * 9.81 + 1 + 1 + 3), "accelerometer noise");
    nearValue(state.cov(12, 12), 1.2, "gyro random walk");
    nearValue(state.cov(13, 13), 1.1, "accelerometer random walk");
    nearValue(state.cov(6, 6), 1.2, "exposure random walk");

    state = initialState();
    step.estimateBias = step.estimateGravity = step.estimateExposure = false;
    filter.predict(state, step);
    nearValue(state.cov(2, 12), 0, "disabled gyro bias");
    nearValue(state.cov(7, 13), 0, "disabled accelerometer bias");
    nearValue(state.cov(7, 16), 0, "disabled gravity");
    nearValue(state.cov(6, 6), 1, "disabled exposure");
}

void predictLidarOnly()
{
    OriginalESIKF filter;
    auto state = initialState();
    state.vel_end.x() = 2;
    state.bias_g.z() = std::acos(-1.0);
    Prediction step;
    step.useImu = false;
    step.dt = 0.5;
    step.gyroVariance.z() = 2;
    step.accelVariance.x() = 4;
    step.specificForce.y() = 10; // ignored without IMU
    filter.predict(state, step);
    nearValue(state.rot_end(1, 0), 1, "constant angular velocity");
    nearValue((state.pos_end - V3D(1, 0, 0)).norm(), 0, "constant velocity position");
    nearValue((state.vel_end - V3D(2, 0, 0)).norm(), 0, "constant velocity");
    nearValue(state.cov(2, 12), 0.5, "angular velocity sign");
    nearValue(state.cov(12, 12), 1.5, "angular velocity noise");
    nearValue(state.cov(7, 7), 2, "velocity noise");
}

void lidarUpdate()
{
    OriginalESIKF filter;
    auto state = initialState();
    state.cov(3, 3) = 2;
    state.cov(3, 7) = state.cov(7, 3) = 0.5;
    const auto prior = state;
    int calls = 0;
    filter.updateLidar(state, prior, 8, [&](const StatesGroup& x, LidarObservation& obs) {
        nearValue(x.pos_end.x(), calls == 0 ? 0 : 2, "LiDAR relinearization");
        nearValue(x.cov(3, 3), 2, "LiDAR reused posterior inside iterations");
        ++calls;
        obs.H.setZero(1, 6);
        obs.H(0, 3) = 1;
        obs.residual.setConstant(1, x.pos_end.x() - 6);
        obs.inverseVariance.setConstant(1, 0.25);
        return true;
    });
    // One measurement of x = 6 with R = 4. K = [2, 0.5]^T / (2 + 4).
    require(calls == 3, "LiDAR did not perform the two convergence checks");
    nearValue(state.pos_end.x(), 2, "LiDAR residual sign");
    nearValue(state.vel_end.x(), 0.5, "LiDAR velocity correction");
    nearValue(state.cov(3, 3), 4.0 / 3, "LiDAR covariance counted twice");
    nearValue(state.cov(3, 7), 1.0 / 3, "LiDAR posterior cross covariance");
    nearValue(state.cov(7, 7), 23.0 / 24, "LiDAR posterior velocity covariance");
}

void forwardVision()
{
    OriginalESIKF filter;
    auto state = initialState();
    const auto prior = state;
    filter.updateVisual(state, prior, 1, 4, 4, [](const StatesGroup& x, int, int, VisualObservation& obs) {
        // h(tau) = 2*tau, z = 4, prior tau = 1, R = 4, K = 1/4.
        obs.H.setZero(1, 7);
        obs.H(0, 6) = 2;
        obs.residual.setConstant(1, 2 * x.inv_expo_time - 4);
        obs.meanSquaredError = static_cast<float>(obs.residual.squaredNorm());
        return true;
    });
    nearValue(state.inv_expo_time, 1.5, "forward visual exposure");
    nearValue(state.cov(6, 6), 0.5, "forward exposure covariance");
    nearValue(state.pos_end.norm(), 0, "unrelated position changed");
}

void inverseVision()
{
    OriginalESIKF filter;
    auto state = initialState();
    const auto prior = state;
    int calls = 0;
    filter.updateVisual(state, prior, 2, 4, 2,
        [&](const StatesGroup& x, int level, int iteration, VisualObservation& obs) {
            require(level == (calls < 2 ? 1 : 0), "pyramid must run coarse to fine");
            require(iteration == (calls == 1 ? 1 : 0), "iteration did not reset per level");
            nearValue(x.pos_end.y(), calls == 0 ? 0 : -2, "visual relinearization");
            nearValue(x.cov(4, 4), 1, "visual prior changed between levels");
            ++calls;
            obs.H.setZero(1, 6);
            obs.H(0, 4) = 1;
            obs.residual.setConstant(1, x.pos_end.y() + 6);
            obs.meanSquaredError = static_cast<float>(obs.residual.squaredNorm());
            return true;
        });
    require(calls == 3, "expected two coarse iterations and one fine iteration");
    nearValue(state.pos_end.y(), -2, "inverse visual residual sign");
    nearValue(state.cov(4, 4), 2.0 / 3, "visual covariance counted twice");
    nearValue(state.inv_expo_time, 1, "inverse mode changed exposure");
}

void rollback()
{
    OriginalESIKF filter;
    auto state = initialState();
    const auto prior = state;
    int calls = 0;
    filter.updateVisual(state, prior, 1, 4, 1,
        [&](const StatesGroup& x, int, int i, VisualObservation& obs) {
            ++calls;
            nearValue(x.pos_end.x(), i == 0 ? 0 : 1, "unexpected candidate before rollback");
            obs.H.setZero(1, 6);
            obs.H(0, 3) = 1;
            obs.residual.setConstant(1, i == 0 ? -2 : 3);
            obs.meanSquaredError = static_cast<float>(obs.residual.squaredNorm());
            return true;
        });
    require(calls == 2, "visual residual increase did not stop iteration");
    nearValue(state.pos_end.x(), 0, "worsening visual step not rolled back");

    state = initialState();
    calls = 0;
    filter.updateVisual(state, prior, 1, 4, 1,
        [&](const StatesGroup& x, int, int i, VisualObservation& obs) {
            ++calls;
            if (i > 0) return false;
            nearValue(x.pos_end.x(), 0, "unexpected initial visual candidate");
            obs.H.setZero(1, 6);
            obs.H(0, 3) = 1;
            obs.residual.setConstant(1, -2);
            obs.meanSquaredError = 4.0f;
            return true;
        });
    require(calls == 2, "lost visual tracking did not stop iteration");
    nearValue(state.pos_end.x(), 0, "out-of-view visual step not rolled back");
}

void emptyAndInvalidObservations()
{
    OriginalESIKF filter;
    auto state = initialState();
    state.pos_end << 2, 3, 4;
    const auto prior = state;
    filter.updateLidar(state, prior, 3, [](const auto&, auto&) { return false; });
    filter.updateVisual(state, prior, 2, 3, 1, [](const auto&, int, int, auto&) { return false; });
    filter.updateLidar(state, prior, 3, [](const auto&, auto&) { return true; });
    filter.updateVisual(state, prior, 2, 3, 1, [](const auto&, int, int, auto&) { return true; });
    expectUnchanged(state, prior);

    expectInvalid([&] {
        filter.updateLidar(state, prior, 3, [](const auto&, LidarObservation& obs) {
            obs.H.setZero(2, 6);
            obs.residual.setZero(2);
            obs.inverseVariance.setOnes(1);
            return true;
        });
    }, "mismatched LiDAR weights accepted");
    expectInvalid([&] {
        filter.updateVisual(state, prior, 1, 3, 1, [](const auto&, int, int, VisualObservation& obs) {
            obs.H.setZero(1, 5);
            obs.residual.setZero(1);
            return true;
        });
    }, "malformed visual Jacobian accepted");
    for (double variance : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        expectInvalid([&] {
            filter.updateVisual(state, prior, 1, 3, variance,
                                [](const auto&, int, int, auto&) { return false; });
        }, "invalid pixel variance accepted");
    }
    expectUnchanged(state, prior);
}

} // namespace

int main()
{
    try {
        predictImu();
        predictLidarOnly();
        lidarUpdate();
        forwardVision();
        inverseVision();
        rollback();
        emptyAndInvalidObservations();
        std::cout << "OriginalESIKF: 7 test groups passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "OriginalESIKF test failed: " << e.what() << '\n';
        return 1;
    }
}
