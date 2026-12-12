#pragma once

#include "Model.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>

/**
 * @brief Нелинейная динамическая модель варианта 2.8.
 */
class Model2_8 : public ISystemModel {
public:
  Model2_8(double a, double b, double c) : k_quad_(a), k_linear_(b), k_cross_(c) {
    seedNonlinearHistory();
  }

  double calculateNext(double u, int t) override {
    const double y_curr = latestStateOrSeed();
    const double y_lag = laggedStateOrSeed();
    const double logistic_term = k_quad_ * y_curr * (1.0 - y_curr);
    const double coupling_term = k_cross_ * std::sin(y_lag * u);
    const double next_val = logistic_term + k_linear_ * u + coupling_term;

    recordStepData(next_val, u);
    advanceStepCounter();
    return next_val;
  }

  std::string fetchName() const override {
    return "Model 2.8";
  }

  void clearState() override {
    seedNonlinearHistory();
  }

  bool checkStability() const override {
    const auto& hist = getStateHistory();
    constexpr std::size_t window = 10;
    constexpr double bound_limit = 100.0;

    if (hist.size() < window) {
      return true;
    }

    double peak_abs = 0.0;
    const std::size_t start_idx = hist.size() - window;
    for (std::size_t idx = start_idx; idx < hist.size(); ++idx) {
      peak_abs = std::max(peak_abs, std::fabs(hist[idx]));
    }
    return peak_abs < bound_limit;
  }

  void displayStabilityReport() const override {
    std::cout << "Model 2.8: non-linear, numerical check\n";
  }

private:
  void seedNonlinearHistory() {
    resetBuffers();
    constexpr double seed_state = 0.1;
    getStateHistory().push_back(seed_state);
    getStateHistory().push_back(seed_state);
    getControlHistory().push_back(0.0);
  }

  double latestStateOrSeed() const {
    const auto& hist = getStateHistory();
    return hist.empty() ? 0.1 : hist.back();
  }

  double laggedStateOrSeed() const {
    const auto& hist = getStateHistory();
    const std::size_t len = hist.size();
    return (len >= 2) ? hist[len - 2] : 0.1;
  }

  double k_quad_;
  double k_linear_;
  double k_cross_;
};