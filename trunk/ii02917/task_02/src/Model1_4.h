#pragma once

#include "Model.h"

#include <cmath>
#include <iostream>
#include <string>

/**
 * @brief Линейная дискретная модель варианта 1.4.
 */
class Model1_4 : public ISystemModel {
public:
  Model1_4(double a, double b) : pole_a_(a), input_b_(b) {
    resetInitialSeries();
  }

  double calculateNext(double u, int t) override {
    const double current_y = latestOutput();
    const double lagged_u = previousControlSample();
    const double predicted_y = pole_a_ * current_y + input_b_ * (u - lagged_u);

    recordStepData(predicted_y, u);
    advanceStepCounter();
    return predicted_y;
  }

  std::string fetchName() const override {
    return "Model 1.4";
  }

  void clearState() override {
    resetInitialSeries();
  }

  bool checkStability() const override {
    return std::fabs(pole_a_) < 1.0;
  }

  void displayStabilityReport() const override {
    const double magnitude = std::fabs(pole_a_);
    const char* status_label = checkStability() ? "STABLE" : "UNSTABLE";
    std::cout << "Model 1.4: z=" << pole_a_
              << " |z|=" << magnitude
              << " " << status_label << "\n";
  }

private:
  void resetInitialSeries() {
    resetBuffers();
    getStateHistory().push_back(0.0);
    getControlHistory().push_back(0.0);
  }

  double latestOutput() const {
    const auto& hist = getStateHistory();
    return hist.empty() ? 0.0 : hist.back();
  }

  double previousControlSample() const {
    const auto& ctrl = getControlHistory();
    const std::size_t len = ctrl.size();
    return (len >= 2) ? ctrl[len - 2] : 0.0;
  }

  double pole_a_;
  double input_b_;
};