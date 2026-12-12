#pragma once

#include "Model.h"

#include <iostream>
#include <string>

/**
 * @brief Интегрирующая модель первого порядка варианта 3.2.
 */
class Model3_2 : public ISystemModel {
public:
 explicit Model3_2(double b, double dt = 0.1) : gain_coeff_(b), sample_period_(dt) {
    initializeIntegrator();
  }

  double calculateNext(double u, int t) override {
    const auto& hist = getStateHistory();
    const double prev_output = hist.empty() ? 0.0 : hist.back();
    const double delta_y = sample_period_ * gain_coeff_ * u;
    const double updated_output = prev_output + delta_y;

    recordStepData(updated_output, u);
    advanceStepCounter();
    return updated_output;
  }

  std::string fetchName() const override {
    return "Model 3.2";
  }

  void clearState() override {
    initializeIntegrator();
  }

  bool checkStability() const override {
    return true;
  }

  void displayStabilityReport() const override {
    std::cout << "Model 3.2: integrator, stability boundary\n";
  }

private:
  void initializeIntegrator() {
    resetBuffers();
    getStateHistory().push_back(0.0);
    getControlHistory().push_back(0.0);
  }

  double gain_coeff_;
  double sample_period_;
};