#pragma once

#include <iostream>
#include <string>
#include <vector>

/**
 * @brief Базовый интерфейс динамической модели для второй лабораторной работы.
 */
class ISystemModel {
public:
  virtual ~ISystemModel() = default;

  virtual double calculateNext(double inputValue, int stepIndex) = 0;
  virtual std::string fetchName() const = 0;
  virtual void clearState() = 0;

  virtual bool checkStability() const {
    return true;
  }

  virtual void displayStabilityReport() const {
    std::cout << "  [Info] Stability criterion is not defined for this model.\n";
  }

protected:
  void recordStepData(double state_value, double control_value) {
    outputs_.push_back(state_value);
    inputs_.push_back(control_value);
  }

  void resetBuffers() {
    outputs_.clear();
    inputs_.clear();
    step_counter_ = 0;
  }

  void advanceStepCounter() {
    ++step_counter_;
  }

  std::vector<double>& getStateHistory() { return outputs_; }
  const std::vector<double>& getStateHistory() const { return outputs_; }

  std::vector<double>& getControlHistory() { return inputs_; }
  const std::vector<double>& getControlHistory() const { return inputs_; }

  int& getIterationIndex() { return step_counter_; }
  const int& getIterationIndex() const { return step_counter_; }

private:
  std::vector<double> outputs_;
  std::vector<double> inputs_;
  int step_counter_ = 0;
};