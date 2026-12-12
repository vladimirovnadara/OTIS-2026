#pragma once

#include <cmath>
#include <string>

/**
 * @brief Типы тестовых входных воздействий для моделирования.
 */
enum class SourceType {
  CONSTANT,
  DELTA,
  SINUSOIDAL
};

/**
 * @brief Генератор дискретных сигналов (ступенька, импульс, гармоника).
 */
class SignalGenerator {
public:
 explicit SignalGenerator(SourceType mode, double amp = 1.0, double freq = 1.0)
      : mode_(mode), amplitude_(amp), frequency_(freq) {}

  double computeValue(int t) const {
    switch (mode_) {
      case SourceType::CONSTANT:
        return amplitude_;
      case SourceType::DELTA:
        return (t == 0) ? amplitude_ : 0.0;
      case SourceType::SINUSOIDAL:
        return evaluateHarmonic(t);
    }
    return 0.0;
  }

  std::string retrieveFormatName() const {
    switch (mode_) {
      case SourceType::CONSTANT:
        return "Step";
      case SourceType::DELTA:
        return "Impulse";
      case SourceType::SINUSOIDAL:
        return "Harmonic";
    }
    return "Unknown";
  }

private:
  double evaluateHarmonic(int sample_index) const {
    const double phase = frequency_ * static_cast<double>(sample_index);
    return amplitude_ * std::sin(phase);
  }

  SourceType mode_;
  double amplitude_;
  double frequency_;
};