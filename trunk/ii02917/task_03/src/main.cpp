#include "PidController.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

/**
 * @file main.cpp
 * @brief Точка входа для моделирования САУ с дискретным ПИД-регулятором (ЛР №3).
 */

namespace {

enum class PlantType {
  Model1_4 = 1,
  Model2_8 = 2,
  Model3_2 = 3
};

struct SimulationRow {
  int step = 0;
  double time = 0.0;
  double setpoint = 0.0;
  double error = 0.0;
  double control = 0.0;
  double output = 0.0;
};

struct PlantState {
  double y = 0.0;
  double y_prev = 0.0;
  double u_prev1 = 0.0;
  double u_prev2 = 0.0;

  void reset() {
    y = 0.0;
    y_prev = 0.0;
    u_prev1 = 0.0;
    u_prev2 = 0.0;
  }
};

struct SimulationConfig {
  PlantType plant = PlantType::Model3_2;
  double kp = 2.4;
  double ki = 1.6;
  double kd = 0.15;
  double dt = 0.1;
  double u_min = -100.0;
  double u_max = 100.0;
  int mode = 1;
  double setpoint = 50.0;
  int fixed_steps = 120;
  double epsilon = 0.05;
  int max_steps = 10000;
};

struct SimulationOutcome {
  std::vector<SimulationRow> history;
  bool reached_epsilon = false;
};

/**
 * @brief Выполняет один шаг выбранного объекта управления (Model1_4, Model2_8, Model3_2).
 */
double stepPlant(PlantType plant, PlantState& state, double u, double dt) {
  double next_y = 0.0;

  switch (plant) {
    case PlantType::Model1_4: {
      // Линейная дискретная модель объекта управления
      next_y = 0.5 * state.y + 0.4 * u + 0.2 * state.u_prev1 + 0.1 * state.u_prev2;
      break;
    }
    case PlantType::Model2_8: {
      // Нелинейная модель объекта управления
      double nonlinear_u = std::sqrt(std::abs(u)) * ((u >= 0.0) ? 1.0 : -1.0);
      next_y = 0.6 * state.y + 0.5 * nonlinear_u + 0.1 * state.y_prev;
      break;
    }
    case PlantType::Model3_2:
    default: {
      // Инерционное звено / дифференциальное уравнение первого порядка с шагом dt
      const double tau = 1.0;
      const double k_plant = 1.0;
      next_y = state.y + (dt / tau) * (-state.y + k_plant * u);
      break;
    }
  }

  state.u_prev2 = state.u_prev1;
  state.u_prev1 = u;
  state.y_prev = state.y;
  state.y = next_y;
  return state.y;
}

std::string sanitizeForLog(const std::string& raw) {
  std::string safe;
  safe.reserve(raw.size());
  for (unsigned char ch : raw) {
    if (ch == '\n') {
      safe += "\\n";
    } else if (ch == '\r') {
      safe += "\\r";
    } else if (ch < 0x20 || ch == 0x7F) {
      safe += '?';
    } else {
      safe += static_cast<char>(ch);
    }
  }
  return safe;
}

bool isSafeCsvPath(const std::string& raw_path) {
  if (raw_path.empty()) {
    return false;
  }
  for (unsigned char ch : raw_path) {
    if (ch < 0x20 || ch == 0x7F) {
      return false;
    }
  }
  const std::filesystem::path fs_path(raw_path);
  for (const auto& part : fs_path) {
    if (part == "..") {
      return false;
    }
  }
  return fs_path.has_filename();
}

int readInt(const std::string& prompt, int min_val, int max_val, int default_val) {
  while (true) {
    std::cout << prompt << " [" << min_val << ".." << max_val
              << ", по умолч. " << default_val << "]: ";
    std::string line;
    if (!std::getline(std::cin, line)) {
      return default_val;
    }
    if (line.empty()) {
      return default_val;
    }
    bool parsed = false;
    try {
      size_t idx = 0;
      int val = std::stoi(line, &idx);
      if (idx == line.size() && val >= min_val && val <= max_val) {
        return val;
      }
      parsed = true;
    } catch (const std::invalid_argument&) {
      parsed = true;
    } catch (const std::out_of_range&) {
      parsed = true;
    }
    if (parsed) {
      std::cout << "Ошибка ввода. Введите целое число в диапазоне ["
                << min_val << "; " << max_val << "].\n";
    }
  }
}

double readDouble(const std::string& prompt, double default_val, bool must_be_positive = false) {
  while (true) {
    std::cout << prompt << " [по умолч. " << default_val << "]: ";
    std::string line;
    if (!std::getline(std::cin, line)) {
      return default_val;
    }
    if (line.empty()) {
      return default_val;
    }
    bool parsed = false;
    try {
      size_t idx = 0;
      double val = std::stod(line, &idx);
      if (idx == line.size() && std::isfinite(val) && (!must_be_positive || val > 0.0)) {
        return val;
      }
      parsed = true;
    } catch (const std::invalid_argument&) {
      parsed = true;
    } catch (const std::out_of_range&) {
      parsed = true;
    }
    if (parsed) {
      std::cout << (must_be_positive
                        ? "Ошибка ввода. Введите положительное конечное число.\n"
                        : "Ошибка ввода. Введите корректное число.\n");
    }
  }
}

void printTable(const std::vector<SimulationRow>& rows) {
  std::cout << "\n";
  std::cout << std::setw(6)  << "Step"
            << std::setw(10) << "Time(s)"
            << std::setw(12) << "Target(w)"
            << std::setw(12) << "Output(y)"
            << std::setw(12) << "Control(u)"
            << std::setw(12) << "Error(e)" << "\n";
  std::cout << "------------------------------------------------------------------------\n";

  std::cout << std::fixed;
  for (const auto& r : rows) {
    std::cout << std::setw(6)  << r.step
              << std::setw(10) << std::setprecision(2) << r.time
              << std::setw(12) << std::setprecision(4) << r.setpoint
              << std::setw(12) << std::setprecision(4) << r.output
              << std::setw(12) << std::setprecision(4) << r.control
              << std::setw(12) << std::setprecision(4) << r.error << "\n";
  }
}

bool saveCsv(const std::string& path, const std::vector<SimulationRow>& rows) {
  if (!isSafeCsvPath(path)) {
    return false;
  }
  const std::filesystem::path safe_path(path);
  std::ofstream out(safe_path, std::ios::out | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }
  out << "step;time;w;y;u;e\n";
  out << std::fixed << std::setprecision(6);
  for (const auto& r : rows) {
    out << r.step << ";"
        << r.time << ";"
        << r.setpoint << ";"
        << r.output << ";"
        << r.control << ";"
        << r.error << "\n";
  }
  return out.good();
}

SimulationConfig readSimulationConfig() {
  SimulationConfig cfg;

  std::cout << "--- ШАГ 1: ВЫБОР ОБЪЕКТА УПРАВЛЕНИЯ ---\n";
  std::cout << "[1] Model1_4 (Линейная дискретная модель)\n";
  std::cout << "[2] Model2_8 (Нелинейная модель)\n";
  std::cout << "[3] Model3_2 (Модель первого порядка / интегратор)\n";
  cfg.plant = static_cast<PlantType>(readInt("Ваш выбор", 1, 3, 3));

  std::cout << "\n--- ШАГ 2: КОЭФФИЦИЕНТЫ ПИД-РЕГУЛЯТОРА ---\n";
  cfg.kp = readDouble("Kp (Пропорциональный)", 2.4);
  cfg.ki = readDouble("Ki (Интегральный)", 1.6);
  cfg.kd = readDouble("Kd (Дифференциальный)", 0.15);
  cfg.dt = readDouble("dt (Шаг квантования по времени)", 0.1, true);
  cfg.u_min = readDouble("u_min (Мин. выход актуатора)", -100.0);
  cfg.u_max = readDouble("u_max (Макс. выход актуатора)", 100.0);

  if (cfg.u_min > cfg.u_max) {
    std::cout << "[WARN] u_min > u_max — значения поменяны местами.\n";
    std::swap(cfg.u_min, cfg.u_max);
  }

  std::cout << "\n--- ШАГ 3: РЕЖИМ СИМУЛЯЦИИ ---\n";
  std::cout << "[1] Режим А: Фиксированное число шагов (n)\n";
  std::cout << "[2] Режим Б: До достижения |e| <= epsilon\n";
  cfg.mode = readInt("Ваш выбор", 1, 2, 1);

  std::cout << "\n--- ШАГ 4: ПАРАМЕТРЫ СИМУЛЯЦИИ ---\n";
  cfg.setpoint = readDouble("Уставка w (желаемое значение)", 50.0);

  if (cfg.mode == 1) {
    cfg.fixed_steps = readInt("Количество шагов n", 1, 100000, 120);
  } else {
    cfg.epsilon = readDouble("Допустимая точность epsilon", 0.05, true);
    cfg.max_steps = readInt("Предельное число шагов", 1, 100000, 10000);
  }

  return cfg;
}

SimulationOutcome runSimulation(const SimulationConfig& cfg) {
  SimulationOutcome outcome;
  PlantState plant_state;
  plant_state.reset();

  PidController pid(cfg.kp, cfg.ki, cfg.kd, cfg.dt, cfg.u_min, cfg.u_max);
  pid.reset();

  const int limit = (cfg.mode == 1) ? cfg.fixed_steps : cfg.max_steps;
  outcome.history.reserve(static_cast<size_t>(std::min(limit, 100000)));

  bool stop_simulation = false;
  for (int i = 0; i < limit && !stop_simulation; ++i) {
    if (auto current_error = cfg.setpoint - plant_state.y;
        cfg.mode == 2 && i > 0 && std::abs(current_error) <= cfg.epsilon) {
      outcome.reached_epsilon = true;
      stop_simulation = true;
      continue;
    }

    const double u = pid.compute(cfg.setpoint, plant_state.y);
    const double y = stepPlant(cfg.plant, plant_state, u, cfg.dt);
    const double err_after = cfg.setpoint - y;

    outcome.history.push_back({i, i * cfg.dt, cfg.setpoint, err_after, u, y});

    if (cfg.mode == 2 && std::abs(err_after) <= cfg.epsilon) {
      outcome.reached_epsilon = true;
      stop_simulation = true;
    }
  }

  return outcome;
}

void reportSimulationMode(const SimulationConfig& cfg, const SimulationOutcome& outcome) {
  if (cfg.mode != 2) {
    return;
  }
  if (outcome.reached_epsilon) {
    std::cout << "\n[INFO] Режим Б: заданная точность |e| <= " << cfg.epsilon
              << " достигнута за " << outcome.history.size() << " шагов.\n";
  } else {
    std::cout << "\n[WARN] Режим Б: достигнут предел шагов (" << cfg.max_steps
              << "), точность |e| <= " << cfg.epsilon << " не достигнута.\n";
  }
}

void handleCsvExport(const std::string& csv_path, const std::vector<SimulationRow>& history) {
  if (csv_path.empty()) {
    return;
  }
  const std::string safe_csv_path = sanitizeForLog(csv_path);
  if (saveCsv(csv_path, history)) {
    std::cout << "[OK] Результаты сохранены в: " << safe_csv_path << "\n";
  } else {
    std::cout << "[ERROR] Не удалось записать CSV-файл: " << safe_csv_path << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::cout << "========================================\n";
  std::cout << " Моделирование САУ с ПИД-регулятором (ЛР 3)\n";
  std::cout << " Студент: ii02917\n";
  std::cout << "========================================\n\n";

  std::string csv_path = (argc > 1) ? argv[1] : "";
  const SimulationConfig cfg = readSimulationConfig();

  if (csv_path.empty()) {
    std::cout << "Путь для сохранения CSV (Enter — не сохранять): ";
    std::getline(std::cin, csv_path);
  }

  const SimulationOutcome outcome = runSimulation(cfg);
  printTable(outcome.history);
  reportSimulationMode(cfg, outcome);
  handleCsvExport(csv_path, outcome.history);

  return 0;
}