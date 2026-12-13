/// @file compute_backend.hpp
/// @brief Choix du matériel de calcul pour les traitements accélérables.
#pragma once

#include <string>

namespace perception {

/// Backend demandé par l'utilisateur. `Auto` = CUDA si disponible, sinon CPU.
enum class ComputeBackend { Auto, Cpu, Cuda };

inline std::string toString(ComputeBackend b) {
  switch (b) {
    case ComputeBackend::Cpu:
      return "cpu";
    case ComputeBackend::Cuda:
      return "cuda";
    case ComputeBackend::Auto:
      break;
  }
  return "auto";
}

/// @brief Analyse "auto" / "cpu" / "cuda" (valeur inconnue -> Auto).
inline ComputeBackend computeBackendFromString(const std::string& s) {
  if (s == "cpu") return ComputeBackend::Cpu;
  if (s == "cuda" || s == "gpu") return ComputeBackend::Cuda;
  return ComputeBackend::Auto;
}

}  // namespace perception
