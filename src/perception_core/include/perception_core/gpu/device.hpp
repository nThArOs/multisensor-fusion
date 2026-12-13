/// @file device.hpp
/// @brief Informations sur la disponibilité de CUDA (aucune dépendance CUDA dans ce header).
#pragma once

#include <string>

namespace perception::gpu {

/// Vrai si la bibliothèque a été compilée avec les kernels CUDA.
bool compiledWithCuda();

/// Vrai si compilé avec CUDA ET qu'un GPU est visible à l'exécution.
bool isAvailable();

/// Nom du GPU 0, ou "none".
std::string deviceName();

}  // namespace perception::gpu
