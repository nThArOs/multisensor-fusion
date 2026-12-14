/// @file yolox_model.hpp
/// @brief Contrat d'un modèle YOLOX : forme de sortie et classes qui désignent un véhicule.
#pragma once

#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace perception_ros {

constexpr int kCocoClasses = 80;

/// @brief Contenu de `<modèle>.classes.txt` (avec ou sans `.onnx` dans le nom), comme dans
///        perception_alerts : une classe par ligne.
inline std::optional<std::vector<std::string>> readClassNames(const std::string& model_path) {
  const auto dot = model_path.rfind('.');
  const auto slash = model_path.find_last_of('/');
  const bool has_suffix = dot != std::string::npos && (slash == std::string::npos || dot > slash);
  for (const auto& stem :
       {model_path.substr(0, has_suffix ? dot : std::string::npos), model_path}) {
    std::ifstream file(stem + ".classes.txt");
    if (!file) continue;
    std::vector<std::string> names;
    for (std::string line; std::getline(file, line);) {
      const auto first = line.find_first_not_of(" \t\r");
      if (first == std::string::npos) continue;
      names.push_back(line.substr(first, line.find_last_not_of(" \t\r") - first + 1));
    }
    return names;
  }
  return std::nullopt;
}

/// @brief Nombre de classes d'après la forme de sortie `[1, cellules, 5 + classes]`.
/// @throws std::runtime_error si la sortie n'est pas un YOLOX brut pour une entrée `input` px.
inline int yoloxClasses(const std::vector<int>& shape, int input) {
  int cells = 0;
  for (const int stride : {8, 16, 32}) cells += (input / stride) * (input / stride);
  if (shape.size() != 3 || shape[0] != 1 || shape[1] != cells || shape[2] < 6) {
    std::string got;
    for (const int d : shape) got += (got.empty() ? "" : "x") + std::to_string(d);
    throw std::runtime_error("sortie " + got + ", attendu 1x" + std::to_string(cells) +
                             "x(5 + classes) pour une entrée de " + std::to_string(input) + " px");
  }
  return shape[2] - 5;
}

/// @brief Pour chaque classe du modèle, vrai si elle désigne un véhicule.
/// @throws std::runtime_error si les noms manquent, ne correspondent pas au modèle ou ne
///         contiennent aucun véhicule.
inline std::vector<bool> vehicleClasses(int classes,
                                        std::optional<std::vector<std::string>> names) {
  std::vector<bool> vehicle(classes, false);
  if (classes == kCocoClasses) {
    vehicle[2] = vehicle[5] = vehicle[7] = true;  // COCO : car, bus, truck
    return vehicle;
  }
  if (!names && classes == 1) names = std::vector<std::string>{"car"};
  if (!names || static_cast<int>(names->size()) != classes) {
    throw std::runtime_error("modèle à " + std::to_string(classes) +
                             " classes : il faut un fichier <modèle>.classes.txt de " +
                             std::to_string(classes) + " lignes");
  }
  bool any = false;
  for (int i = 0; i < classes; ++i) {
    const auto& name = (*names)[i];
    vehicle[i] = name == "car" || name == "bus" || name == "truck";
    any = any || vehicle[i];
  }
  if (!any) throw std::runtime_error("aucune classe véhicule (car, bus, truck) dans le modèle");
  return vehicle;
}

}  // namespace perception_ros
