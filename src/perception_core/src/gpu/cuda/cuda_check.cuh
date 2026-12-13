/// @file cuda_check.cuh
/// @brief Vérification des appels CUDA : une erreur devient une exception C++.
#pragma once

#include <cuda_runtime.h>

#include <stdexcept>
#include <string>

namespace perception::gpu {

class CudaError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

inline void check(cudaError_t status, const char* what) {
  if (status != cudaSuccess) {
    throw CudaError(std::string(what) + " : " + cudaGetErrorString(status));
  }
}

}  // namespace perception::gpu
