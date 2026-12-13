/// @file device_buffer.cuh
/// @brief Ressources CUDA en RAII : mémoire device et stream.
#pragma once

#include <cuda_runtime.h>

#include <cstddef>
#include <utility>

#include "cuda_check.cuh"

namespace perception::gpu {

/// @brief Tableau en mémoire GPU, libéré automatiquement.
///
/// `reserve` ne réalloue que si la capacité demandée dépasse l'actuelle :
/// en régime établi (un nuage par scan), plus aucune allocation n'a lieu.
template <class T>
class DeviceBuffer {
 public:
  DeviceBuffer() = default;
  ~DeviceBuffer() { release(); }
  DeviceBuffer(const DeviceBuffer&) = delete;
  DeviceBuffer& operator=(const DeviceBuffer&) = delete;
  DeviceBuffer(DeviceBuffer&& other) noexcept { *this = std::move(other); }
  DeviceBuffer& operator=(DeviceBuffer&& other) noexcept {
    std::swap(ptr_, other.ptr_);
    std::swap(capacity_, other.capacity_);
    return *this;
  }

  void reserve(std::size_t count) {
    if (count <= capacity_) return;
    release();
    check(cudaMalloc(&ptr_, count * sizeof(T)), "cudaMalloc");
    capacity_ = count;
  }

  T* data() { return ptr_; }
  const T* data() const { return ptr_; }
  std::size_t capacity() const { return capacity_; }

 private:
  void release() {
    if (ptr_) cudaFree(ptr_);
    ptr_ = nullptr;
    capacity_ = 0;
  }

  T* ptr_{nullptr};
  std::size_t capacity_{0};
};

/// @brief Stream CUDA dédié, détruit automatiquement.
class CudaStream {
 public:
  CudaStream() { check(cudaStreamCreate(&stream_), "cudaStreamCreate"); }
  ~CudaStream() { cudaStreamDestroy(stream_); }
  CudaStream(const CudaStream&) = delete;
  CudaStream& operator=(const CudaStream&) = delete;

  cudaStream_t get() const { return stream_; }
  void synchronize() const { check(cudaStreamSynchronize(stream_), "cudaStreamSynchronize"); }

 private:
  cudaStream_t stream_{};
};

/// @brief Taille de grille pour couvrir `n` éléments avec des blocs de `block` threads.
inline int gridSize(int n, int block) { return (n + block - 1) / block; }

}  // namespace perception::gpu
