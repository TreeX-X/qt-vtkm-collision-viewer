#pragma once
// =============================================================================
// VTKMCollisionDetector.h
// 基于 VTK-m + Kokkos + CUDA 的 GPU 加速碰撞检测器
// =============================================================================

#include "ICollisionDetector.h"

#include <memory>

/// VTK-m 碰撞检测器 - 利用 Kokkos/CUDA 后端做 GPU 加速
///
/// 工作原理:
///   1. 将 VTK vtkPolyData 转换为 VTK-m DataSet (零拷贝或浅拷贝)
///   2. 在 GPU 上构建 AABB 包围盒树
///   3. 在 GPU 上并行计算两个网格的最近点距离
///   4. 当距离 < 阈值时判定为碰撞
///
/// 这体现了 VTK-m 与 VTK 的良好兼容性:
///   - vtkm::cont::DataSet 和 vtkPolyData 可以互相转换
///   - VTK-m 的 filter 可以直接作用于 VTK 的数据
///   - Kokkos 后端自动选择 CUDA/OpenMP 等硬件加速
class VTKMCollisionDetector : public ICollisionDetector
{
  public:
  VTKMCollisionDetector();
  ~VTKMCollisionDetector() override;

  // ---- ICollisionDetector 接口实现 ----
  bool            initialize() override;
  void            setStaticMesh(vtkSmartPointer<vtkPolyData> mesh) override;
  void            setMovingMesh(vtkSmartPointer<vtkPolyData> mesh) override;
  CollisionResult detect(const double transform[16]) override;
  std::string     getBackendName() const override;
  bool            isGPUAccelerated() const override;

  /// 设置碰撞距离阈值 (单位与模型一致)
  void            setCollisionThreshold(double threshold);
  double          getCollisionThreshold() const;

  private:
  struct Impl;  // PIMPL, 隐藏 VTK-m 头文件依赖
  std::unique_ptr<Impl> m_impl;
};
