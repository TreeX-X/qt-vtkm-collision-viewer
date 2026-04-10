#pragma once
// =============================================================================
// ICollisionDetector.h
// 碰撞检测抽象接口
// 将碰撞检测逻辑与UI/渲染解耦，便于替换不同的后端实现
// =============================================================================

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <functional>
#include <string>
#include <vector>

/// 碰撞检测结果
struct CollisionResult {
  bool        collided      = false;  ///< 是否发生碰撞
  double      distance      = 0.0;    ///< 两个模型最近点之间的距离
  double      computeTimeMs = 0.0;    ///< 本次检测耗时 (毫秒)
  std::string backendName;            ///< 使用的后端名称 (如 "VTK-m/Kokkos/CUDA")

  /// 碰撞点坐标 (如果发生碰撞)
  double      contactPoint[3] = {0, 0, 0};
};

/// 碰撞检测器抽象接口
class ICollisionDetector
{
  public:
  virtual ~ICollisionDetector()                                               = default;

  /// 初始化检测器 (分配GPU资源等)
  virtual bool               initialize()                                     = 0;

  /// 设置静止模型 (参考模型)
  virtual void               setStaticMesh(vtkSmartPointer<vtkPolyData> mesh) = 0;

  /// 设置运动模型 (需要碰撞检测的模型)
  virtual void               setMovingMesh(vtkSmartPointer<vtkPolyData> mesh) = 0;

  /// 执行碰撞检测
  /// @param transform 4x4变换矩阵 (行优先), 应用于运动模型
  /// @return 碰撞检测结果
  virtual CollisionResult    detect(const double transform[16])               = 0;

  /// 获取后端名称
  virtual std::string        getBackendName() const                           = 0;

  /// 是否支持GPU加速
  virtual bool               isGPUAccelerated() const                         = 0;

  /// 工厂方法: 创建最优的碰撞检测器实例
  /// 优先使用 VTK-m/Kokkos/CUDA, 不可用时回退到CPU
  static ICollisionDetector* createBestAvailable();
};
