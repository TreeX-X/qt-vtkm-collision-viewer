// =============================================================================
// CollisionDetectorImpl.cu
// VTK-m + Kokkos + CUDA 碰撞检测实现
//
// 此文件必须由 CUDA 编译器 (nvcc) 编译，因为:
//   1. VTK-m 的 Kokkos 后端在 CUDA 设备上执行 worklet
//   2. 需要 CUDA runtime 来管理 GPU 内存
//   3. Kokkos::Cuda 执行空间需要 .cu 编译单元
// =============================================================================

#include "ICollisionDetector.h"
#include "VTKMCollisionDetector.h"

// ---- VTK-m 头文件 ----
#include <vtkm/cont/Algorithm.h>
#include <vtkm/cont/ArrayHandle.h>
#include <vtkm/cont/ArrayHandleCast.h>
#include <vtkm/cont/ArrayHandleTransform.h>
#include <vtkm/cont/CellLocatorBoundingIntervalHierarchy.h>
#include <vtkm/cont/CellSetSingleType.h>
#include <vtkm/cont/DataSet.h>
#include <vtkm/cont/DataSetBuilderExplicit.h>
#include <vtkm/cont/Initialize.h>
#include <vtkm/cont/RuntimeDeviceTracker.h>
#include <vtkm/cont/Timer.h>

#include <vtkm/exec/CellLocatorBoundingIntervalHierarchy.h>

#include <vtkm/worklet/DispatcherMapField.h>
#include <vtkm/worklet/WorkletMapField.h>

#include <vtkm/Math.h>
#include <vtkm/Types.h>
#include <vtkm/VectorAnalysis.h>
#include <vtkm/exec/CellInterpolate.h>
#include <vtkm/exec/ParametricCoordinates.h>

// ---- VTK 头文件 (用于 VTK <-> VTK-m 数据转换) ----
#include <vtkCellArray.h>
#include <vtkCleanPolyData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkTriangleFilter.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <limits>

#ifdef _WIN32
#include <windows.h>
#endif

// =============================================================================
// VTK-m Worklet: 计算点到三角形集合的最小距离
// 这个 Worklet 会被 Kokkos/CUDA 后端并行调度到 GPU 上执行
// =============================================================================

/// 计算一个点到一个三角形的最短距离
VTKM_EXEC
inline vtkm::Float64 PointToTriangleDistance(const vtkm::Vec3f_64& point, const vtkm::Vec3f_64& v0,
                                             const vtkm::Vec3f_64& v1, const vtkm::Vec3f_64& v2)
{
  // 使用向量投影法计算点到三角形平面的距离
  vtkm::Vec3f_64 edge0     = v1 - v0;
  vtkm::Vec3f_64 edge1     = v2 - v0;
  vtkm::Vec3f_64 v0ToPoint = point - v0;

  vtkm::Float64  a         = vtkm::Dot(edge0, edge0);
  vtkm::Float64  b         = vtkm::Dot(edge0, edge1);
  vtkm::Float64  c         = vtkm::Dot(edge1, edge1);
  vtkm::Float64  d         = vtkm::Dot(edge0, v0ToPoint);
  vtkm::Float64  e         = vtkm::Dot(edge1, v0ToPoint);

  vtkm::Float64  det       = a * c - b * b;
  vtkm::Float64  s         = b * e - c * d;
  vtkm::Float64  t         = b * d - a * e;

  // 确定最近点在三角形内部还是边/顶点上
  if (s + t <= det) {
    if (s < 0.0) {
      if (t < 0.0) {
        // region 4
        if (d < 0.0) {
          s = vtkm::Max(-d / a, 0.0);
          s = vtkm::Min(s, 1.0);
          t = 0.0;
        } else {
          s = 0.0;
          t = vtkm::Max(-e / c, 0.0);
          t = vtkm::Min(t, 1.0);
        }
      } else {
        // region 3
        s = 0.0;
        t = vtkm::Max(-e / c, 0.0);
        t = vtkm::Min(t, 1.0);
      }
    } else if (t < 0.0) {
      // region 5
      t = 0.0;
      s = vtkm::Max(-d / a, 0.0);
      s = vtkm::Min(s, 1.0);
    } else {
      // region 0 (inside triangle)
      vtkm::Float64 invDet = 1.0 / det;
      s *= invDet;
      t *= invDet;
    }
  } else {
    if (s < 0.0) {
      // region 2
      vtkm::Float64 tmp0 = b + d;
      vtkm::Float64 tmp1 = c + e;
      if (tmp1 > tmp0) {
        vtkm::Float64 numer = tmp1 - tmp0;
        vtkm::Float64 denom = a - 2.0 * b + c;
        s                   = vtkm::Max(numer / denom, 0.0);
        s                   = vtkm::Min(s, 1.0);
        t                   = 1.0 - s;
      } else {
        s = 0.0;
        t = vtkm::Max(-e / c, 0.0);
        t = vtkm::Min(t, 1.0);
      }
    } else if (t < 0.0) {
      // region 6
      vtkm::Float64 tmp0 = b + e;
      vtkm::Float64 tmp1 = a + d;
      if (tmp1 > tmp0) {
        vtkm::Float64 numer = tmp1 - tmp0;
        vtkm::Float64 denom = a - 2.0 * b + c;
        t                   = vtkm::Max(numer / denom, 0.0);
        t                   = vtkm::Min(t, 1.0);
        s                   = 1.0 - t;
      } else {
        t = 0.0;
        s = vtkm::Max(-d / a, 0.0);
        s = vtkm::Min(s, 1.0);
      }
    } else {
      // region 1
      vtkm::Float64 numer = (c + e) - (b + d);
      if (numer <= 0.0) {
        s = 0.0;
      } else {
        vtkm::Float64 denom = a - 2.0 * b + c;
        s                   = vtkm::Max(numer / denom, 0.0);
        s                   = vtkm::Min(s, 1.0);
      }
      t = 1.0 - s;
    }
  }

  vtkm::Vec3f_64 closest = v0 + s * edge0 + t * edge1;
  return vtkm::Magnitude(point - closest);
}

// =============================================================================
// VTK-m Worklet: 使用暴力搜索的精确最近距离查询
// 为了确保碰撞检测的准确性，遍历所有三角形
// 复杂度 O(n*m)，但结果准确可靠
//
// 注意: 使用 WholeArrayIn 传递三角形连接数组，而非 ExecObject 传递 CellSet。
// 因为 VTK-m 的 ExecObject 传输层调用 PrepareForExecution(device, token)，
// 但 CellSet 类型提供的是 PrepareForInput(device, from, to, token)，
// 接口不匹配会导致 GPU 上获取到空数据，所有距离保持 Infinity。
// =============================================================================
class BruteForceMinDistanceWorklet : public vtkm::worklet::WorkletMapField
{
  public:
  using ControlSignature   = void(FieldIn queryPoints, WholeArrayIn connectivity,
                                WholeArrayIn targetPoints, FieldOut minDistances);
  using ExecutionSignature = void(_1, _2, _3, _4);

  vtkm::Id NumTriangles;

  VTKM_CONT
  BruteForceMinDistanceWorklet(vtkm::Id numTriangles) : NumTriangles(numTriangles) {}

  template <typename ConnPortal, typename PointsPortal>
  VTKM_EXEC void operator()(const vtkm::Vec3f_64& queryPoint, const ConnPortal& connectivity,
                            const PointsPortal& targetPoints, vtkm::Float64& minDist) const
  {
    minDist = vtkm::Infinity64();

    // 遍历所有三角形，找到真正的最小距离
    for (vtkm::Id triId = 0; triId < NumTriangles; ++triId) {
      // 直接从连接数组获取顶点索引 (每个三角形3个连续索引)
      vtkm::Id       idx0   = connectivity.Get(triId * 3 + 0);
      vtkm::Id       idx1   = connectivity.Get(triId * 3 + 1);
      vtkm::Id       idx2   = connectivity.Get(triId * 3 + 2);

      // 获取点坐标并转换为 Float64 进行精确计算 (兼容 Float32 和 Float64 输入)
      auto           v0_raw = targetPoints.Get(idx0);
      auto           v1_raw = targetPoints.Get(idx1);
      auto           v2_raw = targetPoints.Get(idx2);

      vtkm::Vec3f_64 v0(static_cast<vtkm::Float64>(v0_raw[0]),
                        static_cast<vtkm::Float64>(v0_raw[1]),
                        static_cast<vtkm::Float64>(v0_raw[2]));
      vtkm::Vec3f_64 v1(static_cast<vtkm::Float64>(v1_raw[0]),
                        static_cast<vtkm::Float64>(v1_raw[1]),
                        static_cast<vtkm::Float64>(v1_raw[2]));
      vtkm::Vec3f_64 v2(static_cast<vtkm::Float64>(v2_raw[0]),
                        static_cast<vtkm::Float64>(v2_raw[1]),
                        static_cast<vtkm::Float64>(v2_raw[2]));

      // 计算到这个三角形的精确距离
      vtkm::Float64  dist = PointToTriangleDistance(queryPoint, v0, v1, v2);

      // 更新最小距离
      if (dist < minDist) {
        minDist = dist;
      }
    }
  }
};

// =============================================================================
// VTK-m Worklet: 使用 BVH Locator 的优化距离查询
// 利用 CellLocatorBoundingIntervalHierarchy 空间加速结构
// 复杂度从 O(n*m) 降至 O(n*log(m))
//
// 注意：BVH locator 只返回最近的单元格ID，需要通过连接数组获取顶点索引
// =============================================================================
class BVHMinDistanceWorklet : public vtkm::worklet::WorkletMapField
{
  public:
  using ControlSignature = void(FieldIn queryPoints, ExecObject locator, WholeArrayIn connectivity,
                                WholeArrayIn coords, FieldOut minDistances);
  using ExecutionSignature = void(_1, _2, _3, _4, _5);

  template <typename LocatorType, typename ConnPortal, typename CoordsPortal>
  VTKM_EXEC void operator()(const vtkm::Vec3f_64& queryPoint, const LocatorType& locator,
                            const ConnPortal& connectivity, const CoordsPortal& coords,
                            vtkm::Float64& minDist) const
  {
    // 使用 BVH 定位最近的单元（返回候选单元ID和参数坐标）
    vtkm::Id       cellId;
    vtkm::Vec3f    parametricCoords;
    vtkm::Vec3f_32 queryPointF32(static_cast<vtkm::Float32>(queryPoint[0]),
                                 static_cast<vtkm::Float32>(queryPoint[1]),
                                 static_cast<vtkm::Float32>(queryPoint[2]));

    locator.FindCell(queryPointF32, cellId, parametricCoords);

    if (cellId >= 0) {
      // BVH 找到了最近的单元，通过连接数组获取该三角形的三个顶点
      // 每个三角形有3个顶点索引，连续存储
      vtkm::Id       idx0   = connectivity.Get(cellId * 3 + 0);
      vtkm::Id       idx1   = connectivity.Get(cellId * 3 + 1);
      vtkm::Id       idx2   = connectivity.Get(cellId * 3 + 2);

      // 获取顶点坐标并转换为 Float64
      auto           v0_raw = coords.Get(idx0);
      auto           v1_raw = coords.Get(idx1);
      auto           v2_raw = coords.Get(idx2);

      vtkm::Vec3f_64 v0(static_cast<vtkm::Float64>(v0_raw[0]),
                        static_cast<vtkm::Float64>(v0_raw[1]),
                        static_cast<vtkm::Float64>(v0_raw[2]));
      vtkm::Vec3f_64 v1(static_cast<vtkm::Float64>(v1_raw[0]),
                        static_cast<vtkm::Float64>(v1_raw[1]),
                        static_cast<vtkm::Float64>(v1_raw[2]));
      vtkm::Vec3f_64 v2(static_cast<vtkm::Float64>(v2_raw[0]),
                        static_cast<vtkm::Float64>(v2_raw[1]),
                        static_cast<vtkm::Float64>(v2_raw[2]));

      // 计算精确距离
      minDist = PointToTriangleDistance(queryPoint, v0, v1, v2);
    } else {
      // BVH 未找到有效单元（可能查询点在网格外）
      minDist = vtkm::Infinity64();
    }
  }
};

// =============================================================================
// VTK-m Worklet: 对查询点应用 4x4 变换矩阵
// =============================================================================
class TransformPointWorklet : public vtkm::worklet::WorkletMapField
{
  public:
  using ControlSignature   = void(FieldIn inputPoints, FieldOut outputPoints);
  using ExecutionSignature = void(_1, _2);

  vtkm::Float64 Matrix[16];

  VTKM_CONT
  TransformPointWorklet(const double mat[16])
  {
    for (int i = 0; i < 16; ++i)
      Matrix[i] = mat[i];
  }

  VTKM_EXEC void operator()(const vtkm::Vec3f_64& inPt, vtkm::Vec3f_64& outPt) const
  {
    // 行优先 4x4 矩阵变换
    outPt[0] = Matrix[0] * inPt[0] + Matrix[1] * inPt[1] + Matrix[2] * inPt[2] + Matrix[3];
    outPt[1] = Matrix[4] * inPt[0] + Matrix[5] * inPt[1] + Matrix[6] * inPt[2] + Matrix[7];
    outPt[2] = Matrix[8] * inPt[0] + Matrix[9] * inPt[1] + Matrix[10] * inPt[2] + Matrix[11];
  }
};

// =============================================================================
// PIMPL 实现结构
// =============================================================================
struct VTKMCollisionDetector::Impl {
  // 原始 VTK 数据 (保留引用以便重新构建)
  vtkSmartPointer<vtkPolyData>                     staticMesh;
  vtkSmartPointer<vtkPolyData>                     movingMesh;

  // VTK-m DataSet 和 BVH 树加速结构
  vtkm::cont::DataSet                              staticDataSet;
  vtkm::cont::DataSet                              movingDataSet;
  vtkm::cont::CellLocatorBoundingIntervalHierarchy staticLocator;

  // VTK-m 数据（用于快速访问）
  vtkm::cont::ArrayHandle<vtkm::Vec3f_64>          staticPoints;
  vtkm::cont::ArrayHandle<vtkm::Vec3f_32>          staticPointsF32;  // BVH locator 使用 Float32
  vtkm::Id                                         staticNumTriangles = 0;

  vtkm::cont::ArrayHandle<vtkm::Vec3f_64>          movingPoints;
  vtkm::Id                                         movingNumTriangles = 0;

  // 三角形连接数组 (存储为扁平索引: [t0v0, t0v1, t0v2, t1v0, ...])
  // 直接通过 WholeArrayIn 传入 Worklet，避免 CellSet ExecObject 接口问题
  vtkm::cont::ArrayHandle<vtkm::Id>                staticConnectivity;
  vtkm::cont::ArrayHandle<vtkm::Id>                movingConnectivity;

  double                                           collisionThreshold = 0.5;
  bool                                             initialized        = false;
  std::string                                      deviceName;

  // ---- 辅助函数 ----

  /// 将 vtkPolyData 转换为 VTK-m DataSet 并构建 BVH 树
  /// 使用 VTK-m 的空间数据结构加速查询
  static bool ConvertToVTKmDataSet(vtkSmartPointer<vtkPolyData>             polyData,
                                   vtkm::cont::DataSet&                     outDataSet,
                                   vtkm::cont::ArrayHandle<vtkm::Vec3f_64>& outPoints,
                                   vtkm::cont::ArrayHandle<vtkm::Id>&       outConnectivity,
                                   vtkm::Id&                                outNumTriangles)
  {
    if (!polyData || polyData->GetNumberOfPoints() == 0)
      return false;

    // 先三角化网格 (确保只有三角形)
    auto triFilter = vtkSmartPointer<vtkTriangleFilter>::New();
    triFilter->SetInputData(polyData);
    triFilter->Update();

    auto triMesh = triFilter->GetOutput();
    if (!triMesh || triMesh->GetNumberOfCells() == 0)
      return false;

    // ---- 转换点坐标 ----
    vtkm::Id                    numPoints = triMesh->GetNumberOfPoints();
    std::vector<vtkm::Vec3f_64> pointsVec(numPoints);
    for (vtkm::Id i = 0; i < numPoints; ++i) {
      double p[3];
      triMesh->GetPoint(i, p);
      pointsVec[i] = vtkm::make_Vec(p[0], p[1], p[2]);
    }
    outPoints                      = vtkm::cont::make_ArrayHandle(pointsVec, vtkm::CopyFlag::On);

    // ---- 转换三角形连接 ----
    vtkm::Id              numCells = triMesh->GetNumberOfCells();
    std::vector<vtkm::Id> connVec;
    connVec.reserve(numCells * 3);

    auto cells = triMesh->GetPolys();
    cells->InitTraversal();
    vtkIdType        npts;
    const vtkIdType* pts;
    while (cells->GetNextCell(npts, pts)) {
      if (npts == 3) {
        connVec.push_back(static_cast<vtkm::Id>(pts[0]));
        connVec.push_back(static_cast<vtkm::Id>(pts[1]));
        connVec.push_back(static_cast<vtkm::Id>(pts[2]));
      }
    }
    outNumTriangles = static_cast<vtkm::Id>(connVec.size() / 3);

    // ---- 构建 VTK-m DataSet ----
    outConnectivity = vtkm::cont::make_ArrayHandle(connVec, vtkm::CopyFlag::On);

    // 创建三角形单元集
    vtkm::cont::CellSetSingleType<> cellSet;
    cellSet.Fill(numPoints, vtkm::CELL_SHAPE_TRIANGLE, 3, outConnectivity);

    // 构建 DataSet
    outDataSet.Clear();
    outDataSet.AddCoordinateSystem(vtkm::cont::CoordinateSystem("coordinates", outPoints));
    outDataSet.SetCellSet(cellSet);

    std::cout << "[VTK->VTK-m] Converted to DataSet: " << numPoints << " points, "
              << outNumTriangles << " triangles" << std::endl;
    return true;
  }
};

// =============================================================================
// VTKMCollisionDetector 实现
// =============================================================================

VTKMCollisionDetector::VTKMCollisionDetector() : m_impl(std::make_unique<Impl>()) {}

VTKMCollisionDetector::~VTKMCollisionDetector() = default;

bool VTKMCollisionDetector::initialize()
{
  try {
    // 设置Windows控制台为UTF-8编码以正确显示中文
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    setvbuf(stdout, nullptr, _IOFBF, 1000);
#endif

    // 初始化 VTK-m 运行时 (会自动探测 Kokkos/CUDA 后端)
    vtkm::cont::Initialize();

    // 查询可用的设备
    auto& tracker = vtkm::cont::GetRuntimeDeviceTracker();

    // 优先尝试 CUDA
    if (tracker.CanRunOn(vtkm::cont::DeviceAdapterTagCuda{})) {
      m_impl->deviceName = "CUDA (via Kokkos)";
      std::cout << "[VTK-m] Using CUDA backend via Kokkos" << std::endl;
    } else if (tracker.CanRunOn(vtkm::cont::DeviceAdapterTagKokkos{})) {
      m_impl->deviceName = "Kokkos";
      std::cout << "[VTK-m] Using Kokkos backend" << std::endl;
    } else if (tracker.CanRunOn(vtkm::cont::DeviceAdapterTagOpenMP{})) {
      m_impl->deviceName = "OpenMP";
      std::cout << "[VTK-m] Using OpenMP backend" << std::endl;
    } else {
      m_impl->deviceName = "Serial";
      std::cout << "[VTK-m] Using Serial backend (no GPU acceleration)" << std::endl;
    }

    m_impl->initialized = true;
    return true;
  } catch (const std::exception& e) {
    std::cerr << "[VTK-m] Initialization failed: " << e.what() << std::endl;
    return false;
  }
}

void VTKMCollisionDetector::setStaticMesh(vtkSmartPointer<vtkPolyData> mesh)
{
  m_impl->staticMesh = mesh;
  if (Impl::ConvertToVTKmDataSet(mesh, m_impl->staticDataSet, m_impl->staticPoints,
                                 m_impl->staticConnectivity, m_impl->staticNumTriangles)) {
    // 构建 BVH 树加速结构
    std::cout << "[VTK-m] Building BVH tree for static mesh..." << std::endl;

    // BVH locator 需要 Float32 坐标系，创建 Float32 版本的点数组
    vtkm::cont::Algorithm::Copy(
        vtkm::cont::make_ArrayHandleCast<vtkm::Vec3f_32>(m_impl->staticPoints),
        m_impl->staticPointsF32);

    // 重要：更新 staticDataSet 使用 Float32 坐标系，这样 CellSet 和坐标系类型一致
    m_impl->staticDataSet.AddCoordinateSystem(
        vtkm::cont::CoordinateSystem("coordinates", m_impl->staticPointsF32));

    // 设置 BVH locator
    m_impl->staticLocator.SetCellSet(m_impl->staticDataSet.GetCellSet());
    m_impl->staticLocator.SetCoordinates(m_impl->staticDataSet.GetCoordinateSystem());
    m_impl->staticLocator.Update();
    std::cout << "[VTK-m] BVH tree built successfully" << std::endl;
  }
}

void VTKMCollisionDetector::setMovingMesh(vtkSmartPointer<vtkPolyData> mesh)
{
  m_impl->movingMesh = mesh;
  Impl::ConvertToVTKmDataSet(mesh, m_impl->movingDataSet, m_impl->movingPoints,
                             m_impl->movingConnectivity, m_impl->movingNumTriangles);
}

CollisionResult VTKMCollisionDetector::detect(const double transform[16])
{
  CollisionResult result;
  result.backendName = m_impl->deviceName;

  if (m_impl->staticNumTriangles == 0 || m_impl->movingPoints.GetNumberOfValues() == 0) {
    result.collided = false;
    result.distance = std::numeric_limits<double>::max();
    return result;
  }

  auto startTime = std::chrono::high_resolution_clock::now();

  try {
    // ====================================================================
    // Step 1: 在 GPU 上对移动模型的点应用变换
    // ====================================================================
    TransformPointWorklet                                    transformWorklet(transform);
    vtkm::worklet::DispatcherMapField<TransformPointWorklet> transformDispatcher(transformWorklet);

    vtkm::cont::ArrayHandle<vtkm::Vec3f_64>                  transformedMovingPoints;
    transformDispatcher.Invoke(m_impl->movingPoints, transformedMovingPoints);

    // ====================================================================
    // Step 2: 优化的双向碰撞检测
    //         方向A: 使用 BVH Locator 加速（移动→静态）O(n*log(m))
    //         方向B: 仅在必要时使用暴力搜索（静态→移动）
    // ====================================================================

    // ---- 方向A: 移动模型顶点 → 静态模型表面 (BVH加速) ----
    BVHMinDistanceWorklet                                    bvhWorklet;
    vtkm::worklet::DispatcherMapField<BVHMinDistanceWorklet> bvhDispatcher(bvhWorklet);

    vtkm::cont::ArrayHandle<vtkm::Float64>                   fwdDistances;
    bvhDispatcher.Invoke(transformedMovingPoints, m_impl->staticLocator, m_impl->staticConnectivity,
                         m_impl->staticPointsF32, fwdDistances);

    // 使用 GPU Reduce 操作直接在 GPU 上找最小值（避免 CPU-GPU 传输）
    vtkm::Float64 fwdMinDist =
        vtkm::cont::Algorithm::Reduce(fwdDistances, vtkm::Infinity64(), vtkm::Minimum());

    // ---- 方向B: 静态模型顶点 → 移动模型表面 (暴力搜索，但仅在方向A距离接近阈值时执行) ----
    double revMinDist = std::numeric_limits<double>::max();

    // 优化：仅当方向A距离 < 阈值*2 时才执行方向B检测（早期退出优化）
    if (fwdMinDist < m_impl->collisionThreshold * 2.0) {
      BruteForceMinDistanceWorklet revWorklet(m_impl->movingNumTriangles);
      vtkm::worklet::DispatcherMapField<BruteForceMinDistanceWorklet> revDispatcher(revWorklet);

      vtkm::cont::ArrayHandle<vtkm::Float64>                          revDistances;
      revDispatcher.Invoke(m_impl->staticPoints, m_impl->movingConnectivity,
                           transformedMovingPoints, revDistances);

      // GPU Reduce 找最小值
      revMinDist = vtkm::cont::Algorithm::Reduce(revDistances, vtkm::Infinity64(), vtkm::Minimum());
    }

    // 取两个方向的最小值作为全局最小距离
    double globalMinDist = std::min(fwdMinDist, revMinDist);

    // 精简的调试输出（减少 I/O 开销）
    if (globalMinDist < m_impl->collisionThreshold * 1.5) {
      std::cout << "[Debug] Fwd=" << fwdMinDist << " Rev=" << revMinDist
                << " Global=" << globalMinDist << " Thresh=" << m_impl->collisionThreshold
                << std::endl;
    }

    // 获取碰撞点坐标（仅在发生碰撞时需要精确位置，使用 CPU 回读）
    if (globalMinDist < m_impl->collisionThreshold) {
      // 找到最小距离对应的索引
      if (fwdMinDist <= revMinDist) {
        // 方向A的最近点
        auto     fwdPortal = fwdDistances.ReadPortal();
        vtkm::Id fwdMinIdx = 0;
        for (vtkm::Id i = 0; i < fwdPortal.GetNumberOfValues(); ++i) {
          if (fwdPortal.Get(i) == fwdMinDist) {
            fwdMinIdx = i;
            break;
          }
        }
        auto tpPortal = transformedMovingPoints.ReadPortal();
        if (fwdMinIdx < tpPortal.GetNumberOfValues()) {
          auto cp                = tpPortal.Get(fwdMinIdx);
          result.contactPoint[0] = cp[0];
          result.contactPoint[1] = cp[1];
          result.contactPoint[2] = cp[2];
        }
      } else {
        // 方向B的最近点（仅在执行了方向B时）
        auto spPortal          = m_impl->staticPoints.ReadPortal();
        result.contactPoint[0] = spPortal.Get(0)[0];
        result.contactPoint[1] = spPortal.Get(0)[1];
        result.contactPoint[2] = spPortal.Get(0)[2];
      }
    }

    result.distance = globalMinDist;
    result.collided = (globalMinDist < m_impl->collisionThreshold);

    if (result.collided) {
      std::cout << "[Collision] DETECTED! Distance=" << globalMinDist
                << " mm < Threshold=" << m_impl->collisionThreshold << " mm" << std::endl;
    }
  } catch (const vtkm::cont::Error& e) {
    std::cerr << "[VTK-m] Detection error: " << e.GetMessage() << std::endl;
    result.collided = false;
    result.distance = std::numeric_limits<double>::max();
  }

  auto endTime         = std::chrono::high_resolution_clock::now();
  result.computeTimeMs = std::chrono::duration<double, std::milli>(endTime - startTime).count();

  return result;
}

std::string VTKMCollisionDetector::getBackendName() const { return m_impl->deviceName; }

bool        VTKMCollisionDetector::isGPUAccelerated() const
{
  return m_impl->deviceName.find("CUDA") != std::string::npos ||
         m_impl->deviceName.find("Kokkos") != std::string::npos;
}

void VTKMCollisionDetector::setCollisionThreshold(double threshold)
{
  m_impl->collisionThreshold = threshold;
}

double VTKMCollisionDetector::getCollisionThreshold() const { return m_impl->collisionThreshold; }

// =============================================================================
// 工厂方法实现
// =============================================================================
ICollisionDetector* ICollisionDetector::createBestAvailable()
{
  auto* detector = new VTKMCollisionDetector();
  if (detector->initialize()) {
    std::cout << "[Factory] Created VTK-m collision detector (" << detector->getBackendName() << ")"
              << std::endl;
    return detector;
  }

  std::cerr << "[Factory] Failed to initialize VTK-m detector" << std::endl;
  delete detector;
  return nullptr;
}
