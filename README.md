# VTK-M Collision Detection Demo

## 项目概述

基于 **VTK-m + Kokkos + CUDA + VTK + Qt5** 的 GPU 加速碰撞检测演示工程。


### 界面预览：
![alt text](res/ui.png)


### 技术栈

| 组件 | 版本 | 作用 |
|------|------|------|
| **Qt5** | 5.x | UI 框架，提供窗口、控件、事件循环 |
| **VTK** | 9.3.1 (RelWithDebInfo) | 3D 渲染引擎，显示 STL 模型 |
| **VTK-m** | latest | 高性能科学计算库，碰撞检测算法 |
| **Kokkos** | latest | 性能可移植层，统一 CPU/GPU 调度 |
| **CUDA** | toolkit | NVIDIA GPU 硬件加速后端 |

### 数据流

```
用户操作(Qt UI) 
    → 导入 STL 文件 
    → VTK 渲染显示 
    → VTK-m 碰撞检测 (GPU Worklet)
    → Kokkos 执行空间调度 
    → CUDA 内核 (GPU 并行计算)
    → 结果回传 → VTK 更新显示 → Qt 界面反馈
```

## 功能说明

1. **模型导入**: Qt 文件对话框导入两个 STL 文件（静止模型 + 运动模型）
2. **VTK 渲染**: 两个模型在 VTK 3D 视口中实时渲染，支持旋转/缩放/平移
3. **路径运动**: 运动模型沿预设路径自动行进
4. **GPU 碰撞检测**: 
   - VTK PolyData 转换为 VTK-m DataSet（体现 VTK ↔ VTK-m 兼容性）
   - VTK-m Worklet 在 GPU 上并行计算点到三角形距离
   - Kokkos 自动选择最优后端（CUDA > OpenMP > Serial）
5. **碰撞告警**: 一旦检测到碰撞，立即停止运动并弹窗提示

## 项目结构

```
├── CMakeLists.txt                   # CMake 构建配置
├── include/
│   ├── MainWindow.h                 # Qt 主窗口头文件
│   ├── ICollisionDetector.h         # 碰撞检测抽象接口
│   └── VTKMCollisionDetector.h      # VTK-m 碰撞检测器声明
├── src/
│   ├── main.cpp                     # 应用入口
│   ├── MainWindow.cpp               # Qt 主窗口实现
│   └── CollisionDetectorImpl.cu     # CUDA/VTK-m 碰撞检测实现 (.cu)
└── README.md
```

## 构建方法

### 前置条件

- CMake ≥ 3.18
- CUDA Toolkit (匹配你的 GPU)
- 已编译安装:
  - VTK 9.3.1 (RelWithDebInfo) → `D:/devlib/VTK/vtkInstall931-rd`
  - VTK-m (Kokkos+CUDA 后端)   → `D:/ZK_Workspace/Git/VTK-M/vtkm-install`
  - Kokkos (CUDA 后端)          → `D:/ZK_Workspace/Git/VTK-M/kokkos-install`
  - Qt5

### CMake 配置

```bash
mkdir build && cd build
cmake .. -G "Visual Studio 17 2022" -A x64 \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DVTK_INSTALL_ROOT="D:/devlib/VTK/vtkInstall931-rd" \
  -DVTKM_INSTALL_ROOT="D:/ZK_Workspace/Git/VTK-M/vtkm-install" \
  -DKOKKOS_INSTALL_ROOT="D:/ZK_Workspace/Git/VTK-M/kokkos-install" \
  -DCMAKE_CUDA_ARCHITECTURES=75
```

### 编译

```bash
cmake --build . --config RelWithDebInfo
```

### 运行

```bash
./RelWithDebInfo/VtkmKokkosExample.exe
```

## 使用方法

1. 启动程序，打开主窗口
2. 点击 **"导入静止模型"** 按钮，选择一个 STL 文件作为参考物体
3. 点击 **"导入运动模型"** 按钮，选择另一个 STL 文件作为运动物体
4. 调整碰撞阈值和移动速度参数
5. 点击 **"开始"** 按钮，运动模型沿路径行进
6. 观察实时渲染和碰撞检测信息
7. 发生碰撞时，模拟自动停止并弹窗提示

## 关键技术亮点

### VTK-m ↔ VTK 数据互操作
```cpp
// VTK PolyData → VTK-m ArrayHandle
// 展示了 VTK 与 VTK-m 之间的无缝数据转换
vtkm::cont::ArrayHandle<vtkm::Vec3f_64> points;
```

### GPU 并行碰撞检测 Worklet
```cpp
class MinDistanceWorklet : public vtkm::worklet::WorkletMapField
{
    // 每个 GPU 线程处理一个查询点
    // Kokkos 自动调度到 CUDA 后端
    VTKM_EXEC void operator()(...) const { /* GPU 上执行 */ }
};
```

### Kokkos 设备自适应
程序启动时自动检测可用后端:
- ✅ CUDA (NVIDIA GPU) — 最优
- ✅ OpenMP (多核 CPU) — 次优  
- ✅ Serial (单核 CPU) — 兜底

## CUDA 架构参数

根据你的 GPU 型号设置 `CMAKE_CUDA_ARCHITECTURES`:

| GPU 系列 | 架构代号 | 值 |
|----------|---------|-----|
| GTX 10xx | Pascal | 61 |
| RTX 20xx | Turing | 75 |
| RTX 30xx | Ampere | 86 |
| RTX 40xx | Ada    | 89 |
