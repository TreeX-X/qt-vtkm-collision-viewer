// =============================================================================
// main.cpp
// VTK-M + Kokkos + CUDA 碰撞检测 Demo 入口
//
// 技术栈:
//   - Qt5:         UI 框架，提供窗口和控件
//   - VTK 9.3.1:   3D 渲染引擎，显示 STL 模型
//   - VTK-m:       高性能科学计算库，提供碰撞检测算法
//   - Kokkos:      性能可移植层，VTK-m 通过它调度到 GPU
//   - CUDA:        NVIDIA GPU 硬件加速后端
//
// 数据流:
//   Qt(UI) -> VTK(渲染) <- VTK-m(计算) <- Kokkos(调度) <- CUDA(GPU执行)
// =============================================================================

#include "MainWindow.h"

#include <QApplication>
#include <QSurfaceFormat>
#include <QTextCodec>
#include <QVTKOpenGLNativeWidget.h>

#include <vtkObject.h>
#include <vtkOutputWindow.h>

#include <iostream>

int main(int argc, char** argv)
{
  // =====================================================
  // 1. 禁用 VTK 警告弹窗 (避免开发时干扰)
  // =====================================================
  vtkObject::GlobalWarningDisplayOff();

  // 将 VTK 输出重定向到 stderr 而非弹窗
  auto outputWindow = vtkSmartPointer<vtkOutputWindow>::New();
  vtkOutputWindow::SetInstance(outputWindow);

  // =====================================================
  // 2. 创建 Qt 应用 (必须最先创建)
  // =====================================================
  QApplication app(argc, argv);

  // 设置 UTF-8 编码以正确显示中文
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
  QTextCodec::setCodecForLocale(QTextCodec::codecForName("UTF-8"));
#endif

  app.setApplicationName("VTK-M Collision Detection Demo");
  app.setOrganizationName("VTK-M Kokkos CUDA Test");

  std::cout << "========================================" << std::endl;
  std::cout << "  VTK-M Collision Detection Demo" << std::endl;
  std::cout << "  Tech: Qt5 + VTK + VTK-m + Kokkos/CUDA" << std::endl;
  std::cout << "========================================" << std::endl;

  // =====================================================
  // 3. 设置 Qt OpenGL 格式
  //    (在 QApplication 之后，创建 Widget 之前)
  // =====================================================
  QSurfaceFormat format = QVTKOpenGLNativeWidget::defaultFormat();
  format.setSamples(4);  // 4x 抗锯齿
  format.setProfile(QSurfaceFormat::CoreProfile);
  QSurfaceFormat::setDefaultFormat(format);

  // =====================================================
  // 4. 创建并显示主窗口
  // =====================================================
  MainWindow window;
  window.show();

  std::cout << "Application started successfully." << std::endl;
  std::cout << "Please import two STL models to begin." << std::endl;

  // =====================================================
  // 5. 运行 Qt 事件循环
  // =====================================================
  return app.exec();
}
