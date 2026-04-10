#pragma once
// =============================================================================
// MainWindow.h
// Qt 主窗口 - 集成 VTK 渲染窗口和碰撞检测控制
// =============================================================================

#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QMainWindow>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTextEdit>
#include <QTimer>

#include <vtkActor.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>

#include <QVTKOpenGLNativeWidget.h>

#include "ICollisionDetector.h"

#include <memory>
#include <vector>

/// 路径关键帧 (线性插值)
struct PathKeyframe {
  double position[3];  // xyz 位置
  double time;         // 归一化时间 [0, 1]
};

/// Qt主窗口
///
/// 布局:
///   ┌─────────────────────────────────────────────┐
///   │ 菜单栏 / 工具栏                              │
///   ├──────────────────────┬──────────────────────┤
///   │                      │  控制面板            │
///   │   VTK 渲染视口       │  - 导入STL按钮       │
///   │   (QVTKOpenGL        │  - 路径参数           │
///   │    NativeWidget)     │  - 碰撞阈值           │
///   │                      │  - 开始/暂停/重置     │
///   │                      │  - 状态信息           │
///   ├──────────────────────┴──────────────────────┤
///   │ 状态栏 / 日志                                │
///   └─────────────────────────────────────────────┘
class MainWindow : public QMainWindow
{
  Q_OBJECT

  public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;

  private slots:
  // ---- UI 操作 ----
  void onLoadStaticSTL();               ///< 导入静止模型 (STL)
  void onLoadMovingSTL();               ///< 导入运动模型 (STL)
  void onStartSimulation();             ///< 开始模拟
  void onPauseSimulation();             ///< 暂停/恢复模拟
  void onResetSimulation();             ///< 重置模拟
  void onThresholdChanged(double val);  ///< 碰撞阈值变更
  void onSpeedChanged(int val);         ///< 速度变更

  // ---- 模拟循环 ----
  void onSimulationStep();  ///< 定时器触发的每一帧

  private:
  // ---- 初始化 ----
  void                                          setupUI();                 ///< 构建 Qt UI
  void                                          setupVTK();                ///< 初始化 VTK 渲染管线
  void                                          setupCollisionDetector();  ///< 初始化碰撞检测器
  void                                          setupDefaultPath();        ///< 设置默认移动路径

  // ---- 辅助 ----
  vtkSmartPointer<vtkPolyData>                  loadSTL(const QString& filePath);
  void                                          updateMovingModelTransform(double t);
  void                                          interpolatePath(double t, double outPos[3]);
  void                                          logMessage(const QString& msg);
  void                                          showCollisionAlert(const CollisionResult& result);

  // ---- VTK 相关 ----
  QVTKOpenGLNativeWidget*                       m_vtkWidget = nullptr;
  vtkSmartPointer<vtkRenderer>                  m_renderer;
  vtkSmartPointer<vtkGenericOpenGLRenderWindow> m_renderWindow;

  // 模型 Actor
  vtkSmartPointer<vtkActor>                     m_staticActor;
  vtkSmartPointer<vtkActor>                     m_movingActor;
  vtkSmartPointer<vtkPolyDataMapper>            m_staticMapper;
  vtkSmartPointer<vtkPolyDataMapper>            m_movingMapper;

  // 原始 PolyData
  vtkSmartPointer<vtkPolyData>                  m_staticPolyData;
  vtkSmartPointer<vtkPolyData>                  m_movingPolyData;

  // 路径可视化
  vtkSmartPointer<vtkActor>                     m_pathActor;

  // ---- 碰撞检测 ----
  std::unique_ptr<ICollisionDetector>           m_collisionDetector;

  // ---- 路径 & 动画 ----
  std::vector<PathKeyframe>                     m_path;
  double                                        m_currentTime     = 0.0;
  double                                        m_timeStep        = 0.005;
  bool                                          m_isRunning       = false;
  bool                                          m_isPaused        = false;

  QTimer*                                       m_simulationTimer = nullptr;

  // ---- UI 控件 ----
  QPushButton*                                  m_btnLoadStatic   = nullptr;
  QPushButton*                                  m_btnLoadMoving   = nullptr;
  QPushButton*                                  m_btnStart        = nullptr;
  QPushButton*                                  m_btnPause        = nullptr;
  QPushButton*                                  m_btnReset        = nullptr;
  QDoubleSpinBox*                               m_spinThreshold   = nullptr;
  QSlider*                                      m_sliderSpeed     = nullptr;
  QLabel*                                       m_labelStatus     = nullptr;
  QLabel*                                       m_labelBackend    = nullptr;
  QLabel*                                       m_labelFPS        = nullptr;
  QProgressBar*                                 m_progressBar     = nullptr;
  QTextEdit*                                    m_logView         = nullptr;
};
