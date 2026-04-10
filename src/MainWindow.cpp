// =============================================================================
// MainWindow.cpp
// Qt 主窗口实现 - VTK渲染 + 碰撞检测控制
// =============================================================================

#include "MainWindow.h"
#include "VTKMCollisionDetector.h"

#include <QApplication>
#include <QDateTime>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QMenuBar>
#include <QMessageBox>
#include <QSplitter>
#include <QStatusBar>
#include <QToolBar>
#include <QVBoxLayout>

// VTK
#include <vtkAppendPolyData.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkLightKit.h>
#include <vtkLineSource.h>
#include <vtkNamedColors.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSTLReader.h>
#include <vtkSphereSource.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <sstream>

#define M_PI 3.14159265358979323846

// =============================================================================
// 构造 & 析构
// =============================================================================

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent)
{
  setupUI();
  setupVTK();
  setupCollisionDetector();
  setupDefaultPath();

  setWindowTitle("VTK-M Collision Detection Demo (VTK-m + Kokkos + CUDA)");
  resize(1400, 900);

  logMessage("应用启动完成，请导入两个STL模型开始碰撞检测演示。");
}

MainWindow::~MainWindow()
{
  if (m_simulationTimer) {
    m_simulationTimer->stop();
  }
}

// =============================================================================
// UI 构建
// =============================================================================

void MainWindow::setupUI()
{
  // ---- 中心组件 ----
  auto* centralWidget = new QWidget(this);
  setCentralWidget(centralWidget);

  auto* mainLayout = new QHBoxLayout(centralWidget);
  mainLayout->setContentsMargins(4, 4, 4, 4);

  // ---- VTK 渲染区域 ----
  m_vtkWidget = new QVTKOpenGLNativeWidget(this);
  m_vtkWidget->setMinimumSize(800, 600);

  // ---- 右侧控制面板 ----
  auto* controlPanel = new QWidget(this);
  controlPanel->setFixedWidth(320);
  auto* controlLayout = new QVBoxLayout(controlPanel);
  controlLayout->setSpacing(8);

  // -- 模型导入组 --
  auto* groupImport  = new QGroupBox("模型导入", this);
  auto* importLayout = new QVBoxLayout(groupImport);

  m_btnLoadStatic    = new QPushButton("📦 导入静止模型 (STL)", this);
  m_btnLoadStatic->setToolTip("导入参考/静止模型，碰撞检测中不会移动");
  m_btnLoadMoving = new QPushButton("🚗 导入运动模型 (STL)", this);
  m_btnLoadMoving->setToolTip("导入运动模型，沿路径移动并检测碰撞");

  importLayout->addWidget(m_btnLoadStatic);
  importLayout->addWidget(m_btnLoadMoving);
  controlLayout->addWidget(groupImport);

  // -- 参数设置组 --
  auto* groupParams  = new QGroupBox("碰撞检测参数", this);
  auto* paramsLayout = new QVBoxLayout(groupParams);

  // 碰撞阈值
  auto* threshLayout = new QHBoxLayout();
  threshLayout->addWidget(new QLabel("碰撞阈值:", this));
  m_spinThreshold = new QDoubleSpinBox(this);
  m_spinThreshold->setRange(0.01, 100.0);
  m_spinThreshold->setValue(0.5);
  m_spinThreshold->setSingleStep(0.1);
  m_spinThreshold->setDecimals(2);
  m_spinThreshold->setSuffix(" mm");
  threshLayout->addWidget(m_spinThreshold);
  paramsLayout->addLayout(threshLayout);

  // 移动速度
  auto* speedLayout = new QHBoxLayout();
  speedLayout->addWidget(new QLabel("移动速度:", this));
  m_sliderSpeed = new QSlider(Qt::Horizontal, this);
  m_sliderSpeed->setRange(1, 100);
  m_sliderSpeed->setValue(20);
  speedLayout->addWidget(m_sliderSpeed);
  paramsLayout->addLayout(speedLayout);

  controlLayout->addWidget(groupParams);

  // -- 模拟控制组 --
  auto* groupControl     = new QGroupBox("模拟控制", this);
  auto* controlBtnLayout = new QHBoxLayout(groupControl);

  m_btnStart             = new QPushButton("▶ 开始", this);
  m_btnPause             = new QPushButton("⏸ 暂停", this);
  m_btnReset             = new QPushButton("⏹ 重置", this);

  m_btnStart->setStyleSheet(
      "QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 8px; }");
  m_btnPause->setStyleSheet(
      "QPushButton { background-color: #FF9800; color: white; font-weight: bold; padding: 8px; }");
  m_btnReset->setStyleSheet(
      "QPushButton { background-color: #f44336; color: white; font-weight: bold; padding: 8px; }");

  m_btnPause->setEnabled(false);
  m_btnStart->setEnabled(false);

  controlBtnLayout->addWidget(m_btnStart);
  controlBtnLayout->addWidget(m_btnPause);
  controlBtnLayout->addWidget(m_btnReset);
  controlLayout->addWidget(groupControl);

  // -- 状态信息组 --
  auto* groupStatus  = new QGroupBox("运行状态", this);
  auto* statusLayout = new QVBoxLayout(groupStatus);

  m_labelBackend     = new QLabel("后端: 初始化中...", this);
  m_labelBackend->setStyleSheet("color: #2196F3; font-weight: bold;");
  statusLayout->addWidget(m_labelBackend);

  m_labelStatus = new QLabel("状态: 等待导入模型", this);
  statusLayout->addWidget(m_labelStatus);

  m_labelFPS = new QLabel("检测耗时: --", this);
  statusLayout->addWidget(m_labelFPS);

  m_progressBar = new QProgressBar(this);
  m_progressBar->setRange(0, 100);
  m_progressBar->setValue(0);
  m_progressBar->setFormat("进度: %p%");
  statusLayout->addWidget(m_progressBar);

  controlLayout->addWidget(groupStatus);

  // -- 日志 --
  auto* groupLog  = new QGroupBox("日志", this);
  auto* logLayout = new QVBoxLayout(groupLog);
  m_logView       = new QTextEdit(this);
  m_logView->setReadOnly(true);
  m_logView->setMaximumHeight(200);
  m_logView->setStyleSheet("QTextEdit { font-family: Consolas, monospace; font-size: 11px; "
                           "background: #1e1e1e; color: #d4d4d4; }");
  logLayout->addWidget(m_logView);
  controlLayout->addWidget(groupLog);

  controlLayout->addStretch();

  // ---- 分割器 ----
  auto* splitter = new QSplitter(Qt::Horizontal, this);
  splitter->addWidget(m_vtkWidget);
  splitter->addWidget(controlPanel);
  splitter->setStretchFactor(0, 1);
  splitter->setStretchFactor(1, 0);

  mainLayout->addWidget(splitter);

  // ---- 状态栏 ----
  statusBar()->showMessage("就绪");

  // ---- 信号连接 ----
  connect(m_btnLoadStatic, &QPushButton::clicked, this, &MainWindow::onLoadStaticSTL);
  connect(m_btnLoadMoving, &QPushButton::clicked, this, &MainWindow::onLoadMovingSTL);
  connect(m_btnStart, &QPushButton::clicked, this, &MainWindow::onStartSimulation);
  connect(m_btnPause, &QPushButton::clicked, this, &MainWindow::onPauseSimulation);
  connect(m_btnReset, &QPushButton::clicked, this, &MainWindow::onResetSimulation);
  connect(m_spinThreshold, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &MainWindow::onThresholdChanged);
  connect(m_sliderSpeed, &QSlider::valueChanged, this, &MainWindow::onSpeedChanged);

  // ---- 模拟定时器 ----
  m_simulationTimer = new QTimer(this);
  m_simulationTimer->setInterval(33);  // ~30 FPS (优化: 降低到 30fps 减少 CPU 负载)
  connect(m_simulationTimer, &QTimer::timeout, this, &MainWindow::onSimulationStep);
}

// =============================================================================
// VTK 初始化
// =============================================================================

void MainWindow::setupVTK()
{
  // 创建渲染器和渲染窗口
  m_renderer     = vtkSmartPointer<vtkRenderer>::New();
  m_renderWindow = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
  m_renderWindow->AddRenderer(m_renderer);

  // 绑定到 Qt widget
  m_vtkWidget->setRenderWindow(m_renderWindow);

  // 设置背景 (渐变)
  m_renderer->SetBackground(0.1, 0.1, 0.15);
  m_renderer->SetBackground2(0.3, 0.3, 0.4);
  m_renderer->GradientBackgroundOn();

  // 添加坐标轴指示器
  auto axesActor         = vtkSmartPointer<vtkAxesActor>::New();
  auto orientationWidget = vtkSmartPointer<vtkOrientationMarkerWidget>::New();
  orientationWidget->SetOrientationMarker(axesActor);
  orientationWidget->SetInteractor(m_renderWindow->GetInteractor());
  orientationWidget->SetViewport(0.0, 0.0, 0.15, 0.15);
  orientationWidget->SetEnabled(1);
  orientationWidget->InteractiveOff();

  // 添加灯光
  auto lightKit = vtkSmartPointer<vtkLightKit>::New();
  lightKit->AddLightsToRenderer(m_renderer);

  // 设置相机
  auto camera = m_renderer->GetActiveCamera();
  camera->SetPosition(50, 50, 50);
  camera->SetFocalPoint(0, 0, 0);
  camera->SetViewUp(0, 1, 0);
  m_renderer->ResetCamera();

  // 创建 Actor (先创建空的，后面加载模型时设置数据)
  m_staticMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
  m_staticActor  = vtkSmartPointer<vtkActor>::New();
  m_staticActor->SetMapper(m_staticMapper);
  m_staticActor->GetProperty()->SetColor(0.6, 0.7, 0.8);  // 淡蓝色
  m_staticActor->GetProperty()->SetOpacity(0.6);
  m_staticActor->GetProperty()->SetAmbient(0.2);
  m_staticActor->GetProperty()->SetDiffuse(0.8);
  m_staticActor->GetProperty()->SetSpecular(0.3);
  m_staticActor->SetVisibility(false);

  m_movingMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
  m_movingActor  = vtkSmartPointer<vtkActor>::New();
  m_movingActor->SetMapper(m_movingMapper);
  m_movingActor->GetProperty()->SetColor(0.9, 0.5, 0.2);  // 橙色
  m_movingActor->GetProperty()->SetAmbient(0.2);
  m_movingActor->GetProperty()->SetDiffuse(0.8);
  m_movingActor->GetProperty()->SetSpecular(0.3);
  m_movingActor->SetVisibility(false);

  m_renderer->AddActor(m_staticActor);
  m_renderer->AddActor(m_movingActor);

  logMessage("[VTK] 渲染管线初始化完成");
}

// =============================================================================
// 碰撞检测器初始化
// =============================================================================

void MainWindow::setupCollisionDetector()
{
  logMessage("[碰撞检测] 初始化 VTK-m / Kokkos / CUDA 后端...");
  QApplication::processEvents();

  ICollisionDetector* raw = ICollisionDetector::createBestAvailable();
  if (raw) {
    m_collisionDetector.reset(raw);

    QString backendStr = QString::fromStdString(m_collisionDetector->getBackendName());
    bool    gpu        = m_collisionDetector->isGPUAccelerated();
    m_labelBackend->setText(QString("后端: %1 %2").arg(backendStr, gpu ? "🚀 GPU加速" : "🐢 CPU"));

    logMessage(QString("[碰撞检测] 后端初始化成功: %1").arg(backendStr));
  } else {
    m_labelBackend->setText("后端: 初始化失败!");
    m_labelBackend->setStyleSheet("color: red; font-weight: bold;");
    logMessage("[碰撞检测] ❌ 后端初始化失败！");
  }
}

// =============================================================================
// 默认移动路径
// =============================================================================

void MainWindow::setupDefaultPath()
{
  // 默认路径: 螺旋接近原点
  // 从远处开始，围绕Z轴旋转，半径逐渐减小，最终接近原点
  m_path.clear();

  const double initialRadius = 100.0;  // 初始半径
  const double finalRadius   = 10.0;   // 最终半径
  const double totalTurns    = 2.5;    // 总旋转圈数
  const int    numSteps      = 20;     // 路径关键帧数量

  for (int i = 0; i < numSteps; ++i) {
    double t      = static_cast<double>(i) / (numSteps - 1);            // 0.0 ~ 1.0
    double angle  = totalTurns * 2.0 * M_PI * t;                        // 旋转角度
    double radius = initialRadius + (finalRadius - initialRadius) * t;  // 半径线性减小

    // 螺旋轨迹 (XY平面旋转，Z轴缓慢下降)
    double x      = radius * std::cos(angle);
    double y      = radius * std::sin(angle);
    double z      = 5.0 * (1.0 - t);  // 从 z=5 降到 z=0

    m_path.push_back({{x, y, z}, t});
  }

  logMessage(QString("[路径] 螺旋路径已设置，共 %1 个关键帧，%.1f 圈旋转")
                 .arg(m_path.size())
                 .arg(totalTurns));
}

// =============================================================================
// STL 加载
// =============================================================================

vtkSmartPointer<vtkPolyData> MainWindow::loadSTL(const QString& filePath)
{
  auto reader = vtkSmartPointer<vtkSTLReader>::New();
  reader->SetFileName(filePath.toStdString().c_str());
  reader->Update();

  auto output = reader->GetOutput();
  if (!output || output->GetNumberOfPoints() == 0) {
    logMessage(QString("[加载] ❌ 无法读取文件: %1").arg(filePath));
    return nullptr;
  }

  logMessage(QString("[加载] ✅ %1 (顶点: %2, 面: %3)")
                 .arg(QFileInfo(filePath).fileName())
                 .arg(output->GetNumberOfPoints())
                 .arg(output->GetNumberOfCells()));

  return output;
}

void MainWindow::onLoadStaticSTL()
{
  QString filePath = QFileDialog::getOpenFileName(this, "导入静止模型", QString(),
                                                  "STL Files (*.stl);;All Files (*)");

  if (filePath.isEmpty())
    return;

  auto polyData = loadSTL(filePath);
  if (!polyData)
    return;

  m_staticPolyData = polyData;

  // 计算模型包围盒中心，将模型移到原点
  double bounds[6];
  m_staticPolyData->GetBounds(bounds);
  double center[3] = {(bounds[0] + bounds[1]) / 2.0, (bounds[2] + bounds[3]) / 2.0,
                      (bounds[4] + bounds[5]) / 2.0};

  auto   transform = vtkSmartPointer<vtkTransform>::New();
  transform->Translate(-center[0], -center[1], -center[2]);

  auto transformFilter = vtkSmartPointer<vtkTransformPolyDataFilter>::New();
  transformFilter->SetInputData(m_staticPolyData);
  transformFilter->SetTransform(transform);
  transformFilter->Update();

  m_staticPolyData = transformFilter->GetOutput();

  logMessage(QString("[静止模型] 已移动到原点，原中心: (%1, %2, %3)")
                 .arg(center[0], 0, 'f', 2)
                 .arg(center[1], 0, 'f', 2)
                 .arg(center[2], 0, 'f', 2));

  // 设置VTK显示
  m_staticMapper->SetInputData(m_staticPolyData);
  m_staticActor->SetVisibility(true);

  // 更新碰撞检测器
  if (m_collisionDetector)
    m_collisionDetector->setStaticMesh(m_staticPolyData);

  m_renderer->ResetCamera();
  m_renderWindow->Render();

  m_labelStatus->setText("状态: 静止模型已加载");

  // 两个模型都加载后启用开始按钮
  if (m_staticPolyData && m_movingPolyData)
    m_btnStart->setEnabled(true);
}

void MainWindow::onLoadMovingSTL()
{
  QString filePath = QFileDialog::getOpenFileName(this, "导入运动模型", QString(),
                                                  "STL Files (*.stl);;All Files (*)");

  if (filePath.isEmpty())
    return;

  auto polyData = loadSTL(filePath);
  if (!polyData)
    return;

  m_movingPolyData = polyData;

  // 计算模型包围盒中心，将模型中心对齐到原点（方便后续变换）
  double bounds[6];
  m_movingPolyData->GetBounds(bounds);
  double center[3] = {(bounds[0] + bounds[1]) / 2.0, (bounds[2] + bounds[3]) / 2.0,
                      (bounds[4] + bounds[5]) / 2.0};

  auto   transform = vtkSmartPointer<vtkTransform>::New();
  transform->Translate(-center[0], -center[1], -center[2]);

  auto transformFilter = vtkSmartPointer<vtkTransformPolyDataFilter>::New();
  transformFilter->SetInputData(m_movingPolyData);
  transformFilter->SetTransform(transform);
  transformFilter->Update();

  m_movingPolyData = transformFilter->GetOutput();

  logMessage(QString("[运动模型] 已中心化，原中心: (%1, %2, %3)")
                 .arg(center[0], 0, 'f', 2)
                 .arg(center[1], 0, 'f', 2)
                 .arg(center[2], 0, 'f', 2));

  // 设置VTK显示
  m_movingMapper->SetInputData(m_movingPolyData);
  m_movingActor->SetVisibility(true);

  // 更新碰撞检测器
  if (m_collisionDetector)
    m_collisionDetector->setMovingMesh(m_movingPolyData);

  // 将运动模型放到路径起点（距离原点一定距离）
  if (!m_path.empty()) {
    updateMovingModelTransform(0.0);
    logMessage(QString("[运动模型] 已放置到路径起点: (%1, %2, %3)")
                   .arg(m_path[0].position[0], 0, 'f', 2)
                   .arg(m_path[0].position[1], 0, 'f', 2)
                   .arg(m_path[0].position[2], 0, 'f', 2));
  }

  m_renderer->ResetCamera();
  m_renderWindow->Render();

  m_labelStatus->setText("状态: 运动模型已加载");

  if (m_staticPolyData && m_movingPolyData)
    m_btnStart->setEnabled(true);
}

// =============================================================================
// 模拟控制
// =============================================================================

void MainWindow::onStartSimulation()
{
  if (!m_staticPolyData || !m_movingPolyData) {
    QMessageBox::warning(this, "提示", "请先导入静止模型和运动模型！");
    return;
  }

  if (!m_collisionDetector) {
    QMessageBox::critical(this, "错误", "碰撞检测器未初始化！");
    return;
  }

  m_currentTime = 0.0;
  m_isRunning   = true;
  m_isPaused    = false;

  m_btnStart->setEnabled(false);
  m_btnPause->setEnabled(true);
  m_btnLoadStatic->setEnabled(false);
  m_btnLoadMoving->setEnabled(false);

  // 更新碰撞阈值
  if (auto* vtkmDetector = dynamic_cast<VTKMCollisionDetector*>(m_collisionDetector.get())) {
    vtkmDetector->setCollisionThreshold(m_spinThreshold->value());
  }

  logMessage("[模拟] ▶ 开始碰撞检测模拟...");
  m_labelStatus->setText("状态: 模拟运行中...");
  m_labelStatus->setStyleSheet("color: green; font-weight: bold;");

  // 恢复运动模型颜色
  m_movingActor->GetProperty()->SetColor(0.9, 0.5, 0.2);

  m_simulationTimer->start();
}

void MainWindow::onPauseSimulation()
{
  m_isPaused = !m_isPaused;

  if (m_isPaused) {
    m_simulationTimer->stop();
    m_btnPause->setText("▶ 恢复");
    m_labelStatus->setText("状态: 已暂停");
    logMessage("[模拟] ⏸ 已暂停");
  } else {
    m_simulationTimer->start();
    m_btnPause->setText("⏸ 暂停");
    m_labelStatus->setText("状态: 模拟运行中...");
    logMessage("[模拟] ▶ 已恢复");
  }
}

void MainWindow::onResetSimulation()
{
  m_simulationTimer->stop();
  m_isRunning   = false;
  m_isPaused    = false;
  m_currentTime = 0.0;

  m_btnStart->setEnabled(m_staticPolyData && m_movingPolyData);
  m_btnPause->setEnabled(false);
  m_btnPause->setText("⏸ 暂停");
  m_btnLoadStatic->setEnabled(true);
  m_btnLoadMoving->setEnabled(true);

  m_progressBar->setValue(0);
  m_labelStatus->setText("状态: 已重置");
  m_labelStatus->setStyleSheet("");
  m_labelFPS->setText("检测耗时: --");

  // 恢复运动模型到起点位置和颜色
  if (m_movingPolyData) {
    m_movingActor->GetProperty()->SetColor(0.9, 0.5, 0.2);
    updateMovingModelTransform(0.0);
  }

  m_renderWindow->Render();
  logMessage("[模拟] ⏹ 已重置");
}

void MainWindow::onThresholdChanged(double val)
{
  if (auto* vtkmDetector = dynamic_cast<VTKMCollisionDetector*>(m_collisionDetector.get())) {
    vtkmDetector->setCollisionThreshold(val);
  }
  logMessage(QString("[参数] 碰撞阈值: %1").arg(val));
}

void MainWindow::onSpeedChanged(int val)
{
  // val: 1~100, 映射到 timeStep: 0.001 ~ 0.02
  m_timeStep = 0.001 + (val / 100.0) * 0.019;
  logMessage(QString("[参数] 移动速度: %1 (步长: %2)").arg(val).arg(m_timeStep, 0, 'f', 4));
}

// =============================================================================
// 模拟主循环 - 每帧执行
// =============================================================================

void MainWindow::onSimulationStep()
{
  if (!m_isRunning || m_isPaused)
    return;

  // ---- 1. 推进时间 ----
  m_currentTime += m_timeStep;
  if (m_currentTime > 1.0) {
    m_currentTime = 1.0;
    m_simulationTimer->stop();
    m_isRunning = false;
    m_labelStatus->setText("状态: 路径走完 (无碰撞)");
    m_labelStatus->setStyleSheet("color: #4CAF50; font-weight: bold;");
    m_btnStart->setEnabled(true);
    m_btnPause->setEnabled(false);
    m_btnLoadStatic->setEnabled(true);
    m_btnLoadMoving->setEnabled(true);
    logMessage("[模拟] ✅ 路径走完，未发生碰撞");
    return;
  }

  // 更新进度条
  m_progressBar->setValue(static_cast<int>(m_currentTime * 100));

  // ---- 2. 计算当前位置 ----
  double currentPos[3] = {0, 0, 0};
  interpolatePath(m_currentTime, currentPos);

  // ---- 3. 构建变换矩阵 (平移到当前位置) ----
  double        transform[16]     = {1, 0, 0, currentPos[0], 0, 1, 0, currentPos[1],
                                     0, 0, 1, currentPos[2], 0, 0, 0, 1};

  // ---- 4. 动态碰撞检测频率控制 ----
  // 优化：不是每帧都做检测，根据上次距离动态调整
  static int    frameCounter      = 0;
  static double lastDistance      = std::numeric_limits<double>::max();

  int           detectionInterval = 1;  // 默认每帧检测

  // 如果上次距离很远，减少检测频率
  if (lastDistance > m_spinThreshold->value() * 10.0) {
    detectionInterval = 5;  // 每 5 帧检测一次
  } else if (lastDistance > m_spinThreshold->value() * 3.0) {
    detectionInterval = 2;  // 每 2 帧检测一次
  }

  frameCounter++;
  bool            shouldDetect = (frameCounter % detectionInterval == 0);

  CollisionResult result;
  if (shouldDetect && m_collisionDetector) {
    // 执行 GPU 碰撞检测
    result       = m_collisionDetector->detect(transform);
    lastDistance = result.distance;

    // 更新状态显示 (仅在检测时更新)
    m_labelFPS->setText(QString("检测耗时: %1 ms (%2)")
                            .arg(result.computeTimeMs, 0, 'f', 2)
                            .arg(QString::fromStdString(result.backendName)));
  }

  // ---- 5. 更新 VTK 显示 (每帧都更新，保证流畅度) ----
  updateMovingModelTransform(m_currentTime);

  // 优化：仅在检测帧或距离变化大时才更新颜色
  if (shouldDetect && result.distance < std::numeric_limits<double>::max()) {
    // 根据距离动态改变运动模型颜色 (远=绿, 近=红)
    double ratio = std::min(result.distance / (m_spinThreshold->value() * 5.0), 1.0);
    m_movingActor->GetProperty()->SetColor(1.0 - ratio, ratio, 0.2);
  }

  m_renderWindow->Render();

  // ---- 6. 碰撞判定 ----
  if (shouldDetect && result.collided) {
    showCollisionAlert(result);
  }
}

// =============================================================================
// 变换 & 插值
// =============================================================================

void MainWindow::updateMovingModelTransform(double t)
{
  if (!m_movingActor)
    return;

  double pos[3] = {0, 0, 0};
  interpolatePath(t, pos);

  auto transform = vtkSmartPointer<vtkTransform>::New();
  transform->Translate(pos[0], pos[1], pos[2]);
  m_movingActor->SetUserTransform(transform);
}

void MainWindow::interpolatePath(double t, double outPos[3])
{
  if (m_path.empty()) {
    outPos[0] = outPos[1] = outPos[2] = 0.0;
    return;
  }

  // 夹到 [0, 1]
  t = std::max(0.0, std::min(1.0, t));

  // 找到 t 所在的区间
  if (t <= m_path.front().time) {
    outPos[0] = m_path.front().position[0];
    outPos[1] = m_path.front().position[1];
    outPos[2] = m_path.front().position[2];
    return;
  }
  if (t >= m_path.back().time) {
    outPos[0] = m_path.back().position[0];
    outPos[1] = m_path.back().position[1];
    outPos[2] = m_path.back().position[2];
    return;
  }

  for (size_t i = 0; i + 1 < m_path.size(); ++i) {
    if (t >= m_path[i].time && t <= m_path[i + 1].time) {
      double dt    = m_path[i + 1].time - m_path[i].time;
      double alpha = (dt > 1e-10) ? ((t - m_path[i].time) / dt) : 0.0;

      outPos[0] =
          m_path[i].position[0] + alpha * (m_path[i + 1].position[0] - m_path[i].position[0]);
      outPos[1] =
          m_path[i].position[1] + alpha * (m_path[i + 1].position[1] - m_path[i].position[1]);
      outPos[2] =
          m_path[i].position[2] + alpha * (m_path[i + 1].position[2] - m_path[i].position[2]);
      return;
    }
  }

  outPos[0] = m_path.back().position[0];
  outPos[1] = m_path.back().position[1];
  outPos[2] = m_path.back().position[2];
}

// =============================================================================
// 碰撞告警
// =============================================================================

void MainWindow::showCollisionAlert(const CollisionResult& result)
{
  // 立即停止模拟
  m_simulationTimer->stop();
  m_isRunning = false;

  // 将碰撞模型标为红色
  m_movingActor->GetProperty()->SetColor(1.0, 0.0, 0.0);
  m_staticActor->GetProperty()->SetColor(1.0, 0.2, 0.2);
  m_staticActor->GetProperty()->SetOpacity(0.8);
  m_renderWindow->Render();

  m_btnStart->setEnabled(true);
  m_btnPause->setEnabled(false);
  m_btnLoadStatic->setEnabled(true);
  m_btnLoadMoving->setEnabled(true);

  m_labelStatus->setText("状态: ⚠️ 碰撞检测到！");
  m_labelStatus->setStyleSheet("color: red; font-weight: bold; font-size: 14px;");

  logMessage(QString("[碰撞] ⚠️ 发生碰撞！距离: %1 mm, 碰撞点: (%2, %3, %4), 耗时: %5 ms [%6]")
                 .arg(result.distance, 0, 'f', 4)
                 .arg(result.contactPoint[0], 0, 'f', 2)
                 .arg(result.contactPoint[1], 0, 'f', 2)
                 .arg(result.contactPoint[2], 0, 'f', 2)
                 .arg(result.computeTimeMs, 0, 'f', 2)
                 .arg(QString::fromStdString(result.backendName)));

  // 弹窗提示
  QMessageBox::warning(this, "⚠️ 碰撞检测",
                       QString("检测到碰撞！\n\n"
                               "📏 最近距离: %1 mm\n"
                               "📍 碰撞点: (%2, %3, %4)\n"
                               "⏱ 检测耗时: %5 ms\n"
                               "🖥 计算后端: %6\n\n"
                               "模拟已自动停止。")
                           .arg(result.distance, 0, 'f', 4)
                           .arg(result.contactPoint[0], 0, 'f', 2)
                           .arg(result.contactPoint[1], 0, 'f', 2)
                           .arg(result.contactPoint[2], 0, 'f', 2)
                           .arg(result.computeTimeMs, 0, 'f', 2)
                           .arg(QString::fromStdString(result.backendName)));
}

// =============================================================================
// 日志
// =============================================================================

void MainWindow::logMessage(const QString& msg)
{
  QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
  QString formatted = QString("[%1] %2").arg(timestamp, msg);
  m_logView->append(formatted);

  // 滚动到底部
  auto cursor = m_logView->textCursor();
  cursor.movePosition(QTextCursor::End);
  m_logView->setTextCursor(cursor);

  statusBar()->showMessage(msg, 3000);
  std::cout << formatted.toStdString() << std::endl;
}
