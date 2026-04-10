cmake_minimum_required(VERSION 3.18)
project(VtkmKokkosExample LANGUAGES CXX CUDA)

# =============================================================================
# C++标准设置
# =============================================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =============================================================================
# 构建类型 - 默认 RelWithDebInfo
# =============================================================================
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

# =============================================================================
# Qt自动化工具
# =============================================================================
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# =============================================================================
# 依赖库路径配置
# =============================================================================
set(VTK_INSTALL_ROOT "D:/devlib/VTK/vtkInstall931-rd" CACHE PATH "VTK install prefix (RelWithDebInfo)")
set(VTKM_INSTALL_ROOT "D:/ZK_Workspace/Git/VTK-M/vtkm-install" CACHE PATH "VTK-m install prefix")
set(KOKKOS_INSTALL_ROOT "D:/ZK_Workspace/Git/VTK-M/kokkos-install" CACHE PATH "Kokkos install prefix")

if(VTK_INSTALL_ROOT)
    list(APPEND CMAKE_PREFIX_PATH "${VTK_INSTALL_ROOT}")
endif()
if(VTKM_INSTALL_ROOT)
    list(APPEND CMAKE_PREFIX_PATH "${VTKM_INSTALL_ROOT}")
endif()
if(KOKKOS_INSTALL_ROOT)
    list(APPEND CMAKE_PREFIX_PATH "${KOKKOS_INSTALL_ROOT}")
endif()

message(STATUS "CMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH}")

# =============================================================================
# CUDA 设置
# =============================================================================
# 让 CUDA 代码也使用 C++17
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

# CUDA 运行时库设置（使用动态库避免 LIBCMT 冲突）
set(CMAKE_CUDA_RUNTIME_LIBRARY Shared)

# 设置 CUDA 架构 (根据你的GPU调整，常见: 75=Turing, 86=Ampere, 89=Ada)
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 61 CACHE STRING "CUDA architectures")
endif()

# =============================================================================
# 查找依赖包
# =============================================================================

# VTK-M (带 CUDA 后端)
find_package(VTKm REQUIRED)
message(STATUS "Found VTK-m: ${VTKm_DIR}")

# VTK 9.3.1 RelWithDebInfo
find_package(VTK REQUIRED COMPONENTS 
    CommonCore
    CommonDataModel
    CommonTransforms
    FiltersCore
    FiltersGeneral
    FiltersSources
    IOGeometry
    IOPLY
    RenderingCore
    RenderingOpenGL2
    RenderingAnnotation
    InteractionStyle
    GUISupportQt
)
message(STATUS "Found VTK: ${VTK_DIR}")

# Qt5
find_package(Qt5 REQUIRED COMPONENTS Core Widgets Gui)
message(STATUS "Found Qt5: ${Qt5_DIR}")

# =============================================================================
# 包含目录
# =============================================================================
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rd)

# =============================================================================
# 源文件
# =============================================================================
set(SOURCES
    src/main.cpp
    src/MainWindow.cpp
)

# CUDA源文件 - 包含VTK-m实现，必须用CUDA编译器编译
set(CUDA_SOURCES
    src/CollisionDetectorImpl.cu
)

set(HEADERS
    include/MainWindow.h
    include/ICollisionDetector.h
    include/VTKMCollisionDetector.h
)

# =============================================================================
# 创建可执行文件
# =============================================================================
add_executable(VtkmKokkosExample ${SOURCES} ${CUDA_SOURCES} ${HEADERS})

# 让 CUDA 文件可以包含 VTK-m 头文件
set_source_files_properties(${CUDA_SOURCES} PROPERTIES
    LANGUAGE CUDA
)

# CUDA 编译设置
# 注意：禁用 separable compilation 以避免设备链接问题
set_target_properties(VtkmKokkosExample PROPERTIES
    CUDA_SEPARABLE_COMPILATION OFF
    CUDA_RUNTIME_LIBRARY Shared
)

# CUDA 编译选项
target_compile_options(VtkmKokkosExample PRIVATE
    # CUDA 文件: UTF-8 通过 -Xcompiler 传递给 MSVC
    $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/MD>
    $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/utf-8>
    # C++ 文件: 直接使用 MSVC 标志
    $<$<COMPILE_LANGUAGE:CXX>:/utf-8>
)

# =============================================================================
# 链接库
# =============================================================================
target_link_libraries(VtkmKokkosExample PRIVATE 
    # CUDA Runtime (separable compilation 需要)
    CUDA::cudart
    
    # VTK-M
    vtkm::cont 
    vtkm::worklet
    vtkm::filter
    
    # VTK
    VTK::CommonCore
    VTK::CommonDataModel
    VTK::CommonTransforms
    VTK::FiltersCore
    VTK::FiltersGeneral
    VTK::FiltersSources
    VTK::IOGeometry
    VTK::IOPLY
    VTK::RenderingCore
    VTK::RenderingOpenGL2
    VTK::RenderingAnnotation
    VTK::InteractionStyle
    VTK::GUISupportQt
    
    # Qt5
    Qt5::Core
    Qt5::Widgets
    Qt5::Gui
)

# =============================================================================
# VTK自动初始化模块
# =============================================================================
vtk_module_autoinit(
    TARGETS VtkmKokkosExample
    MODULES 
        VTK::CommonCore
        VTK::RenderingCore
        VTK::RenderingOpenGL2
        VTK::InteractionStyle
        VTK::GUISupportQt
)

# =============================================================================
# Windows平台Qt部署
# =============================================================================
if(WIN32)
    get_target_property(QMAKE_EXECUTABLE Qt5::qmake IMPORTED_LOCATION)
    get_filename_component(QT_BIN_DIR "${QMAKE_EXECUTABLE}" DIRECTORY)
    
    find_program(WINDEPLOYQT_EXECUTABLE windeployqt HINTS "${QT_BIN_DIR}")
    
    if(WINDEPLOYQT_EXECUTABLE)
        add_custom_command(TARGET VtkmKokkosExample POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E env PATH="${QT_BIN_DIR}" "${WINDEPLOYQT_EXECUTABLE}"
                --no-compiler-runtime
                --no-translations
                "$<TARGET_FILE:VtkmKokkosExample>"
            COMMENT "Deploying Qt dependencies..."
        )
    else()
        message(WARNING "windeployqt not found. Qt plugins may not be deployed automatically.")
    endif()
endif()

# =============================================================================
# 输出配置信息
# =============================================================================
message(STATUS "")
message(STATUS "========================================")
message(STATUS "VTK-M Collision Detection Demo")
message(STATUS "========================================")
message(STATUS "Build type:      ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard:    ${CMAKE_CXX_STANDARD}")
message(STATUS "CUDA archs:      ${CMAKE_CUDA_ARCHITECTURES}")
message(STATUS "VTK-m:           ${VTKm_DIR}")
message(STATUS "VTK:             ${VTK_DIR}")
message(STATUS "Qt5:             ${Qt5_DIR}")
message(STATUS "========================================")
