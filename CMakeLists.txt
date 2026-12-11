# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# XiaoKou：把仓库 firmware/components/ 下的 xiaokou_core / xiaokou_hal_esp
# 作为外部组件接入 xiaozhi-esp32（见 docs/03-固件设计.md §1.1）。
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")

# Windows 下本仓库路径较深（含 .agents/worktrees/...）时，组件多、include 路径长，
# project_elf_src 的编译命令行会超过 Win32 CreateProcess 的 32767 字符上限。
# 强制 Ninja 使用响应文件（response file）传输长命令行，保证任意路径可构建。
set(CMAKE_NINJA_FORCE_RESPONSE_FILE ON)

# Add this line to disable the specific warning
add_compile_options(-Wno-missing-field-initializers)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# "Trim" the build. Include the minimal set of components, main, and anything it depends on.
idf_build_set_property(MINIMAL_BUILD ON)

set(PROJECT_VER "2.6.0")
project(xiaozhi)
