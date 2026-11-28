# OpenGL 环境

课程综合实验「森林巡检」的构建、操作和验收见 [forest_lab/README.md](forest_lab/README.md)。构建后统一从 `run/ForestPatrol` 运行，日常不生成版本目录或压缩包。下面是早期 OpenGL 环境示例。

本地任务资料统一保存在 `project_materials/`：`outputs/` 存放实验报告、截图和演示视频，`work/` 保留生成脚本、验证记录及转换工具。[按原模板修订的 Word 实验报告](project_materials/outputs/叶信南_2025081001024_计算机图形学实验报告_按原模板修订.docx) 纳入版本管理，其他生成资料与工具缓存不纳入 Git。`outputs/ForestPatrol` 是指向 `run/ForestPatrol` 的目录链接，程序仍只维护一个运行目录。迁移核对记录见 `project_materials/migration-manifest.json`。

本项目使用 MinGW-w64、CMake、GLFW 3.4 和 GLAD（OpenGL 3.3 Core）。

## 编译

由于 MinGW Makefiles 对当前中文路径兼容性不稳定，推荐在 ASCII 路径构建：

```powershell
cmake -S C:\OpenGLDemo -B C:\OpenGLDemo\build -G "MinGW Makefiles"
cmake --build C:\OpenGLDemo\build -j 4
C:\OpenGLDemo\build\opengl_demo.exe
```

运行后会打开窗口，并在终端打印 OpenGL 版本。
