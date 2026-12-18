大作业 A1（光线跟踪核心算法改进）协作仓库说明

本仓库基于课程提供的 NRenderer 渲染框架（上游 `nrenderer-comment` 基线 `2db4cda`）整理而成，已包含前期实验的完整组件代码与场景文件，便于小组成员拉取后直接继续开发大作业 A1。

目录与已有组件说明

框架源码位于 `code/`，测试场景与模型位于 `resource/`，原始框架说明见 `Readme.md`。在 `code/components/` 中，除框架自带的 `example`、`ray_cast`、`simple_path_tracing` 外，还包含前期已实现的四个组件：

- `MyTest`：漫反射路径追踪、玻璃与理想金属材质。
- `lab2_lighting`：Gouraud、Phong Shading、Cook-Torrance 与 BVH 加速结构。
- `lab3_ray_tracing`：球体、有限平面与三角形求交，Whitted 反射折射、硬阴影及空间 KD-Tree（渲染入口为 `Lab3BruteForce`、`Lab3KDTree`）。
- `lab4_photon_mapping`：独立批处理目标 `Lab4PhotonMap`，包含漫反射光子追踪、RGB 通道轮盘赌、平衡点 KD 树与密度/点图输出。

另外，`code/render_cli.cpp` 支持命令行批量离线渲染，方便后续自动化对比不同采样或加速算法的效果与耗时。

Windows 环境编译方式

环境要求为 Windows、Visual Studio（含 MSVC C++ 工具集）、CMake 3.18 及以上（支持 Ninja 或 Visual Studio 生成器）与 OpenGL 3.3 以上。如果使用 CMake 4.x，因旧版 Google Test 兼容性需传入 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`。

在 Visual Studio 的 Developer PowerShell / Command Prompt 中（位于仓库根目录）执行以下命令即可完成 Release 构建：

```powershell
cmake -S code -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build -j 8
```

如果不使用 Ninja，也可以直接用 Visual Studio 生成器或用 Visual Studio 打开 `code/` 目录生成 CMake 缓存并编译：

```powershell
cmake -S code -B build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build --config Release -j 8
```

协作开发建议

开发大作业 A1 新算法时，建议在 `code/components/` 下新建独立子目录（例如 `final_a1_raytracing`）并在 `code/components/CMakeLists.txt` 中通过 `add_subdirectory(...)` 注册，避免破坏已有组件接口。插件类继承 `NRenderer::RenderComponent`，注册名使用英文。请勿向仓库提交 `build/`、`.vs/` 或大体积临时渲染输出。
