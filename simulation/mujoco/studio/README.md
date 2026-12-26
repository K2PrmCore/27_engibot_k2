# K2 赛场灯光预览

在本机 Ubuntu-22.04 的仓库根目录执行。沿用当前工作树已安装的 ROS 2 Humble、整车描述和 2027 赛场。脚本默认使用 `~/myk/mujoco/mujoco-4.1.0` 下的官方工具。

```bash
# 打开 Studio，查看静态模型
bash simulation/mujoco/studio/preview.sh

# 关闭 Studio 后，可单独生成三张 1440 × 810 的 Filament 图片
bash simulation/mujoco/studio/preview.sh render
```

输出在 `build/studio/`。相机 `k2`、`front`、`arena` 分别对应车后斜视、车前斜视和全场，图片与相机同名。生成的 `rmuc_2027.xml` 引用当前工作树的安装资源及同目录的 STL 分块，不能单独复制到别处。

## 预览范围

- `export_preview.py` 读取已安装的整车 Xacro、`scene.xml` 出生点和 `visual.xml` 网格。用固定的零位连杆树展示 K2，轮胎接地高度沿用 `src/robot_model.cpp` 的计算方法。这里没有运动关节、碰撞代理、控制器或 ROS 状态订阅。驾驶仍用原来的 Viewer。
- `preview.xml` 是场景模板。全场使用环境光和顶光，中场及两侧基地有独立照明，出生点另加暖色主光和冷色轮廓光。材质与光强是为了看清结构选的初值，未按实物标定。调整模板后重跑命令即可。
- 参考 [MuJoCo 4.1.0 渲染文档](https://mujoco.readthedocs.io/en/4.1.0/programming/rendering.html) 中的物理材质、环境光和阴影配置。

## 本机兼容性

WSLg 的 D3D12 驱动运行官方示例时也会报 `GLXBadFBConfig`。脚本仅为子进程设置 `LIBGL_ALWAYS_SOFTWARE=1` 和 `MESA_GL_VERSION_OVERRIDE=4.6`，使用 llvmpipe。单独强制显卡路径报告 4.6 曾导致渲染进程崩溃，不要把覆盖参数写入全局环境。

本机 WSL 共 7.7 GiB 内存。完整赛场在 Studio 窗口打开后实测占用约 6.7 GiB，离线单图约 4 GiB。请分开运行 Studio、离线出图和原版 Viewer。用软件渲染评估材质和灯光时，帧率不能代表显卡的实时性能。
