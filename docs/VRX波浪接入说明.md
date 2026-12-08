# WAM-V 接入 VRX 动态波浪（ROS2 Jazzy + Gazebo Harmonic）

本分支在已跑通的 WAM-V 仿真基础上，接入 OSRF/VRX 官方的 Gerstner 动态波浪。
分两个阶段推进，**当前完成的是第一阶段**。

---

## 两个阶段

| 阶段 | 内容 | 船是否随浪起伏 | 对现有导航/推力的影响 |
|------|------|----------------|------------------------|
| **第一阶段（已完成）** | 只把水面换成 VRX 动态波浪 | 否（船位姿仍固定） | 无。`gravity=0`，无浮力，原样保留 |
| 第二阶段（未做） | 开重力 + `vrx::Surface` 浮力 + `SimpleHydrodynamics` 阻力 | 是 | 需重新配平浮力、可能微调导航参数 |

先做第一阶段是为了不破坏你已经调通的自助导航/航路规划/动态避障——水面动起来，
但船的动力学一个参数都没动。确认显示正常后，再单独加浮力。

---

## 波浪是怎么实现的

VRX 的波浪由三部分组成：

1. **`coast_waves` model** —— 6km×6km 的水面网格（`waterlow.dae`）+ `libWaveVisual.so`
   插件。这个插件用 Gerstner 波顶点着色器（`GerstnerWaves_vs_330.glsl`）实时起伏水面，
   用片元着色器渲染菲涅尔反射/深浅水颜色，贴图是 `wave_normals.dds` 和
   `skybox_lowres.dds`。
2. **`vrx::PublisherPlugin`** —— 每 2 秒向 `/vrx/wavefield/parameters` 广播波参数。
3. **波参数**：`gain`（波高）、`period`（周期）、`direction`（方向）、`steepness`（尖锐度）。

本项目的改动：
- 新增世界文件 `src/usv_gazebo/worlds/ocean_wamv_jazzy_waves.sdf`：
  世界名仍是 `ocean_wamv`（bridge 和推力控制器的话题写死了这个名字），
  `gravity` 仍是 `0 0 0`，只把原来的纯色 `water_plane` 换成 `coast_waves`。
- 新增启动文件 `wamv_jazzy_spawn_waves.launch.py` 和 `wamv_jazzy_waves_sim.launch.py`。
  原来的 `wamv_jazzy_sim.launch.py` **完全没动**，随时可切回平坦水面。
- 波浪资源放在 `src/usv_description/meshes/coast_waves/`（从 VRX 官方 vendored）。

---

## 操作步骤（在 WSL 里执行）

### 第 1 步：确认基础环境已就绪

如果你之前已经按 `sync_wamv_jazzy.sh` 跑通了 WAM-V，这步可跳过。否则先跑：

```bash
bash ~/sync_wamv_jazzy.sh
```

### 第 2 步：运行波浪安装脚本

```bash
cp "/mnt/d/WorkBuddy工作空间/ROS2/scripts/sync_wamv_waves.sh" ~/sync_wamv_waves.sh
bash ~/sync_wamv_waves.sh
```

**这个脚本会做三件事：**
1. 检查 VRX 是否编译过；没有就浅克隆 `osrf/vrx` jazzy 分支并编译（约 20-40 分钟，
   需要 sudo 装 rosdep 依赖）。它会提供 `libWaveVisual.so`、`libPublisherPlugin.so`。
2. 下载 `coast_waves` 的 8 个资源文件（水面网格 13MB + 着色器 + 贴图），带大小校验。
   优先从 Windows 端已下载好的副本拷贝，缺的再从 jsdelivr 补。
3. 同步波浪版 world/launch 并重新编译 `usv_ws`。

跑完末尾应显示 `✅ 波浪接入完成`。如果某个资源显示 `[缺]`，重跑一次脚本即可
（大文件偶发下载失败）。

> **注意**：脚本里 `[0/4]` 的旧逻辑（清理 VRX gui.config）在波浪版里不再执行——
> 因为现在我们需要 VRX 插件。旧的 `sync_wamv_jazzy.sh` 仍保留那段清理，如果你
> 之后再跑它，会把 VRX 的 GUI 配置删掉；这不影响波浪插件本身，只是 GUI 面板
> 可能少一个波浪控制项，重新跑一次波浪脚本即可恢复。

### 第 3 步：关掉旧的 Gazebo / RViz / ros2 终端

### 第 4 步：启动带波浪的完整环境

终端 A（**先 source VRX**，否则 Gazebo 找不到波浪插件）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/vrx_ws/install/setup.bash
source ~/usv_ws/install/setup.bash
ros2 launch usv_bringup wamv_jazzy_waves_sim.launch.py
```

终端 B：

```bash
source /opt/ros/jazzy/setup.bash
source ~/vrx_ws/install/setup.bash
source ~/usv_ws/install/setup.bash
rviz2 -d ~/usv_ws/src/usv_description/rviz/usv_view_wamv_jazzy.rviz
```

Gazebo 里应能看到带起伏波浪的水面，船仍在原位（不随浪摇），导航照常可用。

---

## 调节波浪

编辑 `ocean_wamv_jazzy_waves.sdf` 里 `vrx::PublisherPlugin` 的广播消息，改完重跑
波浪脚本（只需同步+编译那部分）：

- `gain`：波高系数，`0.3` 平静 / `0.5` 中等 / `0.8` 较大
- `period`：周期秒数，`5.0` 左右
- `direction`：浪向（度）
- `steepness`：`0` 正弦波 / 越大浪尖越尖（Gerstner）

---

## 常见问题

**水面没有波浪 / 终端报 `Failed to load system plugin [libWaveVisual.so]`**
→ VRX 没 source 或没编译成功。确认 `source ~/vrx_ws/install/setup.bash` 已执行，
  且 `find ~/vrx_ws/install -name libWaveVisual.so` 有输出。

**水面是纯色平面**
→ `GZ_SIM_RESOURCE_PATH` 没包含 coast_waves 所在目录。波浪版 launch 已自动设置，
  确认用的是 `wamv_jazzy_waves_sim.launch.py` 而不是旧的 `wamv_jazzy_sim.launch.py`。

**船沉下去 / 翻船**
→ 第一阶段不开重力、不加浮力，理论上不会发生。若出现，说明误用了带浮力的世界，
  请确认世界文件里 `gravity` 是 `0 0 0`。

---

## 回退到平坦水面（不影响任何东西）

```bash
source /opt/ros/jazzy/setup.bash
source ~/usv_ws/install/setup.bash
ros2 launch usv_bringup wamv_jazzy_sim.launch.py
```

这是你原来跑通的那套，完全没有改动。
