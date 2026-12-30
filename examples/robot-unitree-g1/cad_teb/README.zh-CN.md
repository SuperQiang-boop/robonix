# G1 启动指南 · Robonix + CAD + TEB

在笔记本的 Robonix 仓库根目录执行下面的命令。首次部署或更换传感器后，先跑无运控预览。已经完成部署和标定的机器可以直接看[实机启动](#%E5%AE%9E%E6%9C%BA%E5%90%AF%E5%8A%A8)。

```bash
cd examples/robot-unitree-g1
source /opt/ros/humble/setup.bash
```

## 启动前检查

| 设备      | 所需环境                                                                                                                                                      |
| --------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 笔记本    | ROS 2 Humble、RViz2、Docker、已安装的 Robonix 和 [Unitree SDK2](../README.md#getting-started)。运行 Scene、语义导航、Pilot 和运控。                           |
| RK3588    | 默认 `orangepi@192.168.123.200`。预先部署 CAD + TEB 交付包、`g1-nav-integrated:20261104` 镜像、已创建且停止的 `g1_nav_integrated` 容器和匹配的 `5l_lab.pcd`。 |
| Jetson NX | 默认 `unitree@192.168.123.164`。预先部署 `d435i-webstream:humble` 镜像和相机启动文件，接好 D435i。                                                            |

笔记本接入机器人有线网络。两块板需支持免密 SSH 和 Docker 操作。首次使用先核对 [sensors.sh](scripts/sensors.sh) 中的路径、PCD 校验值和 [camera.sh](scripts/camera.sh) 中的相机序列号。仓库只包含配套的[二维栅格](../pcb_map/grids_2d/5l_lab/map.yaml)。当前仅支持 `5l_lab`。

```bash
command -v rbnx rviz2
ip -br addr
ss -ltn 'sport = :50051'
ssh -o BatchMode=yes orangepi@192.168.123.200 'docker ps -a --format "{{.Names}} {{.Status}}"'
ssh -o BatchMode=yes unitree@192.168.123.164 'docker ps --format "{{.Names}} {{.Status}}"'
```

确认 Atlas 端口 50051 空闲、无旧感知或运控实例。实机脚本校验有线网卡 `enp7s0`，换机时核对 [部署清单](../robonix_manifest.yaml)、[启动脚本](scripts/manual.sh) 和本机 DDS 配置。使用 ROS 域 87，避免同时启动 Point-LIO、Nav2 或其他底盘控制器。

首次部署先按主 README 准备 SDK2，在示例目录执行 `bash build.sh`。CAD 启动流程使用本机缓存的机器人描述，构建后检查以下文件。已完成部署的机器可直接检查。

```bash
test -f rbnx-boot/cache/primitive-robot-description-rbnx/package_manifest.native.yaml
rbnx build --no-update-check -p cad_teb
```

## 无运控预览

```bash
bash start.sh --cad-teb --no-motion
```

等待 RViz2 显示地图和实时扫描。用 **2D Pose Estimate** 从机器人实际位置沿机头方向拖拽，检查红色扫描与墙面是否重合。橙色表示静态膨胀区。不要移动图上位姿来绕过障碍。

脚本等定位、扫描、相机数据和坐标变换就绪后才启动 Robonix。预览成功只表示规划可用。切换到实机前，按下文的停止步骤退出预览。

## 实机启动

**确认 G1 站稳，路线和双臂活动范围已清空，现场有人持独立遥控急停。** 完整启动会加载最新的 CAD 融合代码。保留启动终端，不加 `--reuse-sensors`。

```bash
bash cad_teb/scripts/manual.sh --auto
```

1. 阅读终端提示，确认现场条件后输入 `AUTO`。该模式启用真实底盘、手臂预设和客户端自主导航，无需按 HOLD。
2. 按预览步骤重新定位。确认 RViz2 扫描对齐，独立的红色 **STOP 停车** 面板可见，终端显示 `semantic_navigation`、`cad_teb`、`g1_chassis` 均为 `ACTIVE`。
3. 在客户端确认区域已标注，或确认目标物体与当前 Scene 列表一致。先选空旷短路线，例如现场已标注的“导航到区域一”。只发一次，等待终态。RViz2 点目标不会直接驱动实机。

机器人中心连续在区域内 0.5 秒后确认入区，语义导航再复核定位。普通点目标仍检查距离和朝向。任务失败后先看日志，避免重放旧目标。

自主导航线速度上限为 0.50 m/s，横移上限为 0.30 m/s，原地转向上限为 0.60 rad/s。新限速和融合延迟优化需要在现场验证。仅需手动低速底盘与手臂预设时，使用 `bash cad_teb/scripts/manual.sh` 并输入 `MANUAL`，此时语义导航只预览。

## 停止和重新启动

- `AUTO` 模式先按 **STOP 停车**。STOP 只锁定底盘，依赖进程和网络，不能代替独立急停。恢复待命不会续跑旧任务。
- `MANUAL` 模式没有 STOP 面板。停止发送指令，确认机器人静止。

两种实机模式都要等底盘和双臂静止后，再在启动终端按 Ctrl+C，关闭 RViz2。无运控预览可直接按 Ctrl+C 并关闭 RViz2。

板端测试约 30 分钟后自动结束。退出终端后重新执行启动前检查。若确认遗留的是本次测试容器，且运控已经停止，可单独清理仍在运行的容器。

```bash
ssh orangepi@192.168.123.200 'docker stop g1_p0_retry g1_nav_integrated'
ssh unitree@192.168.123.164 'docker stop g1_p0_depth'
```

## 排查启动和停车问题

另开笔记本终端，进入同一示例目录。按启动时打印的日志目录核对，以下命令默认查看最近一次启动。

```bash
log=$(ls -td logs/unified-* | head -1)
tail -n 20 "$log"/{restart-camera,restart-nodes,restart-cad,board}.log
tail -n 20 rbnx-boot/logs/{scene,semantic_navigation,cad_teb}.log
```

| 现象                            | 优先检查                                                                                                                                                                             |
| ------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Sensor startup failed           | 相机 USB 和序列号、SSH、容器占用、PCD 校验结果。                                                                                                                                     |
| 等待定位                        | RViz2 对齐情况、RGB-D、TF 和定位置信度。                                                                                                                                             |
| late scan 或 fresh scan timeout | 在 `restart-cad.log` 查 `CAD latency ms` 和 `late_380ms`，对照 `cad_teb.log` 的 `scan_delay_ms`。                                                                                    |
| 找不到区域                      | 检查当前地图及本机 `rbnx-build/data/scene/5l_lab/cad_annotations/5l_lab.json`。区域标注不随仓库同步。若 scene.log 提示 annotation API disabled，确认定位和地图版本已就绪后重新启动。 |
| 导航失败                        | 在 `board.log` 查任务 ID、`inside`、`goal_m` 和角度误差。以导航终态判断是否成功。                                                                                                    |

更多参数、回放测试和独立调试步骤见 [CAD + TEB 开发说明](README.md)。
