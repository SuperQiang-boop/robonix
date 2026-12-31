# cad_teb

[中文启动指南](README.zh-CN.md)覆盖设备检查、定位、实机启动、停车和日志排查。

Unitree G1 接入 CAD + TEB 导航的开发目录。外部 launch、控制逻辑、回放测试和现场诊断脚本放在这里；现场证据仍保存在 `../logs/`，不从这里加载程序。

G1 在定位模式下按地图和版本恢复手工标注。5l_lab 的区域保存在示例目录下的 `rbnx-build/data/scene/5l_lab/cad_annotations/5l_lab.json`。首次切换前备份旧的 `scene_annotations/.live.json`，旧会话标注不会自动迁移。动态物体仍依赖当前感知。

区域未指定终点朝向时，Scene 在定位有效时优先沿接近区域中心的方向停车。机器人中心已在区域内时优先保持当前朝向。候选位姿仍需通过整机轮廓检查，显式指定的朝向（含 0°）优先。

## CAD 融合延迟

完整启动时，`scripts/sensors.sh` 将 `cad_fusion.py` 放入 RK3588 容器的临时目录，在推理期间预处理下一帧融合点云。保留单帧待处理队列、原始时间戳、14,300 点采样和扫描保护。复用已启动的感知不会加载此改动。

在本次启动目录的 `restart-cad.log` 中搜索 `CAD latency ms`。关注发布时帧龄 `scan_p95` 和达到 380 毫秒的帧数 `late_380ms`。笔记本接收还包含传输与调度时间，实际暂停次数以 `rbnx-boot/logs/cad_teb.log` 的 `zero=late scan` 为准。

## RViz2 静态膨胀区

统一预览和实机脚本通过 `scripts/rviz.sh` 在同一个 RViz2 窗口显示地图和膨胀区。更新配置后先关闭旧 RViz2 和独立预览窗口，再完整重启，避免复用旧图层和板端参数。勾选 `Static inflation | orange` 可显示或隐藏橙色区域，调节 Alpha 可改变透明度。笔记本根据 `/map_2d` 和规划器的 `Grid` 计算额外禁行的空闲格，通过 `/cad_teb/static_inflation` 发布。黑色占用格和未知区仍由原地图显示。橙色不代表实时检测到物体。

实机因扫描净距触发停车时，`Clearance stop | red` 在触发射线上显示红点和距离 15 秒。话题是 `/cad_teb/scan_stop`，距离从扫描原点量起，事件位置以扫描时间为准。无效扫描没有可靠位置时只报错。

`scripts/rk-preview.sh` 为改名后的 `teb_check` 显式设置参数。局部避障距离 0.50 米，代价膨胀距离 0.80 米，前视 8 个路径点，自主模式前进上限 0.50 m/s，预览模式 0.25 m/s。板端日志中的 raw_vx 和 raw_wz 是 TEB 原始输出，底盘下发值见笔记本 cad_teb.log。

## 当前内容

- `control/steering.py`：从 `../logs/free-USk3tC/pivot-control.py` 抽出的转向/前进/到点逻辑，不依赖 ROS 和 Unitree SDK。
- `control/trial.py`：从 `../logs/free-USk3tC/pivot-control.py` 抽出的 HOLD、准入、超时、限速和停止状态机，同样不依赖 ROS 和 SDK。
- `controller.py`：试验控制器，把上面的状态机接回 ROS 话题和 Unitree SDK，并固化了退出顺序。
- `tests/test_steering.py`：由 `../logs/free-USk3tC/test-pivot.py` 移植的回放用例。
- `tests/test_trial.py`：HOLD 空测、目标/路径对准、启动、松手、超时、6 秒时限、扫描/置信度、退出等回放用例。
- `tools/exit_probe.py`：在 RK3588 上只读复现运控进程退出异常的探针（只初始化，不发运动指令）。
- `tools/fake_g1_publisher.py`：本机桩 SDK 冒烟用的假话题发布者（不连接机器人）。

## 运行回放测试

使用带 NumPy、SciPy、Pillow、PyYAML 的 Python，依赖清单见 [requirements-grid.txt](requirements-grid.txt)。笔记本的 /usr/bin/python3 和 RK3588 导航镜像已具备这些依赖。单元测试不连接 ROS 或 SDK。

```bash
cd examples/robot-unitree-g1/cad_teb
/usr/bin/python3 -m unittest discover -s tests -v
```

## 离线验证地图和 A\* 路径

在 cad_teb 目录执行。以下坐标是固定回放样本，程序不会发布 ROS 消息。输出为格心折线，不能直接下发给实机。

```bash
/usr/bin/python3 grid_plan.py ../pcb_map/grids_2d/5l_lab/map.yaml --radius 0.33 --start -6 2.3 --goal -6 -2
```

仅支持无旋转、未反色的 trinary 灰度地图。未知格、地图外及膨胀区域禁止通行，八邻域搜索禁止穿过障碍角点。0.33 m 是当前试验半径，另计半个像素对角线。尚需测量整机转身包络和实际停车距离。实机版把 A* 路径交给 TEB，并逐段检查静态净距。

## 运行退出探针（RK3588，只读）

在 RK3588 的 nav 镜像中需要先 source ROS 环境，否则 `cyclonedds` 导入会报未定义符号。探针只调用 `ChannelFactoryInitialize` 和 `LocoClient.Init`，`--read-state` 也只用 `GetFsmId` 读取状态，不发送运动指令。

```bash
# 把 cad_teb/tools/exit_probe.py 复制到 RK3588 的 /tmp/cad_teb_exit_probe.py 后：
for i in $(seq 1 10); do
  docker run --rm -i --network host --entrypoint bash g1-nav-integrated:20261104 \
    -c 'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=87; python3 -u - --mode both --seconds 0.3 --cleanup none' \
    < /tmp/cad_teb_exit_probe.py
  echo "rc=$?"
done
```

`--mode` 可选 `ros`、`sdk`、`both`；`--cleanup` 可选 `none`、`close`、`os-exit`。

## 只读检查与试验控制器（RK3588）

只在没有其他 SDK 写入者和导航 `controller` 运行时使用，需要现场值守和独立急停。它沿用现场试验的话题（`/lab_trial/cmd_vel_pause`、`/goal_pose`、`/global_planner/path`、`/lab_preview/cmd_vel`、`/cad_scan_fusion`、`/baselink2map`、`/localization_3d_confidence`、`/lab_trial/status` 和 `/teb_polar_node/cancel_planning`），不是正式版的 `cmd_vel_relay` 链路。

```bash
# 在已 source ROS、能 import rclpy 和 unitree_sdk2py 的导航容器内：
cd <包含 cad_teb 目录的位置>
python3 -m cad_teb.controller --interface enP4p65s0 --max-seconds 3
```

上述命令仅查询 SDK 模式，不处理 HOLD 或目标，也不发送任何速度。真实行走需显式传入 `--enable-motion` 和 `--map` 指向与定位 PCD 配套的 YAML。启动前核对地图版本、唯一 SDK 写入者、场地和模式。试验期间应保留独立急停。当前控制器尚不能确认机体已经静止。

在接收路径和每次执行时，控制器检查当前位置到目标的整段静态栅格。零速调用失败、SDK 发送故障、取消被拒或 1 秒未确认都会锁定本次进程。收到取消回执前忽略新任务。故障时使用现场独立急停，解除故障并确认实机停止后再重新启动。

默认 `--exit-mode clean`：停止动作、等待 TEB 取消、销毁节点、关闭 SDK channel 后正常退出。现场如仍出现退出段错误，可改用 `--exit-mode os-exit`。当前原版 `robot_nav.sh start` 的 TEB 只发布 `/teb_polar_node/cmd_vel`，没有 `/lab_preview/cmd_vel`；在确认试验链路的发布者和重映射之前，preflight 会拒绝启动。

## 客户端实机语义导航

仅在隔离的可信机器人网络内运行。ROS 2 域 87 的发布者计数不验证身份，其他参与者仍有可能向底盘发送速度。仓库仅提供二维栅格，RK3588 需要另行部署匹配的 5l_lab.pcd 和导航镜像。启动前请核对 scripts/sensors.sh 和 scripts/camera.sh 中的设备地址、路径及相机序列号。

在 G1 示例根目录执行 `bash cad_teb/scripts/manual.sh --auto`。确认机器人站稳、路线和双臂周围已清空、现场有人持独立急停后输入 `AUTO`。用 RViz2 重新对齐定位。仅在已运行匹配的 `board.sh auto` 和感知时使用 `--reuse-sensors`。

客户端发出明确导航请求后直接执行，无需 HOLD。先验证空旷短路径。RViz2 点目标不驱动真机。红色 STOP 锁定底盘，恢复待命不会续跑旧任务。软件停车依赖进程和网络，不能替代独立急停，也不控制机械臂。手动移动会中断导航。不要同时运行旧控制器。

- 仅支持 5l_lab。优先解析静态地标，再查询当前 Scene。支持 Scene 物体和标注区域。沿 A* 路径选取前方可直达的点转向，逐段检查静态净距，并按下发速度检查未来 1 秒的短程轨迹。原地转向期间保持同一前视点，仍检查实测轨迹、转向位移和扫描净距。转向对准或行进中偏离旧路径超过 0.35 米时，先输出零速，等 0.25 秒后的新定位重新计算 A*，收到新路径发布后的两帧 TEB 输出才允许继续。重规划失败则停车。扫描最小距离须大于 0.50 米。实机导航不设总时限，入区后保持零速度，连续确认 0.5 秒才报告到达。只读预览保留 10 秒超时。
- 扫描延迟达到 380 毫秒且小于 600 毫秒时，导航启动前后的两次检查各最多等 250 毫秒，最近合格扫描仍须在 300 毫秒内。行进中收到延迟帧立即归零，距上次合格扫描最多等待 500 毫秒。扫描断流仍为 300 毫秒，近障或无效扫描直接取消。
- 自主导航合成线速度上限 0.50 m/s，横移上限 0.30 m/s，行进转向上限 0.50 rad/s，原地转向上限 0.60 rad/s。距目标 0.80 米内逐步降低行进上限，最后 0.40 米沿用原限速。原地转向接近对准时减速。手动直控仍为 0.25 m/s、0.15 m/s 和 0.30 rad/s。TEB 指令有效期为 1 秒，板端按接收时间计时，笔记本还会计入传输延迟。过期归零。扫描、定位、通信、STOP 和 SDK 看门狗独立生效。行进时朝向与前视方向偏差超过 15° 先原地转向，回到 8° 内等待定位和 TEB 更新再前进。笔记本 cad_teb.log 按模式变化和运动期间每 0.5 秒记录下发指令与底盘里程计速度，顺序为 vx、vy、wz。零速原因变化时记录扫描延迟和可用的指令年龄。普通点目标的位置和朝向误差分别在 0.20 米、0.25 弧度内保持 0.5 秒，且 TEB 停止得到确认，才能报告已到达。终点转向期间在 0.25 米内保持朝向参考，避免踏步反复切换。
- Scene 区域通过 /cad_teb/region 发送与目标同时间戳的边界。机器人中心进入多边形时立即输出零速，不要求走到中心或对齐建议朝向。连续 0.5 秒在区域内、定位样本间隔不超过 0.30 秒才确认到达，越界时重新计时并等待重规划。语义导航仍复核入区。TEB 内部位置容差为 0.08 米，避免在区域外提前结束。
- 最后一段距落点不超过 0.40 米，越过方向不超过 30° 时，先停稳再重新规划，每个任务最多修正两次。板端日志记录实际航向、目标方向、角度误差（度）、直线距离和剩余路径长度（米）。
- 板端日志按任务输出速度频率、最大间隔和优化耗时。TEB 原有耗时日志每 10 秒最多一次，零样本表示未采到数据。
- 不带 `--auto` 时，手动运控模式下的语义导航仍只做规划预览。板端感知约半小时到期，需要重新启动和核对定位。

## 笔记本无线接入 5l_lab（仅规划）

保留 G1、RK3588、Jetson NX 和机载交换机的千兆有线连接。笔记本和 NX 加入同一可互访 Wi-Fi。在 G1 示例根目录执行

```bash
bash start.sh --cad-teb --wifi --no-motion
```

默认经 NX 的无线地址 192.168.101.148 跳转到 RK3588 的有线地址 192.168.123.200。NX 地址变化时设置 `NX_WIFI_IP`。如果要直连 RK 无线网卡，显式设置 `RK_WIFI_IP`。SSH 对照有线地址 192.168.123.200 和 192.168.123.164 已验证的主机密钥。启动前退出旧有线 RViz2，避免它继续使用有线 DDS 配置。

- Jetson 和 RK 在有线网交换原始数据。Jetson 经 SSH 直传 JPEG 彩色图、无损 PNG 深度图，按接收回执丢弃来不及传的帧。RK 单独传输地图、抽样实时点云、定位、TF、融合扫描和规划结果。无线预览暂未传输原始融合点云。
- 笔记本 ROS 2 域 87 使用回环接口。RViz2 的初始位姿和预览目标可以传回 RK。没有速度转发。不要在实机运控进程仍在运行时复用板端。
- 在 RViz2 核对定位后，查看 [Scene](http://127.0.0.1:50107)。另开终端执行 `bash cad_teb/scripts/check.sh wifi`，提交并取消测试目标。通过拒绝检查只表示不可通行起点得到了正确处理。
- 板端预览没有固定时限。只有两个板端的感知和无运动规划都仍在运行时才可加 `--reuse-sensors`。板端重启后需重新定位。温度和 NVMe 状态见 `logs/unified-*/restart-nodes.log`，无线日志见同目录的 `wifi.log`。

## 通过 Robonix 统一启动 5l_lab 无运动预览

在已配置 SSH、ROS 2 Humble、Fast DDS 和本地 Scene 镜像的笔记本上运行。先确认 G1 的原部署已退出，板卡上没有旧预览。原入口不带参数时沿用旧部署，可能启用动作。

```bash
cd examples/robot-unitree-g1
bash start.sh --cad-teb
```

1. Jetson 以 640×480、15 FPS 启动 D435i，RK3588 加载点云、雷达、定位和 CAD，发布栅格并运行 A* 和 TEB。相机没接上时，定位仍可先启动。RViz2 打开后，用 2D Pose Estimate 对齐实际位置和朝向。
2. 等待地图、融合扫描、RGB-D、相机 TF 和连续 5 个至少 0.90 的定位置信度样本，最长 10 分钟。通过后生成本地 `.g1-boot-cad-teb.yaml` 并运行 `rbnx boot`。相机安装姿态沿用 CAD 的候选深度外参，仍需用实测目标验证 Scene 的投影。原 URDF 和原部署清单不改写。
3. 另开终端运行 `rbnx inspect --server 127.0.0.1:50051`，查看地图、导航、Scene、相机与机器人模型。技能由 Executor 按需激活。运行 `bash cad_teb/scripts/check.sh unified` 会激活地标技能，提交坐标和“去栅格测试点”，查询并取消可达任务。起点不可通行时两条链路应给出一致拒绝原因。此模式仅用 5l_lab 测试地标，允许未核验点。其他地图的地标不能直接复用。
4. RViz2 中点击目标只预览。没有底盘、机械臂、SDK 速度转发或 Nav2。用 Ctrl+C 退出本地启动，请另行确认板端已退出。板端感知和规划都还在时，可用 `bash start.sh --cad-teb --reuse-sensors` 仅重启笔记本。日志在 `logs/unified-*/` 和 `rbnx-boot/logs/`。

## 独立 Atlas 联合预览（调试用）

此配置仅用于 5l_lab 无运动验证。它启动独立 Atlas、地图与导航服务和现有语义地标技能，不加载原部署的 Nav2、RTAB-Map、底盘、Pilot 或 Scene 视觉推理。原有 `robonix_manifest.yaml` 保持不变。地图点云仍在 `/map`，栅格由 RK3588 在 `/map_2d` 发布，两者通过 Atlas 区分。地图服务把 `/baselink2map` 中的 base_link 位姿转为 PoseWithCovarianceStamped，未将它冒充 base_footprint。

### 环境与启动顺序

在本目录执行。笔记本要求 ROS 2 Humble、系统 Python、robonix-api 的运行依赖、rbnx、robonix-atlas、colcon、仓库源码、已构建的 semantic_navigation 包，以及匹配有线网卡的 Fast DDS 配置。RK_HOST 默认 orangepi@192.168.123.200，NX_HOST 默认 unitree@192.168.123.164。设备镜像、摄像头序列号、网卡、PCD 位置和硬盘容量检查针对当前设备。更换设备时先检查 [sensors.sh](scripts/sensors.sh)。进程间使用 ROS 域 87，Atlas 仅监听 127.0.0.1:50187。

1. 首次运行用 `bash scripts/build.sh` 生成 Python 和 ROS 接口。已有 ABI 匹配的构建产物时可跳过。更改 IDL 后重新构建，旧 ARM64 缓存 `rbnx-build/rk/idl.tar` 不可继续使用。
2. 确认没有其他雷达、相机、控制器或同域预览实例。运行 `bash scripts/sensors.sh`，保持终端开启。它分阶段启动相机、雷达、定位、融合和 CAD，需手动结束。日志在上层 logs/sensors-\*。仅退出本机 SSH 不保证远端立即停止。
3. 在 g1_p0_retry 启动后，另一个终端运行 `bash scripts/board.sh live`。它在临时容器内准备接口、发布地图并启动 A\* 和 TEB。首次无 ARM64 缓存时需要编译。不要同时运行旧栅格发布脚本。
4. 另开终端运行 `bash scripts/rviz.sh`，通过 2D Pose Estimate 按实际机头位置和方向初始化，核对静态墙面与实时扫描。此视图无运控按钮。确认定位及 CAD 正常后，再用新终端运行 `bash scripts/launch.sh live`。它通过 Driver 初始化并激活 mapping、cad_teb 和 semantic_navigation。
5. 看到 ACTIVE 后在 RViz2 使用 2D Goal Pose。目标经 `/cad_teb/goal_pose` 送给笔记本，经过 Atlas 发现的导航服务再到 RK3588。绿色路径来自 `/teb_check/path`，紫色轨迹来自 `/teb_check/poses`。拒绝原因见 RViz2 启动终端和板端日志。拒绝后不要将残留轨迹视为新路径。
6. `bash scripts/check.sh live` 通过 Atlas 读取地图、位姿和生命周期，提交固定测试点，并查询和取消任务。随后通过 MCP 调用“去栅格测试点”。仅对独立预览实例使用此脚本。测试地标的 verified=false，预览启动配置只为此项测试允许未核验地标。正式执行前必须重新测量并恢复 verified 校验。
7. 关闭时先退出 RViz2 与笔记本启动脚本，确认预览任务已取消。板端在本轮临时容器退出后释放。启动脚本只管理本次拥有的进程。再次运行前核查容器和话题，防止重复启动。

### 验收边界

- 实时域验证接入、定位有效性、起点与终点合法性。规划使用 0.33 m 试验半径，拒绝不可通行栅格。坐标任务的 RUNNING 仅表示正在预览。预览输出超时为 1 秒，持续预览 5 秒并确认停止规划才返回成功。预览不证明已到达。
- 可达样本在独立域 89 验证。已有 RK3588 容器及接口时，分别运行 `bash scripts/board.sh fixture`、`bash scripts/launch.sh fixture` 和 `bash scripts/check.sh fixture`。该域使用独立 Atlas 127.0.0.1:50189、真实地图文件、合成位姿和扫描，预期坐标任务得到 88 个路径点、TEB 速度、取消后 CANCELED。语义地标任务返回独立任务 ID，支持状态查询与取消。
- 仅接入保存的语义地标。Scene 物体查询、相机彩色对齐、完整 TF 标定、地图切换、导航暂停恢复和行走不在此预览内。未提供 SDK 输出，禁止把 `/teb_check/cmd_vel` 接到底盘。旧 HOLD 试验入口与本配置互斥。

从本目录单独复测 Scene 地图绑定时，先执行 `source scripts/env.sh`，再运行以下命令。此检查不加载视觉模型。

```bash
PYTHONPATH="$ROBONIX_SOURCE_PATH/system/scene:$PYTHONPATH" /usr/bin/python3 check_scene.py
```
