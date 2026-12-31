# G1 启动指南 · Robonix + CAD + TEB

在笔记本的 Robonix 仓库根目录执行下面的命令。首次部署或更换传感器后，先跑无运控预览。NX 无线部署请使用本节的专用命令。

```bash
cd examples/robot-unitree-g1
source /opt/ros/humble/setup.bash
```

## 推荐用笔记本统一运行 Robonix

笔记本运行 Client、Atlas、Liaison、Pilot、Executor、Soma、Scene、地图服务和语义导航。模型参数在示例目录的 `env.sh` 统一配置，启动器不把这个文件传到 NX。NX 采集相机图像，在机载有线网络上查询 RK 的规划结果并运行底盘保护。RK3588 负责雷达、定位、地图和 CAD + TEB。笔记本通过 SSH 转发导航目标、状态和取消请求，另传感知预览与 STOP 控制信息。动作模式仍需保持 Wi-Fi 在线。

### 只读启动

笔记本和 NX 接同一个 Wi-Fi，NX、RK 和 G1 接机载交换机。默认 NX 无线地址为 `192.168.101.148`，变化时设置 `NX_WIFI_IP`。板端刚启动时运行

```bash
bash start.sh --cad-teb --wifi --laptop --no-motion
```

若相机、定位和规划都还在运行，命令末尾加 `--reuse-sensors`。在 RViz2 里核对 5l_lab 红色扫描与墙面，重启定位后用 2D Pose Estimate 按实际位置、朝向重新对齐。等终端显示 `Robonix + NX ready (read-only)`。已有客户端会被复用，未运行时启动 `~/robonix-client/.venv/bin/robonix-client`。

打开 [Client](http://127.0.0.1:7860/#settings)，机器人主机填 `127.0.0.1`，Atlas 填 `50051`，Liaison 留空。可在 [Scene](http://127.0.0.1:50107) 核对区域名。在客户端输入“只预览到区域一的路线并查询结果”。预期返回规划成功，RViz2 可看预览。只读成功仅验证规划。日志看 `logs/unified-*/` 下的 `laptop.log`、`nx.log`、`semantic.log`，各组件日志在 `rbnx-boot/logs/`。

### 现场切换为实机语义导航

先 Ctrl+C 结束只读会话，保留板端感知。只有核对定位、站稳、清场、线缆安全且有人手持独立遥控急停时才执行以下命令。

```bash
bash start.sh --cad-teb --wifi --laptop --nx-auto --reuse-sensors
```

按终端提示手动输入 `AUTO`，等 STOP 窗口显示“STOP 已连接”。此时客户端的导航请求可能产生真实移动。仅发送一个已核实的目标，保持 STOP 窗口打开，无需按住 HOLD。合成平移、横移、旋转上限分别为 0.50 m/s、0.30 m/s、0.60 rad/s。接近目标时仍会减速。此模式不开放机械臂动作。

实机导航不设总时限。离目标超过 0.40 米时，如果 TEB 输出的平移速度大于零且不超过 0.05 m/s、角速度绝对值低于 0.25 rad/s，且连续 2 秒定位变化不足 2 厘米、航向变化不足 5°，则判定为小速度未起步，按下述规则停车重试。机器人中心进入目标区域后输出零速度，连续 0.5 秒定位都在区域内才报告到达。中途出区会重新规划。请全程观察，长时间没有进展时主动停车。只读预览仍有 10 秒超时。

### 导航重试

客户端只提交一次目标。实机导航服务在同一个 `run_id` 下最多额外重试 3 次。小速度未起步、TEB 无输出或输出过期、任务执行中重新规划找不到路径共用这 3 次机会。查看本轮 `board.log` 中的“停车重新规划”可核对次数和原因。

重试时 NX 收到等待状态后下发零速度。RK 等待至少 0.6 秒，确认旧 TEB 规划已取消，检查最新定位和扫描，再从当前位置规划到原目标。重试耗尽时报告具体原因。初次规划拒绝、转向期间的故障、定位丢失、障碍物触发停车、取消未确认、STOP 和心跳失效均不会自动重试。任务已结束时需要用户重新指定目标。

### 停车与单独重新接通

在 `--wifi --laptop --nx-auto` 下，待命时不发周期心跳。面板目标因无路径、目标越界等明确原因被拒绝，或任务已确认失败、取消，且 NX 已返回待命时，可以直接选择新目标。结果不明时仍会锁定。点 STOP、关闭窗口、SSH 断开或感知中继退出会锁定运控。运动期间单次应答超时 170 ms 或心跳过期 220 ms 时，NX 撤销运动许可并请求停车。SSH 仍连接时，最多等待 3 秒接收迟到的应答并确认 NX 返回待命。恢复后需重新选目标，旧目标不会续跑。3 秒只用于保留会话，实机停稳时间以现场为准。笔记本保留 Atlas、Pilot、Liaison、Scene 和客户端，断网时机载数据及导航可能不可用。锁定期间请勿发目标。客户端在线不代表底盘已接通。

1. 确认实机已经静止，必要时用独立急停。STOP 窗口关闭不代表已经收到实机停车回执。
2. 等无线连接和实时扫描恢复。检查定位、周围空间、线缆和独立急停，确认上一任务已终止。
3. 原终端锁定约 6 秒后会重新提示。此时输入大写 `AUTO` 并回车。无需重启 Robonix。启动器会复查 RK 规划模式、传感器、定位与地图净距，并按需重建 NX 代理。失败时保持锁定。
4. 等新窗口显示“STOP 已连接”，再指定一个新目标。旧任务不会自动续跑。整套退出仍用 Ctrl+C。若 RK 或 NX 重启导致感知容器丢失，退出后去掉 `--reuse-sensors` 完整启动，重新定位。

待命时不再周期性发送心跳，NX 不持有运动许可。发送导航目标时先检查 STOP 通道，只有收到本次请求之后的新应答才允许启动。任务执行期间保留 NX 170 ms 应答期限、220 ms 有效期和窗口响应检查，任务结束后回到待命。故障分析请看本轮日志目录的 `navigation.log`（心跳往返、应答超时、窗口卡顿、手动停止及中继退出）、`wifi.log`（中继）和 `nx*.log`（底盘反馈及停车）。无线完全中断时远端的最后几行可能无法回传。

首次检查时先不发目标，点 STOP 后确认客户端仍可连接，原终端提示重新授权。重新输入 `AUTO`，确认新窗口显示已连接且机器人没有自行移动。

## 兼容方案：NX 运行 Robonix，笔记本运行 Scene

笔记本和 NX 接同一个 Wi-Fi，NX 的 eth0、RK3588 和 G1 接机载交换机。默认通过 NX 的 192.168.101.148 跳转到 RK 的 192.168.123.200。NX 地址改变时先设置 `NX_WIFI_IP`。在示例目录运行以下命令。

```bash
bash start.sh --cad-teb --wifi --nx-core --no-motion
```

1. 等待 RViz2 显示 5l_lab 和实时扫描。每次重启定位后用 2D Pose Estimate 从实际机身位置沿朝向拖动，确认扫描与墙面重合。启动器检查地图、相机 TF 和连续五次定位置信度。
2. 等待 `NX + Scene ready (read-only)`。打开 [Scene](http://127.0.0.1:50107) 查看标注。在第二个终端进入同一目录，运行 `bash cad_teb/scripts/nx-verify.sh`，检查里程计、定位、中文地标和区域目标。此检查只解算坐标，不下发导航或动作。
3. 用 Ctrl+C 停止核心和 Scene。相机、定位、CAD 和规划没有固定运行时限，独立留在板端。复用时追加 `--reuse-sensors`。板端重启后重新加载感知和定位。

### 从笔记本连接 Robonix Client

在笔记本运行客户端，打开[连接设置](http://127.0.0.1:7860/#settings)。机器人主机填 `127.0.0.1`，Atlas 端口填 `50051`，Liaison 端点留空后保存。启动器通过 SSH 将 NX 的 Atlas、Liaison 和 Executor 转发到笔记本回环地址。启动器退出时连接会关闭。

客户端应能显示组件状态和活动计划。Pilot 当前使用离线配置，聊天和语音控制仍需配置模型及相应音频服务。连接成功不代表实机运控已启用。

### 无线低速语义导航（待实机验收）

只读检查通过、现场确认定位与朝向正确、机器人站稳、测试路线清空且有人持独立急停后，结束只读启动，保留感知。在同一目录执行以下命令。

```bash
bash start.sh --cad-teb --wifi --nx-core --nx-auto --reuse-sensors
```

按提示输入 `AUTO`。等待 STOP 窗口显示“STOP 已连接”，在窗口输入经现场核实的 Scene 区域名、物体名称或地标名，点击「开始实机导航」。不需按住 HOLD。输入的名称直接交给 `navigate_landmark`，Pilot 使用离线配置，不做开放式自然语言理解。不要用未经核实的「栅格测试点」做实机试走。平移上限 0.25 m/s，横移上限 0.15 m/s，转向上限 0.30 rad/s，手臂关闭。实机导航不设总时限。离目标超过 0.40 米时，如果 TEB 输出的平移速度大于零且不超过 0.05 m/s、角速度绝对值低于 0.25 rad/s，且连续 2 秒定位变化不足 2 厘米、航向变化不足 5°，则按上文的重试规则处理。

点 STOP 或关闭窗口会中止本轮运控。网络异常时 NX 本地检查心跳，过期即禁止下发，运行中的任务请求零速度和取消。保留 SDK 看门狗。软件停车依赖设备状态，现场须能独立急停。启动器仍在且板端感知存活时，连接恢复后重新建立只读服务。旧目标不重放。恢复实机需再次结束只读启动并显式启动实机模式。板端重启、感知退出或启动中断时，先核实设备和遗留容器状态。

板端日志在两块板的 `~/.local/state/g1/`，每项保留当前文件及 3 个备份，每个最多约 8 MiB。笔记本会话日志在 `logs/unified-*/`，目标状态见 `navigation.log`。停止核心后如需结束机载感知，先确认下列容器属于本次任务。

```bash
source cad_teb/scripts/wifi.sh
ssh -F "$G1_WIFI_SSH" "$RK_HOST" docker stop -t 5 g1_nav_integrated g1_p0_retry
ssh -F "$G1_WIFI_SSH" "$NX_HOST" docker stop -t 5 g1_p0_depth
```

本机已部署。重建前先停止本轮验证，并确认 NX 上有 `d435i-webstream:humble` 和 `~/unitree_sdk2`，笔记本已经生成示例的 Python 和 ROS 接口。运行 `bash cad_teb/scripts/nx-install.sh` 将源码同步到 NX 的 `~/.local/share/robonix-g1/core` 并构建。无需重刷系统。日志位于笔记本 `logs/unified-*/` 及 NX 的 `~/.local/share/robonix-g1/core/src/examples/robot-unitree-g1/rbnx-boot/logs/`。

## 旧版笔记本运行 Robonix，NX 仅执行 SDK

从上面的示例目录执行。笔记本和 NX 接入同一个 Wi-Fi，NX 的 eth0 和 RK 接机载交换机。默认从笔记本连接 NX 的 192.168.101.148，通过 SSH 跳转到 RK 有线地址 192.168.123.200。RK 不需要连接 Wi-Fi。NX 无线地址改变时设置 `NX_WIFI_IP`。仅在需要直连 RK 无线地址时设置 `RK_WIFI_IP`。SSH 要能免密连接，设备密钥按两台板的有线地址校验。确保两端时钟同步，NX 已安装 `~/unitree_sdk2`。首次运行自动编译 NX 程序，改过 SDK 或 C++ 后请在停止状态执行 `bash cad_teb/scripts/nx-build.sh`。

板端相机采集和有线 CAD 仍按 15 FPS 运行。NX 模式下，发往笔记本的 RGB 和深度预览各限到约 2 FPS，动态点云预览约 1 FPS。启动器先读取 50 帧 SDK 状态，关闭只读连接，等 Scene 和语义导航启动后重新检查定位，再建立正式连接。这期间里程计暂时中断是预期行为。

**当前验证限制**　现场曾在显示 ready 约 43 秒后触发心跳超时，手动待命与实机停车尚未验收。ready 仅表示当前连接已收到数据。出现断联时保持只读，排除无线抖动后再复测。

先做无线只读验收。

```bash
bash start.sh --cad-teb --wifi --nx-check --no-motion
```

在 RViz2 等待红色扫描，用 2D Pose Estimate 按真实位置和朝向对齐墙面。启动检查要求连续五次定位置信度达到 0.90。等待终端出现 `NX check ready, odometry received`。确认 Scene、mapping、cad_teb、semantic_navigation 正常，底盘有 /g1_standby/odom 反馈，手臂日志显示 actions=disabled。仅需地图和语义预览时，去掉 --nx-check。

需要手动待命时，在已停止上一轮服务且板端临时容器已退出的情况下执行以下命令。

```bash
bash start.sh --cad-teb --wifi --nx-manual
```

确认定位、站立、清场和独立遥控急停后，按提示输入 `MANUAL`。等待终端出现 `NX manual ready, odometry received`。启动只接通手动短距移动和手臂预设。前后、侧向、转向上限分别为 0.25 m/s、0.15 m/s、0.30 rad/s，单次移动 0.1 至 1 秒。语义导航只做路径预览。请勿直接用无参数的 start.sh 代替上述命令。

若仅重启笔记本服务，确认 RK 定位、CAD、TEB 和 NX 相机都仍在运行后，可追加 `--reuse-sensors`，沿用本轮定位。用 Ctrl+C 结束前台启动，检查板端临时容器是否退出。日志见 `logs/unified-*/`、`rbnx-boot/logs/` 和 `packages/g1_chassis/rbnx-build/data/sdk-daemon.log`。

NX 等待笔记本心跳超时 250 ms 后关闭连接，底盘进程另有 300 ms 看门狗。运动中断联会请求停车，以上时间不代表实机停稳时间。失联后用现场急停确认安全，再检查状态并重新启动。已经被 G1 接受的手臂预设可能继续执行，禁止自动重发。没有独立急停时只做只读验收。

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

板端感知需手动结束。退出终端后重新执行启动前检查。若确认遗留的是本次测试容器，且运控已经停止，可单独清理仍在运行的容器。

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
