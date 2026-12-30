# G1 部署升级指南

使用 RK3588 和 Jetson NX 的部署请看 [CAD + TEB 启动指南](cad_teb/README.zh-CN.md)。

这份指南适用于已经跑过 G1、准备切换到 Point-LIO 的部署。首次搭建请先按[主 README](README.md#getting-started) 准备 Unitree SDK2，并检查 [Livox 和 RealSense 依赖](缺少组件安装.md)。

**先停止旧部署。首次启动用 `--no-motion`，让机器人保持静止。** 当前清单启用了行走和手臂动作。下文命令都在笔记本上执行，标有 `ssh` 的命令会连接 NX。

| 在哪里运行 | 需要准备什么 | 何时执行 |
|---|---|---|
| x86_64 笔记本 | ROS 2 Humble、Docker、Robonix、传感器驱动。Nav2 和 Scene 可从 GHCR 拉取匹配的镜像 | 更新代码后执行 `bash build.sh` |
| Jetson NX（默认） | 免密 SSH、可用的 Docker 和本地 ARM64 编译镜像 | 首次使用、Point-LIO 版本或 DDS 地址变化后执行 `bash scripts/build_point_lio.sh --nx` |
| 仅用笔记本 | 本机构建已包含 Point-LIO，可跳过第 3 节 | 每次启动都指定 `G1_POINT_LIO_SSH=''` |

## 1. 迁移旧配置

从 Robonix 仓库根目录更新命令行工具，然后进入部署目录。后续命令都以此目录为起点。

```bash
cargo install --force --path tools/rbnx --bin rbnx
cd examples/robot-unitree-g1
source /opt/ros/humble/setup.bash
ip -br addr
```

以新版 [robonix_manifest.yaml](robonix_manifest.yaml) 为基础迁移本机设置。若存在 `robonix_manifest.no-motion.yaml`，也要同步修改，启动脚本在指定 `--no-motion` 时会优先读取它。

| 检查项 | 从旧版迁移时要做的事 |
|---|---|
| 网口和 DDS | 把 `G1_NETWORK_INTERFACE` 改为连接机器人的有线网卡。把 `FASTRTPS_DEFAULT_PROFILES_FILE` 改成本机配置文件的绝对路径。NX 构建脚本固定读取 `$HOME/fastdds_whitelist.xml`，请让两处指向同一文件。 |
| 地图 | 备份原地图目录。把 `MAPPING_MAPS_DIR` 指向包含各个地图 ID 子目录的目录。路径填错时，启动脚本可能创建一个空目录。 |
| 里程计 | 保留 `g1_chassis`，设 `publish_odom_tf: false`。使用新版 [soma.yaml](soma.yaml) 和 `g1_lio_odom`。将 Mapping 的 `sensor_providers.odom` 与 Nav2 的 `provider_ids.odom` 都设为 `g1_lio_odom`，删除 Nav2 旧的 `topic_remap.odom: /odom`。 |
| 建图和 Scene | 保持 `rtabmap_inputs: [lidar, imu, odom]`。将 Scene 从 `system.scene` 移至 `service` 列表末尾，只保留一份。启用 `ROBONIX_SCENE_WAIT_FOR_MAPPING: "1"`。 |

## 2. 笔记本使用线上镜像

新版清单的 `env` 已包含以下配置。使用自己的 GHCR 仓库时只替换仓库名，**不要附加标签**。两个构建脚本会按各自的文件内容计算标签。

```yaml
env:
  ROBONIX_NAV2_PREBUILT: ghcr.io/superqiang-boop/robonix/nav2
  ROBONIX_SCENE_PREBUILT: ghcr.io/superqiang-boop/robonix/scene
```

正常构建只需执行以下命令。私有镜像需要先按 [GitHub 容器仓库说明](https://docs.github.com/en/packages/working-with-a-github-packages-registry/working-with-the-container-registry) 登录 `ghcr.io`，读取镜像使用有相应包访问权限的 `read:packages` 令牌。

```bash
bash build.sh
```

脚本先检查本地是否已有匹配标签，缺少时执行 `docker pull`。看到 `[nav2/build] using` 和 `[build] using prebuilt Scene images` 表示使用了预构建镜像。看到 `unavailable, building locally` 表示已回退到本地构建。即使镜像匹配，仍需在主机生成接口、编译 ROS 依赖和本地 Point-LIO。

若想提前下载或单独排查权限和标签，在部署目录执行以下命令。默认 DualMap 需要两张 Scene 镜像；只用 `concept_graphs` 时可跳过最后一行。

```bash
nav_tag=$(bash services/service-navigation-rbnx/scripts/image_tag.sh)
scene_tag=$(bash ../../system/scene/scripts/image_tag.sh)
docker pull "ghcr.io/superqiang-boop/robonix/nav2:${nav_tag}"
docker pull "ghcr.io/superqiang-boop/robonix/scene:${scene_tag}"
docker pull "ghcr.io/superqiang-boop/robonix/scene:${scene_tag}-dualmap"
```

- 报 `manifest unknown` 时，核对当前代码生成的标签与 [Nav2](../../.github/workflows/nav2-images.yml)、[Scene](../../.github/workflows/scene-images.yml) 工作流发布的标签。不要用 `:cache` 或任意旧标签替代。
- 预构建路径面向 x86_64 Docker。Scene 使用 Humble、Lite、Torch 和默认权重。自定义模型、Full、TensorRT 或指定 Nav2 的 `ROBONIX_NAV2_ROS_BASE_IMAGE` 时，对应服务会走本地构建。
- 想长期本地构建，可从清单移除对应的 `*_PREBUILT`。需要强制重建时使用 `bash build.sh --clean`，它会跳过预构建镜像和包缓存，并可能清理构建目录。先确认数据已备份。
- `RBNX_BUILD_CACHE` 单独控制哪些包可跳过重复构建。外部 SDK 更新后可按[构建缓存说明](../../tools/rbnx/README.md)重建。

## 3. 配置 NX 免密登录和 Point-LIO

默认 SSH 目标是 `unitree@192.168.123.164`，笔记本有线地址是 `192.168.123.100`。先确认 NX 已运行 SSH 服务。首次连接时对照 NX 控制台或管理员提供的主机密钥指纹，确认一致后再接受。

```bash
ssh unitree@192.168.123.164 'hostname; uname -m'
```

已有可用密钥时复用对应的公钥。下面按 [Ubuntu OpenSSH 指南](https://documentation.ubuntu.com/server/how-to/security/openssh-server/) 使用默认 Ed25519 密钥；只有公私钥文件都不存在时才生成。第一次复制公钥可能需要输入 NX 账户密码。

```bash
if [ ! -e ~/.ssh/id_ed25519 ] && [ ! -e ~/.ssh/id_ed25519.pub ]; then
    ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519
fi
ssh-copy-id -i ~/.ssh/id_ed25519.pub unitree@192.168.123.164
```

私钥设置了口令时，在启动 Robonix 的同一终端用 `ssh-add ~/.ssh/id_ed25519` 解锁。若没有运行中的代理，先执行 `eval "$(ssh-agent -s)"`。下列检查应当无需提示密码就返回 NX 主机名和镜像 ID。

```bash
ssh -o BatchMode=yes -o ConnectTimeout=5 unitree@192.168.123.164 \
  'hostname && docker image inspect --format "{{.Id}}" fast_lio_buildenv:humble-arm64-20260723'
```

| 检查结果 | 处理方法 |
|---|---|
| `Permission denied (publickey)` | 确认公钥装在 NX 的 `unitree` 账户下。用 `ssh-add -l` 检查代理。自定义密钥可在 `~/.ssh/config` 对应主机下指定 `IdentityFile`。 |
| Docker 套接字权限不足 | 确认 NX 的 `unitree` 账户已获授权，能在非交互 SSH 会话直接运行 Docker。脚本不会提示输入 sudo 密码。 |
| `No such image` | [NX 启动脚本](scripts/point_lio_nx.sh) 使用 `--pull never`。需先在 NX 准备指定的 ARM64 镜像。若已有可信的离线镜像包，可从笔记本执行 `ssh unitree@192.168.123.164 'docker load' < /path/to/image.tar`，然后重新检查。 |

确认笔记本的 DDS 文件包含实际有线地址，再从笔记本发起远程编译。

```bash
grep -F '192.168.123.100' "$HOME/fastdds_whitelist.xml"
bash scripts/build_point_lio.sh --nx
ssh -o BatchMode=yes unitree@192.168.123.164 \
  'test -x ~/robonix-point-lio/install/point_lio/lib/point_lio/pointlio_mapping && echo "Point-LIO OK"'
```

[构建脚本](scripts/build_point_lio.sh) 将固定版本的源码发到 NX，在远端生成 `~/robonix-point-lio/fastdds.xml` 并编译。它把配置中的 `192.168.123.100` 替换成 `192.168.123.164`。如果地址不同，请先修改脚本中的 `host` 和地址替换规则，再在启动时设置 `G1_POINT_LIO_SSH=用户名@实际地址`。这个变量只影响运行阶段，不能改变构建脚本的目标。

## 4. 首次启动与验收

在部署目录选择一种方式。不要同时运行两套估计器或另开 `scripts/point_lio.py`。NX 断开后不会自动切换到本机，切换前先停止当前部署。

```bash
# 默认使用 NX
bash start.sh --no-motion
```

```bash
# 或者仅用笔记本
G1_POINT_LIO_SSH='' bash start.sh --no-motion
```

在另一个终端加载 ROS 2 Humble，使用与部署一致的 `ROS_DOMAIN_ID` 和 Fast DDS 配置。两个 `tf2_echo` 分别执行，确认持续更新后按 Ctrl+C 退出。

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_whitelist.xml"
rbnx caps -v
ros2 topic info /point_lio/odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
```

| 现象 | 检查位置 |
|---|---|
| `g1_lio_odom` 没有就绪，或 `/point_lio/odom` 发布者数量不是 1 | 查 `rbnx-boot/logs/g1_lio_odom.log`。NX 模式应出现 `Starting Point-LIO on`。检查笔记本发出的 `/point_lio/cloud`、`/livox/imu` 和 NX 返回的 `/point_lio/imu_odom`，并核对双端时钟、DDS 地址与 ROS 域。 |
| 有里程计但 Nav2 拒绝目标 | 检查 `/diagnostics` 中的 `g1_chassis` 健康状态。导航同时要求里程计和底盘诊断在最近 0.5 秒内更新。 |
| Scene 等待超时 | 查 `rbnx-boot/logs/scene.log`。Scene 等待有效的 `/map` 和连续 5 秒新鲜的两段 TF，30 秒超时。停止后可用 `bash start.sh --no-scene --no-motion` 单独验证建图，本机模式保留空的 SSH 覆盖。 |
| 推理时建图变慢 | 查看 `rbnx-boot/logs/mapping.log` 与 Scene 日志。默认建图和 Scene 各限 2 个 CPU，Scene 内存限 6 GiB，检测间隔 3 秒。参数与绑核策略见[主 README](README.md#point-lio-navigation)。 |

## 5. 验证旧地图和多区域清障

打开笔记本上的[地图服务](http://127.0.0.1:8091/)，在 **Library** 查找旧地图。加载地图会替换当前会话，需要保留的建图结果请先保存。

1. 点击 **Edit**，在假障碍周围点至少三个顶点。
2. 点击 **Add area** 保留绿色选区，再画下一个区域。**Undo point** 撤销当前顶点，**Undo area** 删除最近添加的区域。
3. 输入新地图 ID，点击 **Save copy**。最后一个完整选区也会保存。原图和未知栅格保持不变。
4. 点击 **Load** 加载副本，检查定位和实际通道。需要回退时加载原图。编辑只改保存的二维栅格，实时避障仍然生效，重新建图可能让假障碍再次出现。
