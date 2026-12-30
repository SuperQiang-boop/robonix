# G1 语义导航

`navigate_landmark(name)` 优先解析当前地图的静态地标。只有找不到名称时，CAD + TEB 配置才会查询 Scene。原有静态地标的版本、可导航性和验证要求仍生效。

在 CAD + TEB 下，传区域名或稳定 ID 可导航到 Scene 标注区域。技能核对地图版本和区域边界，再用 `goal_region` 选择落点。G1 通过 `SCENE_REGION_CENTER_ONLY=1` 允许机器人中心入区，整个轮廓仍须处于已知空闲栅格。实机导航结束时会用定位复核中心是否在本次选定的区域内。区域重名时请指定 ID。

在下述无运控预览环境中，可用 `bash cad_teb/scripts/check.sh object 区域一` 检查已标注的区域。

从 G1 示例目录运行 `bash start.sh --cad-teb --no-motion`，在 RViz2 对齐定位。等 Scene 识别到电脑后，在另一个终端运行下列预览检查。

```bash
bash cad_teb/scripts/check.sh object '去电脑旁边'
bash cad_teb/scripts/check.sh object '栅格测试点'
```

检查脚本在规划约两秒后请求取消并核对终态。查看板端日志中的 A* 栅格数和状态中的 TEB 预览结果。预览不接通底盘。动态目标要求配置 `navigation_provider_id=cad_teb`、`scene_provider_id=scene` 和 `require_verified=false`。仅使用同一地图版本、最近 30 秒内观测到的物体。通过 Scene 的 `goal_near` 取接近位姿后再次核对物体，若位置变化超过 10 厘米则拒绝。预览使用覆盖 CAD 0.33 米规划半径的轮廓选择接近点，最终仍由板端 A* 校验可达性。规划后不会持续跟随物体。物体编号可能随重启变化。

使用 `manual.sh --auto` 时导航会驱动真机。参见 [实机导航](../../cad_teb/README.md)。
