# 基于 ROS 2 与 Gazebo 的 UR5e 运动规划与视觉分拣工站

使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、MoveIt 2、ros2_control 和 C++17，搭建 UR5e 仿真工站。项目先验证运动规划、轨迹执行和故障拦截，再扩展到按工件 ID 分拣的工站。分拣任务以方块离桌、搬运和落入目标料箱后停稳为验收依据。

![Gazebo 的 UR5e 分拣工位与 RViz 中的 MoveIt 规划场景](evidence/u-closeout/screenshots/ur5e-gazebo-rviz-workcell.png)

## U01–U09 · 运动规划与执行基线

| 阶段 | 状态 | 实测结果 |
| --- | --- | --- |
| U01–U02 · 仿真启动与首次执行 | 已验证 | 在 RViz 完成 Plan → Execute，Gazebo 中的 UR5e 运动后，由关节反馈确认 `shoulder_pan_joint` 变化约 `1.300978 rad`。[启动与执行记录](evidence/u03-u04/README.md) |
| U03–U04 · C++ 规划、执行与误差 | 已验证 | C++ 节点完成关节目标规划与执行。单次仿真规划终点误差为 `0.127266 mm`，执行跟踪误差为 `0.0226108 mm`。[C++ 实测记录](evidence/u03-u04/README.md) |
| U05 · 可达、不可达与避障 | 已验证核心用例 | B 盒上方目标可达，2 m 外的目标返回失败且轨迹为空。复查了原轨迹中间状态的碰撞，并生成通往同一目标的绕障轨迹。[U05 工位与截图](evidence/u05/README.md) |
| U06 · RRTConnect 与 RRT* | 已完成 20 次规划请求 | 无障碍时均为 **5/5**。有挡块时分别为 **3/5** 和 **5/5**，成功试次耗时中位数分别为 **17.9 ms** 和 **5.0027 s**。[试验条件与结果](docs/u-stage-results.md#u06-双规划器对照) |
| U07 · 执行前碰撞复核 | 已验证 | 新增挡块后拦截原轨迹，最多尝试一个备选。恢复用例实际执行成功，跟踪误差 **0.0106 mm**，另复现备选也不可达。[U07 实测](docs/u-stage-results.md) |
| U08 · Pilz LIN | 已验证 | 复现有／无挡块的 **8 cm** 直线抬升对照。无遮挡轨迹成功执行，跟踪误差 **0.0074 mm**，受阻请求返回失败码。[实测与终端截图](docs/u-stage-results.md#实测截图) |
| U09 · 新终端复跑 | 已取得复跑结果 | 可达用例成功，不可达用例失败且轨迹为空。两轮起点一致性待核对六关节场景快照。[复跑说明](docs/u-stage-runbook.md) |

[U 阶段实测总结与三张截图](docs/u-stage-results.md) · [U05–U09 复跑命令](docs/u-stage-runbook.md)

## V01–V05 · 分拣工站扩展

| 阶段 | 状态 | 计划验收 |
| --- | --- | --- |
| V01 · 夹爪与固定坐标分拣 | 待开展 | 验证夹爪开合和关节反馈，用已知坐标把工件抓起并放入 A 盒 |
| V02 · AprilTag 视觉定位与 A/B 分流 | 待开展 | 检查相机和 TF，记录三个位置的定位误差，用两个标签 ID 完成 A/B 分流 |
| V03 · C++ 任务状态机与故障注入 | 待开展 | 完成视觉分拣，验证标签丢失、夹空和规划后新增挡块时的处理 |
| V04 · RGB-D 点云与 OctoMap | 可选扩展 | 检查点云对齐与自体过滤，验证从传感器观测触发轨迹拦截 |
| V05 · 批量回归与交付 | 待开展 | 从新终端复跑，记录落箱结果、错箱数、故障拦截和重试次数，整理分拣证据 |

- [实施与验收计划](docs/implementation.md)
- [面试准备](docs/interview.md)
- [逐试次 CSV 模板](evidence/episodes.template.csv)

## U02 采集第一次运动证据

在 Ubuntu 启动 UR5e 仿真。若使用前一步生成的 Gazebo 专用控制器配置，使用下列启动命令。

```bash
source /opt/ros/jazzy/setup.bash
cfg="$HOME/ur5e_ws/config/ur5e-gazebo-controllers.yaml"
ros2 launch ur_simulation_gz ur_sim_moveit.launch.py ur_type:=ur5e controllers_file:="$cfg"
```

在项目仓库的第二个终端执行：

```bash
source /opt/ros/jazzy/setup.bash
bash scripts/collect_u02.sh before
```

等轨迹控制器处于 `active` 后在 RViz 做一次小幅 **Plan → Execute**，观察 Gazebo 里的机械臂。停稳后记录反馈并按关节名称比较。

```bash
bash scripts/collect_u02.sh after
diff -u evidence/d06/joints-before.yaml evidence/d06/joints-after.yaml
```

## U03 C++ 起步节点

`ur5e_smoke` 默认只规划关节目标。启用 `execute_motion` 后，节点请求执行并由执行后的关节反馈计算 `tool0` 的位置。可按[编译和执行步骤](docs/implementation.md#u03-编译并验证只规划)运行，并对照[实测记录](evidence/u03-u04/README.md)。
