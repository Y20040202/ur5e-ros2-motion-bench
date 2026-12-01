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

[U04 执行与误差](#u04-c-执行与末端误差) · [U05 可达性与避障](#u05-可达不可达与避障规划) · [U06 双规划器](#u06-rrtconnect-与-rrt-对照) · [U07 碰撞拦截与备选](#u07-执行前碰撞复核与备选) · [U08 直线抬升](#u08-pilz-lin-直线抬升) · [U09 复跑与归档](#u09-新终端复跑与归档)

## V01–V05 · 分拣工站扩展

| 阶段 | 状态 | 计划验收 |
| --- | --- | --- |
| [V01 · 夹爪与固定坐标分拣](docs/v01-gripper.md) | 夹爪描述和开合检查入口已完成，待 Gazebo 开合实测 | 验证夹爪开合和关节反馈，用已知坐标把工件抓起并放入 A 盒 |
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

## U04 C++ 执行与末端误差

保持 U02 的 Gazebo、MoveIt 和 RViz 运行，确认关节状态广播器与相应轨迹控制器为 `active`。在第二个终端编译 C++ 节点，先在当前姿态只规划；成功后再开启执行。每轮以当时的关节反馈为起点，目标为规划组首关节增加 `0.20 rad`，所以执行后再次运行会生成新的相对目标。

```bash
source /opt/ros/jazzy/setup.bash
set -o pipefail
cd "$HOME/ur5e_ws" &&
colcon build --packages-select ur5e_bench --symlink-install &&
source install/setup.bash &&
ros2 control list_controllers &&
ros2 run ur5e_bench ur5e_smoke --ros-args \
  -p use_sim_time:=true -p execute_motion:=false
```

看到 `plan_code=1` 后，在同一终端运行：

```bash
out="$HOME/ur5e_ws/evidence/u04"
mkdir -p "$out"
ros2 run ur5e_bench ur5e_smoke --ros-args \
  -p use_sim_time:=true -p execute_motion:=true \
  2>&1 | tee "$out/execute-$(date +%Y%m%d-%H%M%S).log"
```

保留 `plan_code`、`execute_code` 和三个 `tool0` 位置。用同一模型的正运动学分别得到目标位置、规划末点和执行后关节反馈对应的位置。规划误差是**规划末点到目标**的距离，跟踪误差是**反馈末点到规划末点**的距离。实测两项返回码均为 `1`，一次末端测量的两项误差分别为 **0.127266 mm** 和 **0.0226108 mm**。[C++ 源码](ur5e_bench/src/ur5e_smoke.cpp) · [终端记录](evidence/u03-u04/README.md#u04-c-执行与末端误差)

## U05 可达、不可达与避障规划

先用已验证的控制器 YAML 和工位 SDF 启动 Gazebo，并在 RViz 恢复工作台、A/B 料箱及后护栏的碰撞场景。运行前移除上一轮的临时测试挡块，等待机械臂停稳。脚本会检查料箱与护栏的碰撞体 ID；在 Gazebo 中看到模型后，还需在 RViz 的 **Scene Objects** 确认对应碰撞体已存在。[工位布置和固定目标](evidence/u05/README.md#工位与测试条件)

在第二个终端创建新的证据目录。U05–U08 的命令沿用同一终端中的 `run` 和 `script`。各 `--out` 都指向新子目录，重跑时换目录及日志名。

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/ur5e_ws/src/ur5e-ros2-motion-bench"
set -o pipefail
run="$PWD/evidence/u-closeout/$(date +%Y%m%d-%H%M%S)"
script="$PWD/scripts/run_u_stage.py"
mkdir -p "$run"
printf 'Evidence directory: %s\n' "$run"

ros2 control list_controllers
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
  '{components: {components: 8}}'

/usr/bin/python3 "$script" u05 --out "$run/u05" \
  2>&1 | tee "$run/u05.log"
```

| 用例 | 判据 | 已记录的实测 |
| --- | --- | --- |
| B 盒上方，固定六关节目标 | `code=1` 且轨迹有点 | 89 点，19.1 ms |
| `world` 中位置 `(2.0, 0.23, 0.48) m` | 返回失败且轨迹为空 | `code=99999`，0 点 |
| 中途挡块 | 起点和目标仍有效，旧路径中间状态与挡块碰撞，可再次规划绕行 | 碰撞对为 `forearm_link` 和 `bin_b_path_blocker`，带障碍复跑得到 109 点 |

前两项由 `u05` 复跑，保留 `initial_scene.json`、请求与响应 JSON、`results.csv` 和前后关节反馈。中途挡块用例按实测记录里的坐标与关节状态复查，使用 `/check_state_validity` 对比起点、中间点和终点。`u05` 只调用规划服务。独立核对控制器有没有收到目标时，另录实际轨迹控制器的 Action 状态并比较测试窗口中的新 Goal ID。[U05 碰撞检查与 RViz 截图](evidence/u05/README.md) · [批量实测总结](docs/u-stage-results.md)

## U06 RRTConnect 与 RRT* 对照

在停稳状态下固定同一个起点与 B 盒目标。脚本在无挡块、有中段挡块两类场景分别交替运行两种规划器，每组 5 次，每条请求使用 5 秒预算。等 U06 结束后再执行 U07 的备选轨迹，以便沿用 U05 的起点。

```bash
ros2 service call /query_planner_interface moveit_msgs/srv/QueryPlannerInterfaces '{}'
```

确认 OMPL 中 `ur_manipulator` 已加载 RRTConnect 和 RRT* 的配置。运行脚本时，它会查询配置类型 `geometric::RRTConnect` 和 `geometric::RRTstar`。若当前启动配置缺少其中之一，可在本次仿真进程临时注册两种配置，再运行对照：

```bash
ros2 service call /set_planner_params moveit_msgs/srv/SetPlannerParams \
  '{pipeline_id: ompl, planner_config: UStageRRTConnect, group: ur_manipulator, params: {keys: [type], values: ["geometric::RRTConnect"]}, replace: true}'

ros2 service call /set_planner_params moveit_msgs/srv/SetPlannerParams \
  '{pipeline_id: ompl, planner_config: UStageRRTstar, group: ur_manipulator, params: {keys: [type], values: ["geometric::RRTstar"]}, replace: true}'
```

```bash
/usr/bin/python3 "$script" u06 --repeats 5 --out "$run/u06-configured" \
  2>&1 | tee "$run/u06-configured.log"
```

| 场景 | 规划器 | 成功数 | 规划耗时中位数 | 关节空间路径长度中位数 |
| --- | --- | ---: | ---: | ---: |
| 无挡块 | RRTConnect | 5/5 | 0.0152 s | 3.4065 rad |
| 无挡块 | RRT* | 5/5 | 5.0005 s | 3.4058 rad |
| 有挡块 | RRTConnect | 3/5 | 0.0179 s | 5.3787 rad |
| 有挡块 | RRT* | 5/5 | 5.0027 s | 3.9826 rad |

查看 `planners.json` 和 `results.csv`。这组数据含 **20 条规划请求**，两种中位数只按成功试次计算。路径长度对相邻轨迹点的关节向量距离求和，单位是 rad。筛选成功试次时同时检查返回码和点数。[实测统计与日志截图](docs/u-stage-results.md#u06-双规划器对照)

## U07 执行前碰撞复核与备选

脚本先在原场景规划 B 盒目标，再加一个 8 cm 方块，复核原轨迹的中间采样点，并检查起点和终点仍有效。确认碰撞后保留 `execution_sent=false`，只尝试一个备选。正常用例使用附近的关节姿态，`--exhausted` 用不可达目标复现备选失败。

```bash
/usr/bin/python3 "$script" u07 --out "$run/u07" \
  2>&1 | tee "$run/u07.log"

/usr/bin/python3 "$script" u07 --exhausted --out "$run/u07-exhausted" \
  2>&1 | tee "$run/u07-exhausted.log"
```

两条命令均只规划。保持 U07 采集时的起点，使用成功的备选轨迹和对应挡块请求做一次实际执行。脚本会恢复挡块、核对起点偏差不超过 `0.01 rad`，逐点复核当前场景下的轨迹，并在发送 Action 前再次检查起点。

```bash
/usr/bin/python3 "$script" execute --out "$run/u07-execution-retry" \
  --trajectory "$run/u07/u07_fallback_recovery.cdr" \
  --box-request "$run/u07/u07_verified_box_request.json" \
  2>&1 | tee "$run/u07-execution-retry.log"
```

实测备选轨迹有 **14 点**，执行返回 `execute_code=1`，末端跟踪误差 **0.0106 mm**。备选耗尽试次返回 `99999` 且轨迹为空。保留挡块请求、中点碰撞响应、备选规划响应和 `execution_result.json`。[U07 实测总结](docs/u-stage-results.md)

## U08 Pilz LIN 直线抬升

使用已验证的 B 盒上方姿态作为预备位。先查询 `/query_planner_interface`，确认规划管线中有 `LIN`。在 U05 的可达用例生成预备位轨迹，然后执行至该位置。到位后等待停稳，再跑有／无挡块两组直线。

```bash
lin="$run/u08-bin-b-$(date +%H%M%S)"
mkdir -p "$lin"

/usr/bin/python3 "$script" u05 --out "$lin/prepose-plan" \
  2>&1 | tee "$lin/prepose-plan.log" &&
/usr/bin/python3 "$script" execute --out "$lin/prepose-execution" \
  --trajectory "$lin/prepose-plan/u05_reachable.cdr" \
  2>&1 | tee "$lin/prepose-execution.log"
```

机械臂停稳后运行。两组使用同一起点、工具朝向和目标偏移 `world Z +0.08 m`。受阻组先验证方块碰到原直线轨迹的中间状态，再提交同一个 LIN 请求。只对无遮挡的成功轨迹调用执行入口。

```bash
/usr/bin/python3 "$script" u08 --lin-axis z --lin-offset=0.08 \
  --out "$lin/lin" 2>&1 | tee "$lin/lin.log" &&
/usr/bin/python3 "$script" execute --out "$lin/lin-execution" \
  --trajectory "$lin/lin/u08_lin_clear.cdr" \
  2>&1 | tee "$lin/lin-execution.log"
```

实测无遮挡规划返回 `1`、14 点，执行返回 `1`，跟踪误差 **0.0074 mm**。受阻规划返回 `99999`，响应中仍保留 14 个候选点，按返回码标记失败。保留 `lin/results.csv`、碰撞响应及执行反馈。若无遮挡阶段报 `NO_IK_SOLUTION`，先核对实际起点是否到达 B 盒预备位并停稳。[U08 执行截图](docs/u-stage-results.md#实测截图)

## U09 新终端复跑与归档

沿用相同 Git 提交、Gazebo 工位、控制器配置和 MoveIt 场景。恢复原实验起点后，打开新终端，单独运行 U05。下面的 `original` 指向 11 月 30 日的实测目录，复现时可以设为你自己的 U05 基线目录。

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/ur5e_ws/src/ur5e-ros2-motion-bench"
set -o pipefail
original="$PWD/evidence/u-closeout/20261130-151617"
replay="$PWD/evidence/u-closeout/u09-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$replay"
git rev-parse HEAD | tee "$replay/repo-commit.txt"

/usr/bin/python3 scripts/run_u_stage.py u05 --out "$replay/u05" \
  2>&1 | tee "$replay/replay.log"
```

实测可达用例返回 `1`、15 点，不可达用例返回 `99999`、0 点。正式核对同初态时，用两个 `initial_scene.json` 按关节名匹配六个关节，记录最大绝对差，用 `0.01 rad` 作为记录中的对齐阈值。

```bash
/usr/bin/python3 - "$original/u05/initial_scene.json" "$replay/u05/initial_scene.json" <<'PY'
import json
import sys
from pathlib import Path

joint_names = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)

def read_positions(path):
    state = json.loads(Path(path).read_text(encoding="utf-8"))
    joints = state["robot_state"]["joint_state"]
    return dict(zip(joints["name"], joints["position"], strict=True))

baseline, replay = map(read_positions, sys.argv[1:])
deltas = {name: abs(baseline[name] - replay[name]) for name in joint_names}
for name, delta in deltas.items():
    print(f"{name}: {delta:.9f} rad")
max_delta = max(deltas.values())
print(f"max_delta_rad={max_delta:.9f}, within_0.01_rad={max_delta <= 0.01}")
PY
```

提交时可保留复跑日志、两轮起点比较结果和已经归档的截图。若制作含录屏的完整压缩包，另准备 60–90 秒演示并运行归档脚本。仓库里的实测总结保留了 U09 复跑结果，起点是否对齐以实测快照比较为准。[复跑与录像归档说明](docs/u-stage-results.md#原始证据归档)
