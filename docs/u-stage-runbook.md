# UR5e U05–U09 复跑

在 Ubuntu 24.04、ROS 2 Jazzy 的 Gazebo 仿真中执行。沿用已验证的工位启动命令和控制器配置。恢复 MoveIt 场景中的 A/B 料箱及后护栏，移除先前的临时挡板。等机械臂停稳，再在另一个终端运行。

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/ur5e_ws/src/ur5e-ros2-motion-bench"
run="$PWD/evidence/u-closeout/$(date +%Y%m%d-%H%M%S)"
script="$PWD/scripts/run_u_stage.py"
mkdir -p "$run"
set -o pipefail

/usr/bin/python3 "$script" u05 --out "$run/u05" 2>&1 | tee "$run/u05.log"
/usr/bin/python3 "$script" u06 --repeats 5 --out "$run/u06" 2>&1 | tee "$run/u06.log"
/usr/bin/python3 "$script" u07 --out "$run/u07" 2>&1 | tee "$run/u07.log"
/usr/bin/python3 "$script" u07 --exhausted --out "$run/u07-exhausted" 2>&1 | tee "$run/u07-exhausted.log"
/usr/bin/python3 "$script" u08 --lin-axis z --lin-offset 0.08 --out "$run/u08" 2>&1 | tee "$run/u08.log"
```

各阶段逐条运行。保留首次失败的目录，复测使用新的 `--out` 目录。

| 工序 | 看这些结果 |
| --- | --- |
| U05 | B 盒基线成功并有轨迹。2 m 的位置目标返回规划失败且轨迹为空。保存请求和响应、初始场景与结束时的关节反馈。用控制器 Action 状态另查观测窗口中的新目标数 |
| U06 | 脚本查到 UR5e 组的 RRTConnect 和 RRT* 配置，在有／无中段方块两个场景用同一组起终点交替规划。5 次重复共 20 条请求。保存 `results.csv`，按场景统计成功数、成功试次规划时间及关节空间路径长度中位数 |
| U07 | 无障碍时首选路径成功。加入临时障碍后，确认它在一个内部采样点与原轨迹碰撞，且起终点仍有效。首选路径被拦下，程序只尝试一次备选关节目标。耗尽用例另外用不可达备选位姿验证 |
| U08 | 查询结果中能找到 LIN。无遮挡时，同起点、同朝向的短直线成功。阻挡用例先验证障碍与原轨迹的中间状态碰撞，再复跑同一个 LIN 请求。受阻时按失败码记录验收，原始响应中的候选轨迹点仅供排查。只为无遮挡的成功结果保存可执行轨迹，并在 Gazebo 执行一次、归档反馈 |
| U09 | 从新终端按 README 启动与复跑，至少保存一条成功和一条失败记录。整理同一提交、场景、起点、目标和参数，录制 60–90 秒演示 |

U06 若提示缺少 RRT*，检查实际使用的 MoveIt OMPL YAML 与规划组的 `planner_configs`。U08 若提示没有 LIN，先检查 Pilz 插件、已加载管线和 Cartesian limits。起始姿态接近奇异点时，可先用短偏移或换一个停稳的姿态。选定能成功的正对照后，阻挡试次必须复用该起点和目标。

## 在 Gazebo 执行已保存的成功轨迹

保持对应规划时的实际起点，只在 Gazebo 工作站运行。一次只执行一条。脚本会比较起始关节角并对轨迹的离散点重新做碰撞检查。对 U07 和 U08 分别运行时，恢复各自录下的起点。

```bash
/usr/bin/python3 "$script" execute --out "$run/u07-execution" \
  --trajectory "$run/u07/u07_fallback_recovery.cdr" \
  --box-request "$run/u07/u07_verified_box_request.json"

/usr/bin/python3 "$script" execute --out "$run/u08-execution" \
  --trajectory "$run/u08/u08_lin_clear.cdr"
```

记录 `execute_code=1`、执行后关节反馈和 `tracking_error_mm`。同一场景复跑 U05 时，选择固定的起点或从相同仿真初态重新启动。受阻 U07 的原轨迹只保留 JSON，执行入口只接收你指定的成功轨迹文件。
