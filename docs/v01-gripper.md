# V01 · UR5e 夹爪开合与反馈

V01 先验证 Gazebo 中夹爪的独立闭环，再使用固定工件位姿验证接触夹持、直线抬升、搬运与落箱。

## 夹爪开合

在本机 Ubuntu 的 V01 分支根目录打开两个终端。夹爪使用 ROS 域 61 和本机发现。若通过 `V01_ROS_DOMAIN_ID` 调整启动域，第二个终端使用相同编号。

终端 A 启动 Gazebo。

```bash
bash scripts/launch_v01_gripper.sh
```

启动脚本优先复用 `~/ur5e_ws/config/ur5e-gazebo-controllers.yaml`，也可通过 `V01_ARM_CONFIG` 指定已有控制器文件。两个夹爪关节和独立控制器在临时配置中追加，机械臂的六个关节保留在原轨迹控制器中。实验默认用空场，有图形桌面时可以观察两指移动。

终端 B 在同一个仓库目录加载夹爪控制器并运行空夹测试。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
result="$HOME/ur5e_ws/evidence/v01/gripper-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$result"
set -o pipefail

ros2 run controller_manager spawner v01_gripper_controller -c /controller_manager &&
ros2 control list_controllers | tee "$result/controllers.txt" &&
/usr/bin/python3 scripts/check_v01_gripper.py "$result/jaw-opening.csv"
```

三个阶段分别指令打开到 80 mm、空夹闭合到 12 mm、再次打开到 80 mm。每个指令必须收到轨迹 Action 成功和更新后的 `/joint_states` 反馈，实测指间距与目标相差至多 2 mm。

指间距计算为 `12 mm + 左指外移 + 右指外移`。两根滑动轴沿夹爪局部 Y 轴互为反向。TCP 沿 `tool0` 的局部 Z 轴偏移 92 mm。用下面的命令查看 TF。

```bash
ros2 run tf2_ros tf2_echo tool0 gripper_tcp
```

开合通过后，在 U05 工作台场景中验证 60 mm 工件的接触夹持，记录闭合反馈、工件离桌、搬运和落箱后停稳。完整分拣用例和对应 MoveIt 场景接入在开合之后验收。
