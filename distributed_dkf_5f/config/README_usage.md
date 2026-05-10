# distributed_dkf_5f 使用说明

## 1. 功能

该功能包用于 1 个 Leader + 5 个 Follower 的分布式协作定位测试。
同一个 `distributed_dkf_node` 会被启动 5 次，每次只估计一个 follower 的状态：

```text
x_i = [x_i, y_i, theta_i]^T
```

每个节点：

- 订阅本车 VRPN pose/twist；
- 订阅邻居 VRPN pose；
- 使用本车 VRPN twist 做预测；
- 使用 VRPN pose 构造“本车-邻居”的相对量测；
- 只发布本车的估计位姿。

## 2. 输出话题

以 Follower1 为例，命名空间输出：

```bash
/follower1_dkf/pose_hat
/follower1_dkf/x_hat
/follower1_dkf/y_hat
/follower1_dkf/f_hat
```

同时兼容你原来的全局输出话题：

```bash
/x_2_hat
/y_2_hat
/f_2_hat
```

对应关系如下：

```text
Follower1 -> /x_2_hat /y_2_hat /f_2_hat
Follower2 -> /x_3_hat /y_3_hat /f_3_hat
Follower3 -> /x_4_hat /y_4_hat /f_4_hat
Follower4 -> /x_5_hat /y_5_hat /f_5_hat
Follower5 -> /x_6_hat /y_6_hat /f_6_hat
```

## 3. 编译

把整个 `distributed_dkf_5f` 文件夹复制到 catkin 工作空间的 `src` 目录：

```bash
cd ~/catkin_ws/src
cp -r /path/to/distributed_dkf_5f .
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## 4. 启动

全邻居版本：

```bash
roslaunch distributed_dkf_5f distributed_dkf_5f_full.launch
```

链式/局部邻居版本：

```bash
roslaunch distributed_dkf_5f distributed_dkf_5f_chain.launch
```

## 5. 需要确认的 VRPN 话题

默认使用以下话题：

```text
/vrpn_client_node/Leader/pose
/vrpn_client_node/Leader/twist
/vrpn_client_node/Follower1/pose
/vrpn_client_node/Follower1/twist
...
/vrpn_client_node/Follower5/pose
/vrpn_client_node/Follower5/twist
```

如果你的动捕刚体名称不是 `Follower1` 到 `Follower5`，需要修改 launch 中的 `self_name` 和 `neighbor_names`。

## 6. 重要说明

这个版本是“分布式节点写法 + VRPN 构造相对量测”的实验版本。
它不是把 6 辆车拼成一个集中式大状态，也不再维护集中式 18 维协方差矩阵。

如果后续你想完全脱离动捕绝对位姿，需要将 `relativeMeasurementFromVRPN()` 替换为真实 UWB/AOA 量测输入，并让节点之间发布/订阅邻居的估计位姿与协方差，进一步加入 CI/SVD 交叉协方差处理。
