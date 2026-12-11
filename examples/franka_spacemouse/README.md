# Franka Panda + SpaceMouse

用 3Dconnexion SpaceMouse 遥操作 Franka Emika Panda，并用 `lerobot-record` 录制数据集。

- 机器人类型：`franka_panda`（`src/lerobot/robots/franka_panda`，基于 `panda_py`）
- 遥操作器类型：`spacemouse`（`src/lerobot/teleoperators/spacemouse`，基于 `pyspacemouse`）

`legacy_scripts/` 里是接入 lerobot 之前的独立脚本（SpaceMouse 遥操作、示教录制回放、
RealSense 预览），不依赖 lerobot，需要另外安装 `roboticstoolbox-python` 和 `pandas`。

## 安装

```bash
sudo apt install -y libhidapi-hidraw0 libhidapi-dev   # pyspacemouse 通过 easyhid 调用系统 hidapi
uv sync --locked --extra core_scripts --extra franka --extra spacemouse --extra intelrealsense
# 或者：pip install -e ".[core_scripts,franka,spacemouse,intelrealsense]"
```

- `panda-python` 的 PyPI wheel 只有 Linux x86_64，并且是针对 libfranka 0.9.2（FER，
  机器人系统版本 >= 4.2.1）编译的。其他系统版本需要从 panda-py 的 GitHub Releases
  下载对应 libfranka 版本的 wheel 来替换。
- SpaceMouse 需要 hidraw 权限：

```bash
echo 'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="256f", MODE="0660", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/50-spacemouse.rules
echo 'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="046d", MODE="0660", TAG+="uaccess"' | sudo tee -a /etc/udev/rules.d/50-spacemouse.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

- 在 Franka Desk 中解锁关节并激活 FCI。

## 动作与观测

动作（`franka_panda` 接收、`spacemouse` 输出、数据集记录的都是这一组）：

| key                        | 含义                                                |
| -------------------------- | --------------------------------------------------- |
| `tcp.vx` `tcp.vy` `tcp.vz` | 末端线速度，基座坐标系，m/s                         |
| `tcp.wx` `tcp.wy` `tcp.wz` | 末端角速度，基座坐标系，rad/s                       |
| `gripper.pos`              | 夹爪指令，1 = 张开，0 = 抓取（按 0.5 阈值二值执行） |

观测：`joint_1.pos` … `joint_7.pos`（rad）、`tcp.x/y/z`（m）、`tcp.r1` … `tcp.r6`
（旋转矩阵前两列的 6D 表示，与 `rebot_rs_follower` 相同）、`gripper.pos`
（实测开度归一化到 [0, 1]），以及配置的相机图像。

数据集里记录的是经过限幅后实际执行的动作（`send_action` 的返回值）。

## SpaceMouse 按键

默认值对应 SpaceMouse Pro：

| 配置项                    | 默认 | 作用           |
| ------------------------- | ---- | -------------- |
| `--teleop.grasp_button`   | 7    | 抓取（锁存）   |
| `--teleop.release_button` | 8    | 张开（锁存）   |
| `--teleop.home_button`    | 5    | 机械臂回起始位 |

只有两个按键的型号（Compact / Wireless）要改成：

```bash
--teleop.grasp_button=0 --teleop.release_button=1 --teleop.home_button=null
```

按键下标超出设备按键数时，`connect()` 会直接报错。

## 遥操作

先检查配置，不连接硬件：

```bash
lerobot-teleoperate \
  --robot.type=franka_panda \
  --robot.hostname=172.16.0.2 \
  --teleop.type=spacemouse \
  --dryrun=true
```

正式遥操作：

```bash
lerobot-teleoperate \
  --robot.type=franka_panda \
  --robot.hostname=172.16.0.2 \
  --robot.id=panda \
  --robot.cameras="{front: {type: intelrealsense, serial_number_or_name: '<序列号>', width: 640, height: 480, fps: 30}}" \
  --teleop.type=spacemouse \
  --fps=30 \
  --display_data=true
```

启动顺序是先打开 SpaceMouse，再连接机械臂；机械臂连接时会先运动到起始位
（`--robot.move_to_start_on_connect=false` 可关闭），然后启动速度控制。

## 录制数据集

```bash
lerobot-record \
  --robot.type=franka_panda \
  --robot.hostname=172.16.0.2 \
  --robot.id=panda \
  --robot.cameras="{front: {type: intelrealsense, serial_number_or_name: '<序列号>', width: 640, height: 480, fps: 30}}" \
  --teleop.type=spacemouse \
  --dataset.repo_id=${HF_USER}/franka-spacemouse-demo \
  --dataset.single_task="Pick up the cube" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=20 \
  --dataset.fps=30 \
  --dataset.push_to_hub=false \
  --display_data=true
```

键盘：右方向键提前结束当前回合，左方向键重录当前回合，Esc 结束录制。
回合之间的 reset 阶段同样可以用 SpaceMouse 操作机械臂，或按 home 键回起始位。
回起始位是阻塞运动，期间不发送也不记录动作。

RealSense 序列号可用 `lerobot-find-cameras realsense` 查询。

## 常用参数

| 参数                           | 默认                  | 说明                                                    |
| ------------------------------ | --------------------- | ------------------------------------------------------- |
| `--teleop.translation_scale`   | 0.10                  | 满偏时的线速度 m/s                                      |
| `--teleop.rotation_scale`      | `[0.3, 0.3, 0.5]`     | 满偏时绕 x/y/z 的角速度 rad/s                           |
| `--teleop.translation_axes`    | `[y, -x, z]`          | 机器人 x/y/z 分别由哪个 SpaceMouse 轴驱动，`-` 表示反向 |
| `--teleop.rotation_axes`       | `[roll, pitch, -yaw]` | 同上，旋转                                              |
| `--teleop.deadzone`            | 0.02                  | 归一化偏移量小于该值时视为 0                            |
| `--teleop.enable_rotation`     | true                  | false 时只平移                                          |
| `--robot.max_linear_velocity`  | 0.25                  | 线速度限幅 m/s                                          |
| `--robot.max_angular_velocity` | 1.0                   | 角速度限幅 rad/s                                        |
| `--robot.max_joint_velocity`   | 1.0                   | 关节速度限幅 rad/s（整体缩放）                          |
| `--robot.action_timeout_s`     | 0.2                   | 超过该时间没有新动作则速度置零                          |
| `--robot.jacobian_damping`     | 0.05                  | 阻尼最小二乘系数，0 为普通伪逆                          |
| `--robot.start_position`       | null                  | 7 个关节角的起始位；null 使用 `panda_py` 的默认起始位   |
| `--robot.use_gripper`          | true                  | 没有 Franka Hand 时设为 false                           |
| `--robot.auto_recover`         | true                  | 触发 reflex 后自动恢复并重启控制器                      |
