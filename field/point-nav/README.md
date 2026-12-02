# Caffeine point-goal field test: FAR + P9

This launcher uses the existing ARM64 P9 image and `~/p9-explore` calibration/clock tools. It adds the previously deployed point-navigation fixes, explicit FAR/local selection, and one speed setting shared by the planner, follower, navigation guard, and optional hardware bridge. It does not rebuild the image or start TARE. The original `plan.sh`, `explore.sh`, and calibration files are retained.

Defaults: forward **0.5 m/s**, lateral **0.5 m/s**, yaw **1.0 rad/s**. Explicit forward speeds up to **0.8 m/s** are supported. These are caps; acceleration, turn alignment, obstacle checks, and goal approach can reduce the actual command. The field copy of the bridge policy permits 0.8 forward; the original exploration policy is unchanged.

**Validation scope:** software regression tests, not a new physical navigation acceptance test. Previous real FAR runs included a goal shifted by 0.978 m, a cleared goal after graph recovery, and a mapping cloud/pose queue outage. This launcher retains the corresponding refusal checks; increasing speed does not repair these failures.

## 下午测试流程（中文）

以下除 SSH、备用传输外，全部在 **`jjbond@caffeine`** 上执行。需要已有 `/home/jjbond/p9-explore` 部署及原镜像。重新登录若提示账号过期，需要等比赛账号/使用时段恢复；这不是导航故障。

### 1. 退出旧控制、关闭旧规划

在旧运动控制终端先按空格，再按 `q`。退出其他遥控程序。

```bash
if docker container inspect p9-explore-live >/dev/null 2>&1; then
  "$HOME/p9-explore/explore.sh" shutdown
fi
if docker container inspect p9-point-plan >/dev/null 2>&1; then
  "$HOME/p9-explore/plan.sh" shutdown
fi
```

这会保存并关闭旧规划，保留已有相机驱动。不要同时开启点目标导航和完整 TARE 流程，它们共用定位与局部规划话题。

### 2. 从 GitHub 获取入口

在已获得本私有仓库访问权限的 Git 环境中：

```bash
git clone --single-branch --branch p9-point-field-20261202 \
  https://github.com/stfhssssy/go2-p9-localization.git \
  "$HOME/p9-point-field-code"
"$HOME/p9-point-field-code/field/point-nav/plan" --help
```

以后更新同一个分支，在旧规划关闭后执行：

```bash
git -C "$HOME/p9-point-field-code" pull --ff-only
```

SSH 到机器人的密钥和 GitHub 私有仓库权限是两件事。如果机器人没有 GitHub 凭证，可以在已登录 GitHub 的 Mac 上执行上述 clone，再从 **Mac** 传输整个 checkout（使用独立新目录，避免覆盖正在运行的版本）：

```bash
scp -r "$HOME/p9-point-field-code" jjbond@caffeine:/home/jjbond/
```

不需要把个人 GitHub token 写进脚本，也不需要重新下载整份 Docker 镜像。克隆源码本身不会安装 ROS 或创建原有 `p9-explore` 部署。

### 3. 起立，然后检查相机

若狗还趴着，用现场原有控制入口起立：

```bash
bash "$HOME/p9-calibration/control-v4.sh" teleop
```

按 `1`，现场确认站稳后按 `q` 退出。**先站稳，再启动新的 SLAM**。此处仅使用原有起立操作，导航入口不自动起立。

在终端 A 查看是否已有相机驱动：

```bash
pgrep -af realsense2_camera_node
```

若已有，保留它；若没有，在终端 A 启动并保持运行：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" camera
```

这里使用原来的 IMU 驱动入口。看到 RealSense 正常启动后再进行下一步；不要同时打开两份 USB 驱动。

### 4. 启动 FAR 全局规划（终端 B）

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" live \
  --planner far --speed 0.5 --yaw 1.0
```

它先测量当前启动周期的时钟偏移，再启动 P9 定位、地图、地形、FAR、局部规划和跟踪器。保持终端运行。没有硬件运动桥时，给目标也不会驱动狗。

不要用旧 `plan.sh live` 代替这条命令：旧入口默认 local-only；旧入口开启 FAR 的写法是 `plan.sh live --far`。

### 5. 打开 RViz、给目标（TurboVNC 终端 C）

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" rviz
```

地图稳定后，在 **2D Goal Pose** 上点击已经观测到的空旷地面。第一目标选约 1–2 米外的可达位置，避开墙角与未知区域。FAR 全局路线、局部规划路线和橙色历史轨迹是不同显示；橙色轨迹不是待执行路线。

在终端 D 检查：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" status
```

给目标后应看到 `planner_mode: far`、`ready: true`、`localized: true`、`far_ready: true`、`route_command_ready: true`，且 `route_fault` 为空。若 `goal` 为空，待输入恢复后重新给点。若 `FAR goal shifted`，先检查点击点和全局终点，不放大 0.30 米容差来强行放行。

### 6. 先检查，再开启运动（终端 D）

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" control
```

默认只读。等到 `INPUTS READY` 后按 `q` 退出。现场观察者准备好后运行：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" control --enable-motion
```

控制桥自动读取本次运行保存的速度参数，不需要重复输入限速。按 `g`，等 StopMove 应答和 `ARMED_WAIT_DEADMAN`，再持续按住小写 `h`。空格停止，`q` 停止退出。每次换目标或发生失效后重新 `g`。保留现场独立停止手段。

如果出现 `operator deadman expired`，表示程序超过约 0.6 秒没收到新的 `h` 输入；检查键盘重复和终端连接。增加速度不会修复这个问题，不用后台自动发送 `h` 代替操作员。

### 7. 不动时留证据，区分三层

在另一个终端执行：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" doctor
```

同时保留控制终端的 `STATE`/`INPUTS` 日志。判断顺序：

| 观察 | 优先检查 |
|---|---|
| `route_command_ready=false`、目标偏移、图不就绪 | FAR 路线与输入；速度上限不起作用 |
| 路线允许执行，但 guarded velocity 为零/很小 | 局部避障、转向对齐、接近目标减速、路径长度 |
| guarded velocity 非零，桥却未 ACTIVE 或 FAULT | 授权、保活、输入过期、其他控制器 |
| 桥 ACTIVE 且持续发送非零请求，但实机仍不走 | 再检查 Sport 响应、实机模式及实际步态；尚不能假定某个最低速度阈值 |

单次 topic 快照只能帮助定位，不能证明一整段时间持续发送。运行目录在启动时打印，包含生成的速度配置、manifest、ROS 日志及定位输出；不要只保存 RViz 截图。

### 8. 做 0.8 m/s 对照，或结束

先在控制终端空格、`q`，然后：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" shutdown
"$HOME/p9-point-field-code/field/point-nav/plan" live \
  --planner far --speed 0.8 --yaw 1.0
```

重新打开 RViz、重新给目标并检查状态，再启动 `control --enable-motion`。重启 SLAM 会重置本轮坐标和目标；地图文件仍保存。用足够长度的空旷路线比较实际速度，近目标的减速可能使两组都达不到上限。

结束时先退出运动桥，再运行：

```bash
"$HOME/p9-point-field-code/field/point-nav/plan" stop
"$HOME/p9-point-field-code/field/point-nav/plan" save
"$HOME/p9-point-field-code/field/point-nav/plan" shutdown
```

若要局部规划对照，在完全关闭 FAR 后使用 `live --planner local --speed 0.5 --yaw 1.0`；不要同时运行两套。局部模式的目标范围另受守卫限制。

## Reproducibility

`defaults/navigation-point.json` preserves the historical point-planning baseline; the launcher writes per-run speed overrides. The field overlay retains measured-terrain filtering, goal/route freshness checks and the shifted-goal latch. Local unknown-space obstacle handling is retained. `provenance.json` identifies the original files; calibration, Point-LIO and FAR binaries are not rebuilt by this field entry.

Run pure software checks without ROS or hardware:

```bash
python3 -m unittest discover -s field/point-nav -p 'test_*.py' -v
```
