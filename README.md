# 2027 年机甲杯机器人对抗赛 · 算法中期考核

[四阶段正面实录（35.10 秒）](01_展示视频与截图/Gazebo_四阶段连续击打.mp4) · [逐发核对表](01_展示视频与截图/Gazebo_逐发命中核对表.csv) · [裁判结果](02_技术文档/docs/images/gz_score.png) · [技术文档](02_技术文档/技术文档.md)

在 [tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim/tree/7cb65610682e4e8ed74bf958864138d2b225c704) 的正式场地里，蓝方云台连续打完了固定靶、随机固定靶、小符和大符。录像这一局 **20 发 20 中，累计 900 分，扣分 0**。四个阶段由裁判自动推进，视觉进程从头到尾只启动了一次。

![变速大符，左边是 Gazebo 正面视角，右边是 OpenCV 源程序，下方是官方计分和裁判日志](02_技术文档/docs/images/gz_big.png)

这张图截自 **29.23 s**。左边看实际灯效，右边看云台相机里程序画的框。左下角 `/score` 显示已经发了 17 球，四阶段分别命中 5、5、5、2 次。右下角 `rune_referee` 刚给第 17 球加了 60 分，累计 720 分。

## 一、四道题看哪里

| 考核内容 | 对应材料 | 主要代码 |
| --- | --- | --- |
| 题 1 · 能量机关灯效识别，10 分 | [20.13 s 原帧](02_技术文档/docs/images/gz_small.png) 同时显示绿色 `ACTIVE` 待激活、青色 `HIT` 已激活和灰色 `inactive` 未亮。红框为预测位置 | [vision.hpp](03_相关代码/include/robomini/vision.hpp)、[view.hpp](03_相关代码/include/robomini/view.hpp) |
| 题 2 · 相机调用与实时显示，10 分 | 独立的 ChArUco 实机测试 [录像](01_展示视频与截图/2027机甲杯_算法考核_题2_相机调用与实时位姿显示.mp4) 和 [截图](01_展示视频与截图/题2_相机调用与实时位姿显示截图.png) | [vision.hpp](03_相关代码/include/robomini/vision.hpp) 里的通用相机入口 `InputMode::CAMERA` |
| 题 3 · 位姿解算与瞄准转角，10 分 | [固定靶原帧](02_技术文档/docs/images/gz_fixed.png) 右窗左上角显示 `PnP Z`、`Yaw`、`Pitch(g/b)`、`t_fly`、`dYaw` 和 `dPitch` | [pose.hpp](03_相关代码/include/robomini/pose.hpp)、[aim.hpp](03_相关代码/include/robomini/aim.hpp)、[solution.hpp](03_相关代码/gazebo/solution.hpp) |
| 题 4 · 仿真四阶段击打，40 分 | [连续录屏](01_展示视频与截图/Gazebo_四阶段连续击打.mp4) 和 [逐发数据](01_展示视频与截图/Gazebo_逐发命中核对表.csv) | [node.cpp](03_相关代码/gazebo/node.cpp)、[predictor.hpp](03_相关代码/include/robomini/predictor.hpp)、[orbit.hpp](03_相关代码/include/robomini/orbit.hpp) |

## 二、录像里的四个阶段

| 阶段与截图 | 成片中可查看的时刻 | 发球 / 命中 | 本阶段加分 | 累计 |
| --- | ---: | ---: | ---: | ---: |
| [固定靶](02_技术文档/docs/images/gz_fixed.png) | 3.53 s | 5 / 5 | 5 × 30 | 150 |
| [随机固定靶](02_技术文档/docs/images/gz_random.png) | 11.47 s | 5 / 5 | 5 × 40 | 350 |
| [匀速小符](02_技术文档/docs/images/gz_small.png) | 20.13 s | 5 / 5 | 5 × 50 | 600 |
| [变速大符](02_技术文档/docs/images/gz_big.png) | 29.23 s | 5 / 5 | 5 × 60 | 900 |

[34.77 s 的计分截图](02_技术文档/docs/images/gz_score.png) 里，`total` 为 900，`mode_hits` 为 `[5, 5, 5, 5]`，`penalty` 为 0，`balls_fired` 为 20。大符打完后裁判自动回到下一轮小符，所以最后一条命中日志里会出现 `mode=small`。表格按每次自动推进前的五次有效命中分段，统计到第四次推进为止。

视频是同一桌面连续录制的 2160×998、30 fps 画面，只裁掉窗口摆放和下一轮比赛。CSV 的时间从视觉程序收到第一帧有效输入开始，按图像时间戳计算。核对某一发时可以按发球序号和累计分查找。

## 三、在 Ubuntu 上复跑 Gazebo

实测环境为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 8.15、OpenCV 4.6、C++17 和 ONNX Runtime 1.32.0。相机由 Gazebo 渲染，YOLO 在 CPU 上推理。先按官方仓库的说明安装仿真依赖，准备好 CMake、OpenCV 开发包、YOLOs-CPP 头文件、ONNX Runtime 的头文件和动态库，以及对应的三分类 ONNX 权重。仓库只附 [类别表](03_相关代码/classes.txt)，类别顺序为 `inactive / active / hit`。

在本仓库根目录打开 Bash。将 `DEPS` 指向仓库外的依赖目录，里面分别放 `include/yolos/yolos.hpp` 及完整头文件树、`ort/include/onnxruntime_cxx_api.h`、`ort/lib/libonnxruntime.so` 及其版本文件、`best.onnx`。以下命令把官方仿真和本次生成的文件放到仓库旁边。

```bash
export REPO="$PWD" DEPS="$PWD/../deps" SIM="$PWD/../robomini_sim"
export RUN="$PWD/../gazebo-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
git clone https://github.com/tianze-dev/robomini_sim.git "$SIM"
git -C "$SIM" checkout 7cb65610682e4e8ed74bf958864138d2b225c704
source /opt/ros/jazzy/setup.bash
bash "$SIM/scripts/build.sh"
source "$SIM/ros2_ws/install/setup.bash"
cmake -S "$REPO/03_相关代码/gazebo" -B "$RUN/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$DEPS;$DEPS/ort"
cmake --build "$RUN/build" -j4
```

继续在同一终端启动官方仿真。看到 Gazebo 场地加载完成后，运行视觉程序。默认使用蓝方、自主控制、无限弹量和自动推进。

```bash
cd "$RUN"
ros2 launch robomini_sim sim.launch.py gui:=true >sim.log 2>&1 &
SIM_PID=$!
# 等待场地加载完成
./build/rune_gazebo "$DEPS/best.onnx" "$REPO/03_相关代码/classes.txt" &
VISION_PID=$!
ros2 topic echo /score --flow-style
```

可在另一个终端进入同一运行目录，用 `tail -f sim.log | grep --line-buffered 'rune_referee\]:'` 看裁判日志。录像中的正面视角用的是 Gazebo 观察相机，位姿 `x y z roll pitch yaw` 为 `0 -0.859 0.979 0 0 1.57079633`。调整观察镜头不影响发射架相机。视觉节点只用 `/camera/image_raw`、`/camera/camera_info` 和 `/gimbal_to_vision`，向 `/vision_to_gimbal` 发绝对角和发球指令。裁判的计分、模式和目标编号都留在观察端。

完成四阶段后按 `Ctrl+C` 停止计分回显，在同一终端停止两个后台进程。等仿真插件写完日志，再用 [export.py](03_相关代码/gazebo/export.py) 核对 `commands.csv`、发射记录与裁判得分。

```bash
kill -INT "$VISION_PID" "$SIM_PID"
wait "$VISION_PID" "$SIM_PID"
python3 "$REPO/03_相关代码/gazebo/export.py" "$RUN" "$RUN"
```

## 四、Windows 上的 Unity 训练记录

早期联调用的是固定高台视角的 Unity 训练场。场景沿用乒乓球物理，裁判状态机取自 `tianze-dev/robomini_sim`，有效击打区采用灯条内缘推算的 `55×55 mm` 训练参数，随机种子为 `2027`。`run.py` 按阶段重置场景并重启视觉进程，保留裁判状态，最后按顺序合成 [23.52 秒的训练录像](01_展示视频与截图/2027机甲杯_算法考核_能量机关识别与四阶段仿真击打展示.mp4)（588 帧，25 fps）。

这次训练合计 **21 发 20 中**。前三阶段各 5 发 5 中，大符 6 发 5 中。[原核对表](01_展示视频与截图/题4_四阶段逐发命中核对表.csv) 里的第 18 发在 19.80 s 射出，19.97 s 擦到 `Component055`，判成 `obstacle`，第 19 发补中。录像 19.28 s 可查看三种灯态和预测框。

### 复跑 Unity 训练场

仓库里不包含 YOLO 模型权重、ONNX Runtime 运行库和 Unity 播放器本体。复跑前先在 PowerShell 里设置以下环境变量（也可直接改 `03_相关代码/paths.py` 和 `03_相关代码/refplayer/build.py`）。

- `ROBOMINI_PROJECT` 指向原本地工程目录（需包含 `include/yolos/yolos.hpp` 和 `output/onnxruntime.dll`。若未设置且 `03_相关代码` 下无 `include/yolos`，`prepare.py` 会直接退出）
- `ROBOMINI_MODEL` 指向 YOLO ONNX 模型（默认指向 `03_相关代码/models/best.onnx`）
- `ROBOMINI_PLAYER` 指向 Unity 播放器目录（默认指向 `03_相关代码/CapturePlayer`）
- `UNITY_DOTNET_SDK` 指向 Unity 自带的 .NET SDK 目录（`refplayer/build.py` 依赖其中的 `sdk/8.0.318`）

配置好依赖后，在仓库根目录运行下面两条 Python 命令。

```powershell
cd 03_相关代码
python -X utf8 prepare.py
python -X utf8 run.py
```

- `prepare.py` 会分别编译本地 Unity 训练场与 `autoaim_learn.exe`。
- `run.py` 跑完后会在终端打印本次生成的日志文件夹名（格式类似 `live-YYYYMMDD-HHMMSS`）。如果需要合成视频并导出逐发核对表，再执行下面的命令，确保 `ffmpeg` 在 PATH 中。

```powershell
python -X utf8 export.py <本次生成的live目录名>
```

### Unity 训练场的适配

`run.py` 在每个阶段启动时指定运动模式，运行中只向视觉进程传图片路径、云台当前角度和余球数。检测用 640×360 图像，四灯条质心 PnP 用 1280×720 原图。固定高台外参和 `45 ms` 系统延迟只用于这套训练场。

`autoaim_learn.cpp` 每帧调用一次 `predictor.step()` 和 `forecastAim()`。画框和发球用同一个 `AimResult`，发送前把偏航转换成 Unity 的右正方向。旋转靶也用同帧五个靶框补充轨道采样，角速度和角加速度只跟踪待激活靶。下发目标角后等一帧（40 ms），确认云台到位且目标仍在视野内才发球。
