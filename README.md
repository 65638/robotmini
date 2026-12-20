# 2027年机甲杯-机器人对抗赛 算法中期考核

仓库地址：`https://github.com/65638/robotmini`

在官方仿真 [tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim/tree/7cb65610682e4e8ed74bf958864138d2b225c704)（蓝方云台、自动推进）里从头到尾一次跑完了四个阶段：固定靶、随机固定靶、匀速小符、变速大符，录制的这一局 **20 发 20 中，900 分，0 扣分**，视觉程序全程没重启，也没读裁判的真值话题。

![变速大符实跑画面](02_技术文档/images/gz_big.png)

上面这张是录像 29.23 s 的画面：左边是 Gazebo 场地视角，右边是云台相机里程序自己画的检测框、拟合圆轨道和预测红框，底下两个终端分别开着 `/score` 和 `rune_referee` 日志（这时刚好打完第 17 发、累计 720 分）。

## 1. 考核题目对照

| 题目 | 分值 | 对应材料 | 主要代码 |
| :--- | :---: | :--- | :--- |
| 题 1：识别能量机关待激活与已激活灯效并标注 | 10 分 | [题1_3_4_Gazebo四阶段连续击打.mp4](01_展示视频与截图/题1_3_4_Gazebo四阶段连续击打.mp4)（20.13 s 截帧见 [gz_small.png](02_技术文档/images/gz_small.png)，同框有绿框 `ACTIVE`、青框 `HIT`、灰框 `inactive` 和红框预测点） | [vision.hpp](03_相关代码/include/robomini/vision.hpp)、[view.hpp](03_相关代码/include/robomini/view.hpp) |
| 题 2：调用相机并实时显示画面 | 10 分 | [题2_相机调用与实时位姿显示.mp4](01_展示视频与截图/题2_相机调用与实时位姿显示.mp4)、[题2_相机调用与实时位姿显示截图.png](01_展示视频与截图/题2_相机调用与实时位姿显示截图.png)（独立实机 ChArUco 相机测试） | [vision.hpp](03_相关代码/include/robomini/vision.hpp)（`InputMode::CAMERA`） |
| 题 3：解算待激活靶位姿并计算枪管瞄准转角 | 10 分 | [题1_3_4_Gazebo四阶段连续击打.mp4](01_展示视频与截图/题1_3_4_Gazebo四阶段连续击打.mp4)（截帧见 [gz_fixed.png](02_技术文档/images/gz_fixed.png)，右窗左上角实时显示 `PnP Z`、`Yaw`、`Pitch(g/b)`、`t_fly` 和相对转角 `dYaw / dPitch`） | [pose.hpp](03_相关代码/include/robomini/pose.hpp)、[aim.hpp](03_相关代码/include/robomini/aim.hpp)、[solution.hpp](03_相关代码/gazebo/solution.hpp) |
| 题 4：部署到仿真环境完成四阶段击打 | 40 分 | [题1_3_4_Gazebo四阶段连续击打.mp4](01_展示视频与截图/题1_3_4_Gazebo四阶段连续击打.mp4)、[题4_Gazebo逐发命中核对表.csv](01_展示视频与截图/题4_Gazebo逐发命中核对表.csv)、[结算截图](02_技术文档/images/gz_score.png) | [node.cpp](03_相关代码/gazebo/node.cpp)、[predictor.hpp](03_相关代码/include/robomini/predictor.hpp)、[orbit.hpp](03_相关代码/include/robomini/orbit.hpp) |

### 四阶段成绩汇总（总时长 35.10 s）

| 阶段 | 录像中对应时刻 | 发球 / 命中 | 得分 | 累计 |
| :--- | :---: | :---: | :---: | :---: |
| 固定靶（[截图](02_技术文档/images/gz_fixed.png)） | 3.53 s | 5 / 5 | 5 × 30 | 150 |
| 随机固定靶（[截图](02_技术文档/images/gz_random.png)） | 11.47 s | 5 / 5 | 5 × 40 | 350 |
| 匀速小符（[截图](02_技术文档/images/gz_small.png)） | 20.13 s | 5 / 5 | 5 × 50 | 600 |
| 变速大符（[截图](02_技术文档/images/gz_big.png)） | 29.23 s | 5 / 5 | 5 × 60 | 900 |

结算时刻（34.77 s，见 [gz_score.png](02_技术文档/images/gz_score.png)）可以看到 `total: 900`、`mode_hits: [5, 5, 5, 5]`、`penalty: 0`、`balls_fired: 20`。大符打完第 20 球后裁判会自动切回下一轮小符，所以终端最后一行日志里会显示 `mode=small`。视频是 2160×998、30 fps 连续录屏，只裁掉了开局摆窗口和下一轮的内容；CSV 里的时间按视觉程序收到第一帧图像开始算，核对某一发可以直接按发球序号和累计分对应。

## 2. 目录结构

```text
.
├── README.md                                        # 当前说明文件
├── 01_展示视频与截图/
│   ├── 题1_3_4_Gazebo四阶段连续击打.mp4             # 官方 Gazebo 四阶段连续击打主录像（20 发 20 中，900 分）
│   ├── 题4_Gazebo逐发命中核对表.csv                 # 20 发逐发时间、模式、深度、角度与裁判得分核对表
│   ├── 题2_相机调用与实时位姿显示.mp4               # 题 2 实机相机调用录像
│   ├── 题2_相机调用与实时位姿显示截图.png           # 题 2 实机相机调用截图
│   └── 早期Unity联调记录/                           # 接 Gazebo 前在 Windows 本机 Unity 跑的备份（21 发 20 中）
├── 02_技术文档/
│   ├── 技术文档.md                                  # 算法原理、模块结构、踩坑记录和后续实车计划
│   └── images/                                      # Gazebo 实跑截图与早期离线回测截图
└── 03_相关代码/
    ├── include/robomini/                            # 10 个核心自瞄算法头文件（Header-Only，两套入口共用）
    ├── gazebo/                                      # 官方 ROS 2 + Gazebo 节点（CMakeLists.txt、node.cpp、solution.hpp、export.py）
    ├── autoaim_learn.cpp                            # 离线视频 / 实机相机调试入口
    ├── classes.txt                                  # YOLO 三分类标签（inactive / active / hit）
    └── unity_legacy/                                # 早期 Windows Unity 训练场联调脚本与桥接备份
```

## 3. Ubuntu 下复跑 Gazebo

实测环境是 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic 8.15 + OpenCV 4.6 + ONNX Runtime 1.32.0（CPU 推理）。仓库里没有带模型权重和第三方库，复跑前准备一个外部目录 `DEPS`，里面放好 `include/yolos/yolos.hpp` 头文件、`ort/include/onnxruntime_cxx_api.h`、`ort/lib/libonnxruntime.so*` 和三分类模型 `best.onnx`。

在仓库根目录打开终端编译：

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

接着启动仿真和视觉节点（等 Gazebo 场地加载完再起 `rune_gazebo`）：

```bash
cd "$RUN"
ros2 launch robomini_sim sim.launch.py gui:=true >sim.log 2>&1 &
SIM_PID=$!
./build/rune_gazebo "$DEPS/best.onnx" "$REPO/03_相关代码/classes.txt" &
VISION_PID=$!
ros2 topic echo /score --flow-style
```

另一个终端里可以跑 `tail -f sim.log | grep --line-buffered 'rune_referee\]:'` 看裁判输出。视觉节点只订阅 `/camera/image_raw`、`/camera/camera_info` 和 `/gimbal_to_vision`，往 `/vision_to_gimbal` 发绝对角和发球命令，不读裁判计分、模式或目标编号。打完四阶段后按 `Ctrl+C` 停掉计分回显，收尾并导出逐发核对表：

```bash
kill -INT "$VISION_PID" "$SIM_PID"
wait "$VISION_PID" "$SIM_PID"
python3 "$REPO/03_相关代码/gazebo/export.py" "$RUN" "$RUN"
```

## 4. 早期 Windows Unity 联调备份

在把程序搬到 Ubuntu 跑官方 Gazebo 之前，先在 Windows 本机用固定高台视角的 Unity 训练场（接 `tianze-dev/robomini_sim` 裁判状态机）联调过一轮，当时打出了 21 发 20 中（大符第 18 发擦碰遮挡，第 19 发补中）。这部分的录像、逐发 CSV 和脚本都挪进了 `01_展示视频与截图/早期Unity联调记录/` 和 `03_相关代码/unity_legacy/` 留作开发过程备份。如果想在 Windows 下复跑这套旧训练场，先按 `03_相关代码/unity_legacy/paths.py` 和 `refplayer/build.py` 配好 `ROBOMINI_PROJECT`、`ROBOMINI_MODEL`、`ROBOMINI_PLAYER`、`UNITY_DOTNET_SDK`，再进 `03_相关代码/unity_legacy/` 依次运行 `python -X utf8 prepare.py` 和 `python -X utf8 run.py` 即可。
