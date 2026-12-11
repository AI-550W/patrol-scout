# PatrolScout · 室内巡检机器人（v1.0.1）

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange.svg)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)](https://www.python.org/)

> 给一张户型图，说一句「先去卫生间，再去厨房，最后去阳台」，小车就在 3D 房子里自己走过去。

一个可以 30 分钟跑起来的具身智能入门 Demo：**自然语言 → 地图 → 路径规划 → 速度控制 → 仿真小车**，全链路纯 Python + ROS 2 + Gazebo，不需要训练任何模型。
![Uploading image.png…]()

`scout` 是侦察兵，也是「出去探」这个动作。**v1.0.1 只会「认路 + 走过去」**——激光雷达、VLM、真实底盘都在后面逐步加，所以名字不带「新」，版本号带。版本演进见 [CHANGELOG.md](CHANGELOG.md)。

<!-- 建议在 GitHub 仓库首页替换成你自己录的 GIF，录制与转 GIF 方法见 docs/record-demo.md -->
![户型俯视图](<img width="480" height="253" alt="b1fb48ea2ffc4980875e03c71df1f9e5 gif~tplv-a9rns2rl98-image" src="https://github.com/user-attachments/assets/ec417e75-5b59-40f4-810a-46158d350fb7" />
)

---

## 这个 Demo 做了什么

| 输入 | 过程 | 输出 |
|---|---|---|
| 一张户型图（`house.png`） | 自动识别墙体，生成 20×25 栅格地图 | `map.json` |
| 一句自然语言（中文） | 规则 / LLM 解析成任务序列：客厅 → 厨房 → 阳台 | 目标点列表 |
| 目标点列表 | A\* 全局规划 + Pure Pursuit 跟踪（20 Hz 闭环） | `/cmd_vel` 速度指令 |
| 速度指令 | Gazebo 差速轮模型执行，物理引擎算真实位姿 | 小车在 3D 房子里跑起来 |

四种跑法，按「想干什么」挑一个就行：

| 模式 | 命令 | 需要什么 | 适合 |
|---|---|---|---|
| **一页式网页（推荐）** | `bash webapp/run_webapp.sh` → 浏览器开 `localhost:8000` | WSL2 + ROS 2 Jazzy + Gazebo | 上传户型图 → 网页下发指令 → 看小车跑，一条链路走完 |
| Gazebo + ROS 2 命令行 | `bash gazebo/run_gazebo.sh`，另开终端 `bash gazebo/run_nav.sh "指令"` | 同上 | 想看清每个环节、改代码调试 |
| 浏览器 3D（无需 ROS） | `run_3d.bat` | 只要浏览器 | 快速看效果、给同事演示 |
| 2D 卡通仿真 | `run_patrol.bat` | 只要 Python | 5 秒看懂导航闭环 |

> 只要 Gazebo 的窗口画面，不需要网页：用第二行的命令行方式，最轻。

---

## 为什么是 Gazebo + ROS 2

先澄清一个最容易搞错的点：**这个 Demo 的「大脑」是 `patrol_nav.py`，不是 ROS 2。**

| 角色 | 是谁 | 干什么 |
|---|---|---|
| **大脑** | `patrol_nav.py`（一个跑在 ROS 2 里的节点） | 拆任务、A\* 找路、Pure Pursuit 算「多快、转多少」 |
| **邮局** | ROS 2 + `ros_gz_bridge` | 只搬话题，一个字都不决策 |
| **世界** | Gazebo Harmonic | DiffDrive + DART 物理，算出真实位姿 |

打个比方：**导航代码是写信的人，ROS 2 是邮局，Gazebo 是收信后真的去干活的场地。** 邮局不参与你想写什么，但换一个邮局（仿真换真机）不用重写信。

一句话：**Gazebo 负责「世界」，ROS 2 负责「通信」。**

- 纯 Gazebo 也能发速度指令，但它的接口是 gz-transport，换一台真车就得重写一遍代码；
- 接上 ROS 2 后，导航代码只认 `/odom`（我在哪）和 `/cmd_vel`（怎么走）两个话题——**仿真和真机用的是同一套话题名**，改后端不用改算法；
- 两者之间由 `ros_gz_bridge` 做双向翻译，这就是本仓库 `gazebo/bridge.yaml` 的全部作用。

```
┌ patrol_nav.py：决策大脑 ─────────────────────────────────┐
│ 拆任务 > A* 找路 > Pure Pursuit 跟踪 > 发 /cmd_vel       │
│ ↑ /odom（兜底）        ↑ /robot_pose（物理真值）         │
└──────────────────────┬───────────────────────────────────┘
                       │ ros_gz_bridge ── ROS 2 只搬话题、不做决策
┌──────────────────────▼───────────────────────────────────┐
│ Gazebo Harmonic：世界                                    │
│ DiffDrive 插件把 (v,w) 拆成左右轮转速                    │
│ DART 物理引擎让撞墙真的会停                              │
│ 回传 /robot_pose（真值）、/odom、/clock                  │
└──────────────────────────────────────────────────────────┘
```

![分层架构](docs/images/arch_gazebo_ros2.png)

> 更详细的组件与数据流说明见 [docs/architecture.md](docs/architecture.md)。

---

## 快速开始

### 0. 最短路径：一页式网页（推荐，实测跑通）

环境：**WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**。这三个的装法见 [docs/setup-wsl-ros2.md](docs/setup-wsl-ros2.md)，装完再往下走。

在 **WSL 的 Ubuntu 终端**里按顺序敲（不是 Windows 的 PowerShell / cmd）：

```bash
# ① 进仓库。WSL 里访问 Windows 的 D 盘是 /mnt/d，换成你自己的路径
cd /mnt/d/patrol-scout

# ② 首次运行：装户型图识别依赖（幂等，装过会自动跳过）
bash webapp/setup_deps.sh

# ③ 清掉上次没退干净的仿真进程（第一次运行可以跳过）
pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f patrol_nav

# ④ 启动网页服务
bash webapp/run_webapp.sh
```

终端打出 `PatrolScout v1.0.1 · 户型图 → 3D 巡检` 和 `打开 http://localhost:8000` 就说明起来了。

**接下来在 Windows 浏览器里开 `http://localhost:8000`**（Windows 和 WSL 共用 localhost，不用在 WSL 里装浏览器），页面上三步：

1. 上传 `house.png` → 等几秒出栅格地图，识别不准就点格子改（涂墙 / 擦除 / 挪房间 / 增删房间）
2. 点「打开 Gazebo」→ 桌面会弹出 Gazebo 窗口（**它是独立窗口，不能嵌进网页**）
3. 输入「先去卫生间，再去厨房，最后去阳台」→ 点「开始巡检」→ 小车跑起来

**换一条指令再点一次就行，Gazebo 不会关**；只有你改了地图，才会重建场景并重启 Gazebo。

停止服务：终端里 `Ctrl+C`。端口被占就换一个：`bash webapp/run_webapp.sh --port 8080`。

跑不起来先看这三条（完整清单在 [docs/troubleshooting.md](docs/troubleshooting.md)）：

| 现象 | 原因 | 怎么办 |
|---|---|---|
| 脚本报 `$'\r': command not found` | 脚本被转成了 Windows 换行（CRLF） | 见排错第 8 条，一行 `sed` 修好 |
| 页面一直「未检测到 Gazebo」/ 播放暂停乱跳 | 上次的 `gz sim`、`parameter_bridge` 没退干净 | 重跑上面第 ③ 行 |
| 上传提示缺 `rapidocr` | 只影响自动认房间名，不影响墙体 | 网页第二步手动「新增」房间名即可 |

---

### A. 零依赖：2D 仿真（Windows / macOS / Linux 都行）

```bash
pip install -r requirements.txt
python patrol.py --offline            # 关键词解析，不需要 API Key
python patrol.py --offline --no-window # 只要日志，最快验证
```

### B. 浏览器 3D

```bash
python gen_web3d.py     # map.json → web3d/scene_data.js
# 然后直接双击 web3d/index.html（或 run_3d.bat）
```

### C. Gazebo + ROS 2（主线）

环境：**WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**。完整步骤见 [docs/setup-wsl-ros2.md](docs/setup-wsl-ros2.md)，浓缩版：

```bash
# 1) 装 ROS 2 Jazzy 与 ros_gz（略，见文档）
sudo apt install ros-jazzy-ros-gz

# 2) 生成 3D 世界（改过 map.json 才需要重跑；仓库已带一份现成的 house.sdf）
python3 gazebo/gen_gazebo_world.py

# 3) 终端一：启动 Gazebo
bash gazebo/run_gazebo.sh

# 4) 终端二：说一句话，让车开
bash gazebo/run_nav.sh "先去卫生间，再去厨房，最后去阳台"
```

看到红色小车在房子里跑起来，就到了。

**视角操作**：开局是默认视角，鼠标左键拖动旋转、滚轮缩放。想看小车，在左侧 Entity Tree 里 **右键 `patrol_robot` → Follow**。

**常用辅助脚本**：

| 脚本 | 作用 |
|---|---|
| `gazebo/diag.sh` | 体检：进程 / 话题 / 仿真时钟 / 频率，跑不动先跑它 |
| `gazebo/test_move.sh` | 只测「车到底动不动」，分步给结论 |
| `gazebo/restart_clean.sh` | 清残留进程 → 重新生成 → 重启 Gazebo |

### D. 一页式网页：背后的实现细节

跑法就是上面第 **0** 节那四条命令，这里只补它内部怎么做的，以及为什么换指令不用重启仿真。

一条命令把「上传户型图 → 校对地图 → 打开 Gazebo → 说话开车」串到一个页面里：

```bash
bash webapp/run_webapp.sh          # Ubuntu / WSL 里执行
# Windows 浏览器打开 http://localhost:8000
```

页面上三步：

1. **上传户型图** → 自动识别墙体与房间名，右边可直接改格子（涂墙 / 擦除 / 挪房间 / 增删房间）
2. **打开 Gazebo** → 后端重建场景并拉起 Gazebo 窗口（**窗口是独立的，不能嵌进网页**）
3. **输入一句话 → 开始巡检** → 车开始跑；**改完指令再点一次即可，Gazebo 不关**

背后的关键设计：**Gazebo 进程与 `ros_gz_bridge` 常驻，只有导航节点按任务起停**。所以换指令不会重启仿真（省 15 秒），也不会重复经历 DDS 重新发现（这正是以前「第二条任务必失败」的原因）。只有**地图变了**才会重建 SDF 并重启 Gazebo —— 墙体位置写死在 SDF 里，这一点绕不开。

网页里的 3D 是「位姿镜像」（订阅 `/robot_pose` 后自己画），真实画面看 Gazebo 窗口。

### 识别依赖（装不装都能跑）

```bash
bash webapp/setup_deps.sh          # 一次装齐，幂等
```

| 依赖 | 缺了会怎样 |
|---|---|
| `python3-opencv` | 墙体识别不可用（只能手画），要先装 |
| `rapidocr-onnxruntime` | **不影响跑**：房间名不自动识别，网页第二步输入名字点「新增」再点一格即可 |

`setup_deps.sh` 会依次尝试默认源 / 清华镜像、带不带 `--break-system-packages`，都失败也只给提示、不中断。

想只看界面、不装 ROS：`python3 webapp/mock_server.py`（纯模拟，不跑物理）。

---

## 目录结构

```
patrol-scout/
├── config.json                  # 房间名、栅格列数、默认指令
├── house.png                    # 户型图原图
├── map.json                     # 栅格地图（自动生成，可手工微调）
│
├── auto_map.py                  # 户型图 → 自动提取墙体 + OCR 房间名
├── map_builder.py               # 手工标注工具（鼠标点墙 / 标房间）
├── grid_map.py                  # 栅格、坐标换算、A* 寻路
├── navigation.py                # Pure Pursuit 跟踪控制
├── robot_base.py                # 机器人抽象接口（换后端只改这里）
├── sim_robot.py                 # 后端①：差分轮运动学（2D）
├── ros2_robot.py                # 后端②：ROS 2（/odom + /cmd_vel）
├── patrol.py                    # 2D 主流程：解析 → 任务 → 导航 → 日志
│
├── gen_web3d.py                 # map.json → 浏览器 3D 场景数据
├── web3d/                       # 浏览器 3D 前端（Three.js）
│
├── webapp/                      # 一页式 Demo（上传 → 建图 → 开 Gazebo → 巡检）
│   ├── run_webapp.sh            # 启动（source ROS + 依赖自检）
│   ├── setup_deps.sh            # 一次装齐识别依赖（opencv / rapidocr，幂等）
│   ├── server.py                # 后端：管地图/Gazebo/bridge/导航 + 位姿流（SSE）
│   ├── mock_server.py           # 无 ROS 的界面预览（不跑物理，只走 HTTP）
│   └── static/
│       ├── index.html           # 三步一页：上传 / 校对 / 巡检
│       ├── sim3d.js             # three.js 场景 + 位姿镜像
│       └── three.min.js         # three.js 本地副本（与 web3d/ 同名文件相同）
│
├── gazebo/
│   ├── gen_gazebo_world.py      # map.json → house.sdf（墙/地板/房间牌/小车）
│   ├── make_labels.py           # 生成中文房间标牌贴图（可选）
│   ├── house.sdf                # 生成好的 3D 世界，可直接加载
│   ├── labels/                  # 标牌贴图资产
│   ├── bridge.yaml              # ROS 2 ↔ Gazebo 话题桥（4 条通道）
│   ├── patrol_nav.py            # Gazebo 版导航：定位/规划/控制/撞墙脱困
│   ├── run_gazebo.sh            # 启动 Gazebo（软件渲染回退已内置）
│   ├── run_nav.sh               # 一句话指令 → 开跑
│   ├── diag.sh                  # 链路诊断
│   ├── test_move.sh             # 运动自检
│   └── restart_clean.sh         # 一键清场重启
│
└── docs/                        # 架构 / 环境搭建 / 录屏 / 排错记录
```

---

## 关键设计

**1. 算法与后端解耦**

所有上层代码只依赖 `RobotBase` 三个方法：`get_pose()` 读位姿、`set_velocity(v, w)` 发速度、`step(dt)` 推进一周期。仿真后端用运动学实现，ROS 2 后端用话题实现，所以 `navigation.py` 在仿真和真机上逐字相同。

**2. 定位分两路，优先用真值**

- `/robot_pose`：Gazebo 物理引擎给出的**真实位姿**（ground truth），首选；
- `/odom`：轮式里程计，作为兜底；首帧会做锚点标定，避免第二条任务从原点重新算。

注意：**本 Demo 没有 SLAM**，位置直接来自仿真真值。真机上必须换成轮速+IMU 融合、或 SLAM / AMCL——这也是接真机时唯一「算法层不通用」的地方。

**3. 时间必须用仿真时钟**

不桥接 `/clock` 时，ROS 侧按现实时间跑，仿真里 RTF≈0.3，表现为「该转 90° 只转了 27°」，车斜着冲出走廊。`bridge.yaml` 里的 `/clock` 映射不是可选项。

**4. 撞墙要能自己脱困**

`patrol_nav.py` 里有卡住检测：连续 16 个控制周期「有速度指令但位移 < 2 cm」判定为撞墙，随后倒车 + 转向 + 重新规划。没有这段，车会顶着墙一直推到超时。

---

## 换成你自己的户型图

1. 把平面图存成 `house.png`（正向朝上，墙线清晰）；
2. `python auto_map.py house.png` — 自动提取墙体、OCR 房间名，生成 `map.json`；
3. 识别不准就 `python map_builder.py house.png` 手工修格子（左键切墙/空地，右键标房间，Enter 保存）；
4. 重新生成 3D 世界：`python gazebo/gen_gazebo_world.py`；
5. 想换房间中文牌：`python gazebo/make_labels.py` 后重跑第 4 步。

`config.json` 里可改栅格列数（越大越精细）、每格米数、默认指令。

---

## 常见问题

**Q：为什么不用 Nav2？**
Nav2 是完整导航栈，但配置成本高。这个 Demo 用 200 行 A\* + Pure Pursuit 把闭环讲清楚；需要动态避障、多传感器融合时再迁移到 Nav2，`RobotBase` 接口不用动。

**Q：车不动 / 界面发橙 / 第二条任务失败？**
这些都踩过，原因和改法逐条写在 **[docs/troubleshooting.md](docs/troubleshooting.md)**（关节 effort 为 0、零穿透、差速车缺支点、自定义 `<gui>` 覆盖默认插件、`/clock` 未桥导致按真实时间积分等 11 条）。

**Q：WSL 里 Gazebo 黑屏 / 卡顿？**
`run_gazebo.sh` 已设 `LIBGL_ALWAYS_SOFTWARE=1` 走软件渲染。核显机器 RTF 会低于 1，属于正常，导航按仿真时间走，不影响正确性。

**Q：上传后提示「房间名没认出来 / 缺 rapidocr」？**
不影响往下走：房间名本来就是可选的。在第二步右侧输入房间名 → 点「新增」→ 图上点一格即可，指令里就能用这些名字。想让它自动认：`bash webapp/setup_deps.sh`，装完重新上传一次（首次要下 ~100MB 模型）。

**Q：一定要装 ROS 2 才能跑吗？**
不。只想看效果，模式 A / B 只要 Python + 浏览器。ROS 2 是为了「换真机不改代码」这件事。

**Q：支持动态障碍物吗？**
当前只做静态栅格规划。路上突然放个箱子，小车不会绕，靠撞墙检测停车脱困。要真正避障需要激光雷达 + 局部规划（见下）。

---

## 后续要做的

- [ ] 接激光雷达 `/scan` + 局部避障（DWA / TEB），处理动态障碍
- [ ] 用 SLAM（slam_toolbox / Cartographer）替代 ground truth 定位
- [ ] 接 VLM：摄像头画面 → 多模态模型判断「这是不是厨房、地面有没有水渍」
- [ ] 巡检结果回传（拍照存证 + 生成巡检报告）
- [ ] 迁到 Nav2，跑通真实底盘

---

## License

[MIT](LICENSE)
