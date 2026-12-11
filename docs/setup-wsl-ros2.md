# 环境搭建：Windows → WSL2 → Ubuntu 24.04 → ROS 2 Jazzy → Gazebo Harmonic

全程不需要装双系统、不需要虚拟机软件。Windows 10（2004 以上）/ Windows 11 都能做。

## 0. 先确认三件事

- 磁盘剩余 ≥ 20 GB（ROS 2 桌面版 + Gazebo 大约占 4–6 GB，留余量）
- 内存 ≥ 8 GB（WSL 默认可用一半；16 GB 更舒服）
- 能连 packages.ros.org（国内网络慢的话先配 apt 镜像，见第 5 节）

## 1. 安装 WSL2 + Ubuntu 24.04

以**管理员身份**打开 PowerShell：

```powershell
wsl --install -d Ubuntu-24.04
```

Windows 11 一条命令搞定；Windows 10 若提示不支持，先执行 `wsl --update`，再重试。

重启后会自动打开 Ubuntu 终端，让你设置 Linux 用户名和密码（密码输入时不显示，正常）。记住这个密码，`sudo` 要用。

验证：另开 PowerShell 执行 `wsl -l -v`，应看到 `Ubuntu-24.04  Running  2`（版本必须是 2）。

> 常用命令：`wsl` 进入默认发行版；`wsl --shutdown` 关掉整个 WSL（改配置后要执行）；`explorer.exe .` 在 Linux 目录里打开 Windows 资源管理器。

## 2. 更新系统

在 Ubuntu 终端里：

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release software-properties-common
```

## 3. 安装 ROS 2 Jazzy

Jazzy 是 ROS 2 的 LTS 版本，对应 Ubuntu 24.04，官方支持到 2029 年。

```bash
# 1) 允许 universe 仓库
sudo add-apt-repository universe -y

# 2) 添加 ROS 2 软件源密钥
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

# 3) 添加软件源
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
| sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 4) 安装桌面版（含 rviz2、demo 节点）
sudo apt update
sudo apt install -y ros-jazzy-desktop

# 5) 每次开终端自动加载环境
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

验证：

```bash
ros2 topic list        # 能打出 /rosout /parameter_events 就成功
```

## 4. 安装 Gazebo Harmonic 与 ros_gz 桥

Jazzy 的官方搭档就是 Gazebo Harmonic（gz-sim 8）。**不要**去装 Gazebo Classic（11），两者 API 完全不同。

```bash
sudo apt install -y ros-jazzy-ros-gz
```

检查命令行工具在不在：

```bash
gz sim --versions       # 应输出 8.x.x
```

如果提示 `gz: command not found`，说明只装了库没装命令行，补一个：

```bash
sudo apt install -y gz-harmonic
```

（若这个包找不到，需要先加 OSRF 源：）

```bash
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
| sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install -y gz-harmonic
```

验证图形界面能不能出来：

```bash
gz sim shapes.sdf
```

能弹出带地面和几个几何体的窗口就对了（关掉它）。

## 5. 国内网络加速（可选）

apt 慢的话换清华源：

```bash
sudo sed -i 's|http://archive.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g; \
s|http://security.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
/etc/apt/sources.list.d/ubuntu.sources
sudo apt update
```

ROS 2 的源也在国外，装 `ros-jazzy-desktop` 前可以一起换（第 3 节写完 `ros2.list` 之后执行）：

```bash
sudo sed -i 's|packages.ros.org|mirrors.tuna.tsinghua.edu.cn|g' /etc/apt/sources.list.d/ros2.list
sudo apt update
```

pip 慢的话：

```bash
pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
```

## 6. 图形界面（WSLg）

Windows 11 自带 WSLg，Gazebo 窗口会像普通 Windows 程序一样弹出来，`echo $DISPLAY` 应有值（形如 `:0`）。

Windows 10 没有 WSLg，需要装 X Server（VcXsrv 或 X410），并在 `~/.bashrc` 里设：

```bash
export DISPLAY=$(grep nameserver /etc/resolv.conf | awk '{print $2}'):0
```

## 7. 跑本仓库

```bash
cd /mnt/d/你的路径/patrol-scout     # 仓库所在的 Windows 盘

python3 gazebo/gen_gazebo_world.py         # 生成 3D 世界（仓库已带 house.sdf，可跳过）

# 终端一
bash gazebo/run_gazebo.sh

# 终端二（等 Gazebo 窗口出来再执行）
bash gazebo/run_nav.sh "先去卫生间，再去厨房，最后去阳台"
```

第一次跑不起来，按顺序查：

1. `bash gazebo/diag.sh` — 看进程、话题、仿真时钟是否正常；
2. `bash gazebo/test_move.sh` — 判断是不是「车根本不动」；
3. `bash gazebo/restart_clean.sh` — 清掉残留进程重来（Gazebo 关窗不彻底时最常见）。

## 8. 核显 / 虚拟机性能

软件渲染（`LIBGL_ALWAYS_SOFTWARE=1`，`run_gazebo.sh` 已默认开启）能跑，但 RTF（实时因子）常低于 1，画面会觉得「车走得慢」。

- 这是**仿真慢**，不是算法慢：导航按 `/clock` 仿真时间计时，结果依然正确；
- 想快一点：`.wslconfig` 里给 WSL 多分内存和 CPU：

```ini
# 放在 C:\Users\<你的用户名>\.wslconfig
[wsl2]
memory=8GB
processors=4
```

改完执行 `wsl --shutdown` 再进。
