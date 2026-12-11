# 排错记录

这个 Demo 从「能跑」到「稳定跑」踩过的坑，按现象索引。每条都写了**原因**和**改法**，改法都已落在本仓库代码里。

先跑体检：

```bash
bash gazebo/diag.sh        # 进程 / 话题 / 仿真时钟 / 频率
```

---

## 1. 小车完全不动，但里程计在涨

**三个独立原因叠在一起**，少修一个都不动：

| 原因 | 现象 | 改法 |
|---|---|---|
| 关节 `<limit>` 只写了 `<lower>/<upper>`，没写 `<effort>` | 默认 effort=0 → 力矩恒为 0 → 关节被锁死，**不报任何错** | 补 `<effort>50</effort><velocity>50</velocity>` |
| 轮子碰撞体底部与地面 z 完全相同（零穿透） | DART 不产生接触力 → 轮子空转，`/odom` 涨、车不动 | 整车 z 降到留 5 mm 穿透 |
| 差速两轮车只有两个轮子接地 | 绕 X 轴不稳定平衡 → 车头栽地、轮子悬空 | 前后各加一个 caster 支撑球 |

**怎么区分「轮子转但车不动」和「轮子根本不转」**：

```bash
bash gazebo/test_move.sh    # 发 0.3 m/s，对比前后里程计与位姿
```

- 里程计涨、位姿不变 → 空转，查穿透与摩擦（`mu`/`mu2`）
- 里程计也不动 → 关节锁死，查 `<effort>`
- 位姿里 pitch 明显非零 → 车头栽地，查 caster

---

## 2. Gazebo 界面发橙、鼠标拖不动、滚轮不能缩放

**原因**：world 里写了一段自定义 `<gui>`。它会**整体替换**默认 `gui.config`，默认配置里的插件（ViewAngle、相机初始位姿等）全部丢失；软件渲染下 OGRE 还会出现渲染异常（泛橙）。

**改法**：<b>把整个 `<gui>` 块删掉</b>，完全交给官方默认。

这条有个反直觉的推论：**只要你自定义了 `<gui>`，`gz service -l | grep move_to` 就会一条都没有**——不是插件坏了，是插件压根没被加载。曾经为了"自动切视角"折腾很久，根因就在这里。

---

## 3. 地图像蒙了一层灰、立体感消失

**原因**：为了让画面不刺眼删掉了所有 `<light>`，场景变成零光源，只靠 `<scene><ambient>` 均匀打亮 → 所有面同亮度，阴影消失。

**改法**：加一盏主方向光 + 一盏反向补光，ambient 降到 0.35 左右：

```xml
<light type="directional" name="sun"> ... diffuse 0.95, direction -0.35 0.25 -0.90 ... </light>
<light type="directional" name="fill"> ... diffuse 0.35 ... </light>
<scene><ambient>0.35 0.35 0.35 1</ambient></scene>
```

> 注意：软件渲染（WSL + llvmpipe）下开 `cast_shadows` 会让帧率掉得很厉害，默认关掉。

---

## 4. 地图上下颠倒

**不是镜像 bug**。默认相机从 -Y 一侧朝 +Y 看，而地图 y 轴向下为正，视觉上就成了上下反。

**改法**：菜单 **View → Top** 切俯视；需要固定俯视就在 `gen_gazebo_world.py` 里按需设置相机（注意 Harmonic 里 `<gui><camera><pose>` 不生效，要写 `MinimalScene` 的 `<camera_pose>`）。

---

## 5. 第一条任务正常，第二条任务必失败（退出码 2）

**两个原因叠加**：

1. 旧 `run_nav.sh` **每条指令重新起一次 `ros_gz_bridge`**。DDS 的发布者/订阅者发现还没收敛，导航节点等不到首帧位姿，直接退出。
2. 准入检查用 `ros2 topic info`（会阻塞，能等到发布者），而节点内部用 `rclpy.get_publishers_info_by_topic()`（**不阻塞**，节点刚建时必然返回 0）→ 两边结论相反。

**改法**：

- Gazebo 与 bridge **常驻**，只按任务起停导航节点（`webapp/server.py` 就是这么做的）
- 准入检查改成「5 秒内收到任意一帧 `/robot_pose` 或 `/odom` 就放行」，一帧都没有才退出

---

## 6. 话题显示有发布者，但一直接不到数据（0 Hz）

**原因**：`SceneBroadcaster` 只发 `/world/<world>/pose/info`、`/dynamic_pose/info` 这类汇总话题，**不会**为每个模型单独生成 `/world/<w>/model/<name>/pose`。在 `bridge.yaml` 里映射一个不存在的话题，bridge 会先把 ROS 发布者建起来，然后永远等不到数据——看起来"通了"，其实是空的。

**改法**：在模型上挂 `gz-sim-pose-publisher-system` 插件，显式指定话题名：

```xml
<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
  <publish_link_pose>false</publish_link_pose>
  <publish_model_pose>true</publish_model_pose>
  <use_pose_vector_msg>false</use_pose_vector_msg>
  <topic>/patrol_robot_pose</topic>
  <update_frequency>50</update_frequency>
</plugin>
```

再在 `bridge.yaml` 里把它桥成 ROS 的 `/robot_pose`。

---

## 7. 车斜着冲出走廊、到达判定和实际位置对不上

**原因**：航位推算按 wall time（真实时间）积分，但 WSL 软件渲染下 `real_time_factor ≈ 0.3`，`/clock` 又没桥到 ROS → "该转 90°"实际只转了 27°，然后就斜着走。

**改法**：`bridge.yaml` 加 `/clock`（Gazebo → ROS），导航按**仿真时间**积分；`/odom` 首帧读 `/tmp/patrol_last_pose.json` 锚点做标定，避免第二条任务从原点重新算。

---

## 8. WSL 里 `bash: $'\r': command not found`，接着 `cd: .../r/..: No such file`

典型输出（跑 `bash webapp/run_webapp.sh` 时）：

```
webapp/run_webapp.sh: line 12: $'\r': command not found
webapp/run_webapp.sh: line 14: cd: $'/mnt/d/.../webapp\r/..': No such file or directory
: numeric argument required
```

**原因**：脚本是 Windows 换行（CRLF）。WSL 的 bash 会把行尾那个 `\r` 当成字符，于是 `$(cd "$(dirname "$0")" && pwd)` 算出来的路径末尾带了 `\r`，后面每一行 `cd` 全部失效，最后 `exit 1`。

**根因通常是 git 的转换开关**，不是编辑器：`core.autocrlf=true` 时，git 在检出时会把仓库里的 LF **主动转成 CRLF**——哪怕 `.gitattributes` 里写了 `eol=lf`，只要文件是在这之前检出的、或者配置优先级压过了规则，落到磁盘上还是 CRLF。

**三步修好**：

```bash
# ① 关掉仓库级自动转换，让 .gitattributes 唯一说了算
git config core.autocrlf false

# ② 把已有文件全部转回 LF（只对文本文件，.bat 别转）
find . -type f \( -name "*.sh" -o -name "*.py" -o -name "*.md" -o -name "*.json" \
  -o -name "*.yaml" -o -name "*.sdf" -o -name "*.html" -o -name "*.js" \) \
  -not -path "./.git/*" | xargs sed -i 's/\r$//'

# ③ 验证：列出来应该是空的
grep -rlU $'\r' --include="*.sh" --include="*.py" . | grep -v "^./.git/"
```

仓库根目录的 `.gitattributes` 已经固定了规则，缺的是本地那份被转过的副本：

```gitattributes
*.sh  text eol=lf
*.py  text eol=lf
*.bat text eol=crlf     # cmd 需要 CRLF，这四个 .bat 不要转
```

> 只修 `gazebo/*.sh` 是不够的：`webapp/*.py`、`gen_gazebo_world.py` 同样会中招，Python 能容忍 CRLF 不报错，但 `.sh` 一定报错。所以用上面的 `find` 一次性清完。
>
> 顺手别做的事：用 Windows 记事本另存 `.sh`（会重新写成 CRLF）。VS Code 右下角看清是 `LF` 再保存。

---

## 9. 上传户型图报「缺少 rapidocr / onnxruntime」

**原因**：OCR 需要 `rapidocr-onnxruntime`，Ubuntu 里默认没有。

**这不是致命错误**——OCR 只用来认房间名，墙体识别只依赖 `opencv`。代码已改成降级：照样出墙体地图，`map.json` 里标 `ocr=missing`，房间名在网页第二步手动加。

想让它自动认：

```bash
bash webapp/setup_deps.sh     # opencv + rapidocr，幂等
```

首次会下约 100 MB 模型，慢是正常的。

---

## 10. Gazebo 一启动就崩（日志里有 `CreateLight`）

典型栈尾：`gz::sim::SceneManager::CreateLight` 抛 `basic_string::_M_construct null not valid`。

**原因**：两处 SDF 写法 + 软件渲染的组合问题：

- 圆柱误用了 `<height>`（正确是 `<length>`），解析报 `Element <height> child of element <cylinder> not defined`
- llvmpipe 下「显式方向光 + 阴影 + OGRE script 纹理」是崩溃高危组合

**改法**：圆柱改 `<length>`；默认关掉标牌贴图（`PATROL_LABELS=1` 才生成）与阴影（`PATROL_SUN=1` 才加方向光）。启动前先自检：

```bash
gz sdf -k gazebo/house.sdf     # 只校验，不启动
```

---

## 11. 播放/暂停按钮来回跳、感觉不受控

**原因**：之前崩溃或直接关窗口留下的 `gz sim` / `parameter_bridge` 进程还在跑，多个实例抢同一个 world。

**改法**：

```bash
bash gazebo/restart_clean.sh    # 杀残留 → 重新生成场景 → 重启
```

顺带说明：终端里 `QStandardPaths: wrong permissions on /mnt/wslg/runtime-dir` 是 WSLg 的无害警告，可以忽略。
