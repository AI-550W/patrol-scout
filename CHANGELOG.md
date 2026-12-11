# 更新记录

## v1.0.1 · 只在「跑起来」这一步上做的修复

首次按 README 走完整流程时暴露的两个问题，不影响算法本身。

**文档**

- README 新增「0. 最短路径：一页式网页（实测跑通）」，把 WSL 里实际要敲的四条命令、Windows 侧开 `localhost:8000`、换指令不关 Gazebo 这三件事写成一节，放在四种跑法之前
- 排错第 8 条重写：补上真实的报错链（`$'\r': command not found` → `cd: .../r/..: No such file` → `exit 1`）、根因是 `core.autocrlf=true` 而非编辑器，以及「关配置 + 全仓库转 LF + 验证」三步命令

**修复**

- 仓库级 `core.autocrlf` 设为 `false`，`.gitattributes` 的 `eol=lf` 从此是唯一依据
- 8 个被转成 CRLF 的文本文件统一回 LF（`webapp/run_webapp.sh`、`webapp/server.py`、`webapp/mock_server.py`、`gazebo/gen_gazebo_world.py`、`README.md`、`docs/setup-wsl-ros2.md`、`webapp/static/index.html`、`web3d/scene_data.js`），四个 `.bat` 保持 CRLF 未动

## v1.0.0 · 首个可跑版本

**一句话**：给一张户型图、说一句话，小车在 3D 房子里自己走过去。

能做的事：

- **户型图 → 栅格地图**：自动提取墙体（OpenCV）；房间名 OCR 可选，缺依赖时手动在网页上加，不影响流程
- **一句话 → 任务序列**：中文指令按「先去…再去…最后…」拆成目标点，支持 10 余种房间别名
- **路径与控制**：A\* 全局规划 + Pure Pursuit 跟踪（20 Hz 闭环），输出 `/cmd_vel`
- **三套执行后端**：2D 差分轮运动学 / 浏览器 Three.js / Gazebo Harmonic + ROS 2 Jazzy
- **一页式网页**：上传 → 校对 → 打开 Gazebo → 下发指令；换指令**不重启仿真**，只有地图变化才重建世界
- **定位双路**：`/robot_pose`（物理真值）优先，`/odom` 兜底，首帧锚点标定避免第二条任务错位
- **撞墙检测与脱困**：连续有速度无位移即判定卡死，倒车 + 转向后重新规划

已知边界（不是 bug，是这一版的范围）：

- **没有 SLAM**：位置直接来自仿真真值，真机必须换成 AMCL / SLAM
- **没有动态避障**：只做静态栅格规划，路上临时出现的箱子不会绕
- **不做端到端 VLA**：语言只负责选目标，找路由 A\* 负责，每一步可打印可复现

## 下一步（未实现，编号待定）

- 激光雷达 `/scan` + 局部规划（DWA / TEB），处理动态障碍
- SLAM 替代 ground truth，向真机靠
- 摄像头 + VLM：判断「这是不是厨房、地面有没有水渍」
- 巡检结果回传：拍照存证 + 生成报告
- 迁移 Nav2、跑通真实底盘
