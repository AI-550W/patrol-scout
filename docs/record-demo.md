# 录制演示视频 / 制作 GIF

## 一、录屏

### Windows 自带（最快，不用装东西）

1. 按 `Win + Alt + R` 开始录制（Xbox Game Bar），再按一次停止；
2. 文件在 `此电脑 → 视频 → 捕获`，格式 mp4；
3. 录制前把 Gazebo 窗口调到最大，避免录进整个桌面。

`Win + Alt + R` 没反应：设置 → 游戏 → 捕获，打开「录制」开关。
想只要某个窗口：`Win + Alt + G` 可以只录当前活动窗口。

### OBS Studio（可控，推荐做正式演示）

免费，支持分区录制、单独录 Gazebo 窗口、直接输出 mp4。设置里把「输出 → 录像 → 编码器」选 `x264`，码率 5000 Kbps 左右，1080p 足够。

### 录制脚本（建议这样演）

1. 开头 2 秒：俯视全屋，能看到房间中文牌和红色小车；
2. 输入指令：「先去卫生间，再去厨房，最后去阳台」；
3. 切到小车 Follow 视角，跟着走一段（10–20 秒）；
4. 结尾切回俯视，看三个房间依次被走过。

总长 20–40 秒最合适，超过 1 分钟没人看完。

## 二、mp4 转 GIF

GIF 是「图片」，公众号正文可以直接插，但体积大、加载慢，**只适合 5–10 秒的短循环**。完整效果用视频。

用 ffmpeg（Windows 装法：`winget install Gyan.FFmpeg`）：

```bash
ffmpeg -i demo.mp4 -vf "fps=12,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer" demo.gif
```

- `fps=12`：参数越低体积越小，12 帧够看；
- `scale=720:-1`：宽度 720，高度自动；
- 两遍调色板（`palettegen` + `paletteuse`）能显著减少色带和体积。

体积还是太大就压：

```bash
ffmpeg -i demo.mp4 -vf "fps=10,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse" -loop 0 demo.gif
```

### 不想用命令行

- **ScreenToGif**（Windows 免费）：直接录屏幕成 gif，自带裁剪、删帧、压缩，最省事；
- **ezgif.com**：网页上传 mp4 → 转 gif → 还能裁尺寸、压体积。

## 三、公众号上传的限制

| 内容 | 限制 | 建议 |
|---|---|---|
| 视频 | 单个约 ≤ 20 MB（超了会转码失败），时长 ≤ 1 小时 | 1080p、20–40 秒、H.264 编码，通常 5–15 MB |
| GIF | 按图片处理，单张 ≤ 10 MB | 宽度 ≤ 720，体积 ≤ 2 MB，否则读者手机加载很卡 |
| 正文 | 不支持附件下载（zip 传不上去） | 源码走 GitHub，正文放二维码 / 「阅读原文」链接 |

## 四、视频里怎么让画面更好看

- 分辨率：Gazebo 窗口拉大再录，别录小窗再放大；
- 光照：`gen_gazebo_world.py` 里已加 sun + fill 两盏方向光，如果画面偏暗可把 `<scene><ambient>` 调到 0.5；
- 视角：俯视最能体现「路径」，Follow 最能体现「小车在动」，两段都录，剪辑时各留 5 秒；
- 剪辑：剪映 / DaVinci Resolve 免费版，加一行字幕说明指令即可，不要花哨转场。
