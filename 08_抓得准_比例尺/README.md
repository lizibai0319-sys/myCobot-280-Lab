# 08 抓得准：多高度比例尺 k

请保留同级的 `lab_control` 目录。08–11 共用串口、运动和到位检查。自动实验先到观察位，确认停稳后再打开相机。08 纯相机模式不连接机械臂，11 手动模式先预览并点动。运动指令应答后若持续 3 秒无实测位移，程序会请求停止。异常时不自动换路径或回位。请先核对实际桌面、夹爪和全程净空。

相机装在末端；手越高，离桌面越远，1 像素代表的毫米越多（近大远小）。  
每个高度让机械臂走一段**已知毫米数**（编码器），看绿色方块在画面里移动多少**像素**：

```
k = 实际移动毫米 / 图像移动像素   (mm/px)
```

Python 只负责机械臂 + 相机 + 自动写 CSV；分析用 `analyze` 或 Excel。

| 文件                    | 说明                                                           |
| ----------------------- | -------------------------------------------------------------- |
| `scale_k.py`            | 主脚本：`probe` / `measure` / `analyze`                        |
| `common.py`             | 公共模块：连机械臂、相机、绿色方块检测、读标定、CSV 读写       |
| `calibration.json`      | 相机内参 + 手眼 `T_ee_cam`（程序只读这个；yaml/json 原件备查） |
| `data/scale_k.csv`      | 原始数据，一行 = 一次移动（运行后生成）                        |
| `result/`               | `analyze` 生成的汇总与报告                                     |
| `核心函数说明.md`       | 按执行顺序讲解 `scale_k.py` / `common.py` 的核心函数           |
| `实验逻辑与统计分析.md` | 实验设计、数据清理、统计方法、假设检验与结论写法               |

## 运行

学生电脑（Windows）：

```bash
pip install pymycobot==4.0.8 opencv-python numpy
python scale_k.py probe --move --port COM5      # 串口号看设备管理器
```

WSL 默认串口 `/dev/ttyACM0`、相机 0，不加 `--port`。

```bash
# ① 看检测：机械臂自动到观察位（最高档 +10mm），把绿色方块放画面中央再开始
python3 -u scale_k.py probe --move

# ② 预实验（D2）：4 高度 × 2 方向 × 4 次 = 32 次，约 4 分钟
python3 -u scale_k.py measure --trials 4 --csv data/scale_k_pilot.csv
python3 -u scale_k.py analyze --csv data/scale_k_pilot.csv

# ③ 正式（D3）：默认 12 次/方向 = 96 次，约 11 分钟；写 data/scale_k.csv
python3 -u scale_k.py measure
python3 -u scale_k.py analyze
```

- `measure` 从任意姿态自动起步：先关节运动到观察位（`[220, 0, z_max+10, 180, 0, 45]`，默认 z=190），再逐高度上下；结束抬回观察位。
- 每高度开始前停住等回车；中途 `Ctrl+C` 停在原地；数据**追加写**，重跑接着编号，要重新开始就删/改名 CSV。
- 到观察位后，若夹爪读数有效则张开，避免挡镜头；本课题不抓取。
- `measure` 运行期间常驻 OpenCV 预览窗口（画面 + 绿色方块框/中心点 + 当前高度/进度）；每高度确认时终端会打印提示，窗口里按 回车/空格 开始、`q` 跳过，终端里按 回车 开始、`q` 回车 跳过（按键只认当前焦点的窗口）；无图形界面自动降级为无窗口测量。

## 常用参数（`measure`）

| 参数                | 默认                   | 说明                                                            |
| ------------------- | ---------------------- | --------------------------------------------------------------- |
| `--heights`         | `90,120,150,180`       | 高度档位（相对 `--table-z`，mm）；末端 z 别超 ~210，否则够不着  |
| `--trials`          | `12`                   | 每高度每方向次数（主线 ≥8）                                     |
| `--table-z`         | `0.0`                  | 方块所在平面的末端 z；高度 = `table_z + 档位`，不对就是高度不对 |
| `--base-x/--base-y` | `220 / 0`              | 基准位 XY（mm）                                                 |
| `--rx/--ry/--rz`    | `180/0/45`             | 固定末端姿态（°）                                               |
| `--px-list`         | `40,60,80,100,120,140` | 计划覆盖的像素偏移幅值，按粗测 k 自动换算成毫米步长             |
| `--max-step-mm`     | `40`                   | 单次水平移动上限 (mm)，防出画面/超臂展                          |
| `--csv`             | `data/scale_k.csv`     | 数据文件名                                                      |
| `--save-images`     | 关                     | 存移动前后带检测框的图                                          |
| `--yes`             | 关                     | 不等回车一口气跑完                                              |
| `--move`            | 仅 `probe`             | 先自动移到观察位再显示画面                                      |

> `--table-z` 默认 0 是实测反推（方块顶面约在末端 z≈0）；加垫板/倒装时把夹爪降到刚好碰方块顶，读 `get_coords` 的 z 填进去。  
> 相机不是垂直朝下时，先手动摆正对绿色方块的位姿，用 `--base-x/--base-y/--rx/--ry/--rz` 覆盖。

## 约定

- **坐标系**：图像 `u` 为横向/列索引（向右为正），`v` 为纵向/行索引（向下为正），OpenCV 像素索引是 `img[v, u]`；相机光学系 `Xc` 右、`Yc` 下、`Zc` 前。本机默认安装/姿态下基座 `+X ↔ 图像 v`、`+Y ↔ 图像 u`，所以 `axis=X` 的 `k_v`、`delta_v` 是主方向，`axis=Y` 的 `k_u`、`delta_u` 是主方向；`k_mm_per_px` 是本次标量。相机斜装导致主方向变了，用 `--x-image-axis/--y-image-axis` 对调。
- **绿色方块识别**：HSV `H 35–85、S 70–255、V 50–255`，取面积最大绿色连通域（<300 px 当没看到）；`probe --mask` 看掩码，改阈值改 `common.py` 顶部 `GREEN_*`。
- **方向**：默认 X 移动 ↔ 图像 v，Y 移动 ↔ 图像 u（与演示抓取一致）；不对时告警会提示加 `--x-image-axis/--y-image-axis` 对调。
- **标定**：`probe`/`measure` 启动会读 `calibration.json` 并打印摘要；分辨率须 640×480，否则报错。测 k 本身不依赖内参，但保证参数可追溯。
- **拍照稳定性**：每次拍照前先抓帧排空相机缓冲 0.5 s，再连拍两帧中心差 ≤3 px 才采纳（防画面慢一拍）。

## 数据列

公共 8 列（三人共用，不改名不改顺序）：  
`trial_id, student_id, object_type, height_z, bias_or_gain_setting, success, damage, notes`

- `bias_or_gain_setting` 填高度（与 `height_z` 相同）；`success` = 本次测量有效；`damage` 恒 0；异常写 `notes`，失败行保留（`success=0`）。
- 扩展列：`axis, step_mm, z_tcp_actual, u0, v0, u1, v1, delta_u, delta_v, delta_x, delta_y, k_u, k_v, k_mm_per_px, ground_truth_source`（真值来源恒 `encoder`）；分析用 `k_mm_per_px`。其中 `u0/v0` 是移动前中心的列/行坐标，`delta_u/delta_v` 是横向/纵向像素变化；`k_u/k_v` 按本次移动对应的图像轴写入（默认 X→v、Y→u）。

## 分析输出

各高度各方向的 k 均值/标准差/极值 → 线性拟合 `k = a·z + b`、R²、RMSE → 全场固定 k vs 分高度 k 的 RMSE（H2）→ X/Y 方向对比（各向异性）；写 `result/scale_k_summary.csv`、`result/scale_k_report.txt`。

> 尚未做（对照调研报告任务卡）：补偿前后 exy 配对检验、残差诊断图、各向异性统计检验、`date/operator` 字段、锁定曝光、`grasp_success`（本课题不抓取，不做）。

## 常见问题

- **`no green target`**：光照/遮挡/方块不在画面，或调 `GREEN_*`（加 `--mask` 看掩码）。
- **`高度 xxmm 未到位`**：z 超臂展被限位；调 `--heights/--table-z/--base-x/--base-y`。程序中止本批次，不自动换路径或重发。
- **k 时大时小**：偶发画面滞后，加大 `scale_k.py` 顶部 `CAP_FLUSH_SEC`。
- **`机械臂通信失败`**：串口号/没上电/被占用/缺 CH340 驱动（Windows）。

## 安全

清场、手放电源旁、别把手放机械臂下方；先 `probe` 再 `measure`；`Ctrl+C` 随时停。
