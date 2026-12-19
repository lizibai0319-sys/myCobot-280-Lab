# 09 传得稳：视觉偏移对抓取成功率的影响

相机把绿色方块对准画面中心后，**故意让夹爪中心偏离方块 0 / 1 / 3 / 5 mm**，再下降抓取、抬高 60 mm、保持 2 秒，看还能不能抓稳。偏移越大越容易夹空或滑落，核心图是 **成功率–偏移曲线**。

文件夹自包含，拷到学生电脑即可用。

| 文件 | 说明 |
|---|---|
| `offset_place.py` | 主脚本：`probe` / `measure` / `analyze` |
| `common.py` | 公共模块：机械臂、相机、绿色方块检测、读标定、CSV |
| `calibration.json` | 相机内参 + 手眼 `T_ee_cam`（同 08；程序只读这个） |
| `data/offset_place.csv` | 原始数据，一行 = 一次抓取（运行后生成） |
| `result/` | `analyze` 生成的成功率汇总与报告 |

## 运行

学生电脑（Windows）：

```bash
pip install pymycobot opencv-python numpy
python offset_place.py probe --port COM5
```

WSL 默认串口 `/dev/ttyACM0`、相机 0，不加 `--port`。

```bash
# ① 自检：到观察位、测空夹值、粗测像素方向、视觉对中（不抓取、不下降）
python3 -u offset_place.py probe

# ② 预实验（D2）：只做 0 基线 8 次，约 3 分钟
python3 -u offset_place.py measure --offsets 0 --trials 8

# ③ 正式（D3）：0/1/3/5 各 10 次 ≈ 40 次，约 15 分钟；可多次追加
python3 -u offset_place.py measure --offsets 1,3,5 --trials 10
# 多物体：换物体时按提示换好再继续
python3 -u offset_place.py measure --objects 海绵块,鸡蛋模型,硅胶块 --offsets 1,3,5 --trials 10

# ④ 统计：总/分物体各偏移成功率、95% 置信区间、失败类型构成
python3 -u offset_place.py analyze
```

- 每次试验：回观察位 → 视觉对中 → 夹爪中心对准方块 → 叠加偏移 → 下降 → 闭合 → 抬高 60 mm 保持 2 s → 放回 → 回观察位。
- 启动自动测“夹爪张开值/空夹全闭值及读数方向”和“图像方向/比例”，不用手动给 k、符号。
- `probe` 和 `measure` 启动后先回观察位，然后暂停等你放好绿色方块：终端直接按 回车 继续（画面窗口按 回车/空格 也可），输入 `q` 回车 取消；回车后画面里没看到方块会继续等，不会往下走。
- `probe` 和 `measure` 运行期间常驻 OpenCV 预览窗口（画面 + 绿框/中心点 + 状态文字）；`probe` 按 回车/空格/q/ESC（或终端回车）退出。
- 每个物体、每个偏移开始前终端会打印提示：画面窗口按 回车/空格 开始、`q` 跳过；终端按 回车 开始、输入 `q` 回车 跳过（按键只认当前焦点窗口）；中途 `Ctrl+C` 停止；数据**追加写**，重跑接着编号。
- 成功 = 夹到物体（闭合读数与空夹全闭值相差 ≥ `--contact-margin`，方向由程序实测自动判断）且保持 2 s 读数没有继续向全闭方向变化超过 `--slip-delta`（不滑落）；失败类型写 `failure_mode`：`没碰到` / `滑落` / `其他`；破损手动改 `damage`。

## 常用参数（`measure`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--offsets` | `0,1,3,5` | 偏移档位（mm），沿 `--bias-axis` 方向加 |
| `--trials` | `10` | 每个（物体×偏移）次数，主线 ≥8–10 |
| `--objects` | `绿色方块` | 物体名，逗号分隔（3 物体主线按课上安排换） |
| `--bias-axis` | `x` | 偏移加在机械臂 x 还是 y 方向 |
| `--grasp-z` | `111.7` | 夹爪夹住方块时的末端 z；**不对会撞桌或夹空**，先实测再改 |
| `--lift-mm` | `60` | 抓起后抬高多少毫米 |
| `--hold-time` | `2.0` | 提起后保持多少秒看滑落 |
| `--obs-z` | `190` | 观察位末端 z（须比 grasp_z 高 ≥30，且 ≤215） |
| `--base-x/--base-y` | `220 / 0` | 观察位 XY（mm） |
| `--rx/--ry/--rz` | `180/0/45` | 固定末端姿态（°） |
| `--csv` | `data/offset_place.csv` | 数据文件 |
| `--contact-margin` | `5` | 夹住读数与空夹全闭值至少差多少算“夹到” |
| `--slip-delta` | `10` | 保持期间读数向全闭方向变化多少算“滑落” |
| `--yes` | 关 | 不等回车一口气跑完 |

> `--grasp-z` 默认 111.7 来自教学演示抓取流程；方块/桌面高度不同时，先手动把夹爪降到手指正好夹住方块，读 `get_coords` 的 z 覆盖它。  
> `--base-x/--base-y/--rx/--ry/--rz` 与 08 相同；相机斜装就改成你摆正对绿色方块时的位姿。

## 约定与识别

- **坐标系**：图像 `u` 是横向/列索引（向右为正）、`v` 是纵向/行索引（向下为正），像素索引为 `img[v, u]`；相机光学系 `Xc` 沿 u 向右、`Yc` 沿 v 向下、`Zc` 沿光轴向前，`T_ee_cam` 满足 `p_ee = T_ee_cam @ p_cam`。本机默认安装与姿态 `rx/ry/rz=180/0/45` 下光轴朝下（`Zc≈-Z_base`），`Xc≈-Y_base`、`Yc≈-X_base`，即基座 `+X ↔ 图像 v`、`+Y ↔ 图像 u`（不是 X↔u、Y↔v）。`align_u/align_v` 是主点对齐时的像素列/行坐标，`align_u_err=u-cx` 是横向/列误差、`align_v_err=v-cy` 是纵向/行误差；`kx/ky` 的 X/Y 指基座轴：`kx` 由图像 v 方向变化测得、`ky` 由图像 u 方向变化测得。
- **绿色方块识别**：同 08，HSV `H 35–85、S 70–255、V 50–255`，面积最大连通域（<300 px 忽略）；阈值改 `common.py` 顶部 `GREEN_*`。
- **对中**：把绿色方块中心移到标定主点（光轴正下方），容差 3 px（≈1.1 mm），最多 15 次迭代；对中移动用 1.5 mm 的严格到位容差并在未完全到位时用实际坐标继续，避免“原地打转”。再由 `T_ee_cam` 算出相机→夹爪中心的 XY 补偿（默认姿态下约 `(+1, −45)` mm，与演示流程经验值一致）。
- **偏移**：夹爪中心在“对准方块”的基础上再偏 0/1/3/5 mm；实际偏移由编码器坐标记录在 `actual_bias_x/y`（设定值≠实际值）。
- **夹爪**：`0` 张开、`1` 闭合；启动时实测张开值与空夹全闭值并自动判断读数方向（本机：张开≈99、空夹全闭≈2，越闭合读数越小；夹住方块时停在半路约 24~60）。`grip_empty_value` 列记空夹全闭值。
- **标定**：启动读 `calibration.json` 并打印；分辨率须 640×480。拍照前仍会排空相机缓冲 0.5 s（`CAP_FLUSH_SEC`）。

## 数据列

公共 8 列：`trial_id, student_id, object_type, height_z, bias_or_gain_setting, success, damage, notes`

- `height_z` 填抓取高度（`grasp_z`）；`bias_or_gain_setting` 填**偏移设定值**（0/1/3/5）；`success` 1/0；`damage` 默认 0；失败原因在 `notes`。
- 扩展列：`date, bias_set_mm, bias_axis, center_x/y, cmd_x/y, grasp_x/y, grasp_z_cmd/actual, actual_bias_x/y, align_u/v/u_err/v_err, lift_mm, lift_z_actual, grip_empty_value`（空夹全闭值）`, grip_close_value, grip_end_value, grip_drift, hold_time_s, failure_mode`。
- 设定值放公共列，实际值放扩展列；异常只记不删。

## 分析输出

`result/offset_place_summary.csv` + `result/offset_place_report.txt`：
1. 总成功率–偏移（所有物体合并）：n、成功次数、成功率、Wilson 95% 置信区间、没碰到/滑落/破损/其他 计数；
2. 分物体 × 偏移 同一张表；
3. 读图提示：画成功率–偏移折线，误差棒用置信区间；失败构成看小偏移多滑落、大偏移多没碰到。

## 常见问题

- **夹到却判成没碰到**：夹住读数与空夹全闭值差小于 `--contact-margin`；看 CSV 的 `grip_empty_value`（空夹全闭）/ `grip_close_value` 调整。
- **0 偏移也总是没碰到**：`--grasp-z` 太高（夹不到）或太低（撞桌/顶飞）；先用手动下降观察，再改 `--grasp-z`。
- **对中失败 / 看不到绿色方块**：方块没在观察位画面中央、光照差、阈值不对；先用 `probe`。
- **`视觉对中失败`**：检查 `probe` 里打印的 kx/ky 与方向符号是否正常，或减小 `--probe-mm`。
- **夹爪不动或读数异常**：确认末端装的是夹爪、未被占用；脚本会提示“夹爪数值读不到”。

## 安全

清场、手放电源旁、别把手放机械臂下方；先 `probe` 再 `measure`；`Ctrl+C` 随时停。
