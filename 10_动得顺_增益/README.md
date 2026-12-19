# 10 动得顺：视觉对中增益与运动模式对收敛过程的影响

请保留同级的 `lab_control` 目录。08–11 共用串口、运动和到位检查。自动实验先到观察位，确认停稳后再打开相机。08 纯相机模式不连接机械臂，11 手动模式先预览并点动。运动指令应答后若持续 3 秒无实测位移，程序会请求停止。异常时不自动换路径或回位。请先核对实际桌面、夹爪和全程净空。

**一句话**：绿色方块放在观察位画面中央附近，机械臂每次从**固定起始偏置位**（观察位平移 `--start-dx/--start-dy`，默认 `+20/+12 mm`）出发，用不同的**对中增益**（默认 `0.4 / 0.8`）和**运动模式**（`0=关节插补`、`1=直线插补`）反复做“拍照看像素误差 → 按增益移动 → 再看”的视觉对中闭环，记录每一步的像素误差、步长、到位误差和耗时。

- **自变量**：增益档位（`--gains`）、运动模式（`--modes`）
- **因变量**：每步像素误差（收敛曲线）、迭代次数、收敛用时、最终误差、超调、单步到位误差
- **核心图**：像素误差–迭代次数收敛曲线（每个 `mode×增益` 一条）
- **不做的事**：不抓取、不动夹爪、不下降到抓取高度；只在 `obs_z` 高度平面移动
- 公共 8 列不变，`bias_or_gain_setting` 填增益档位；扩展列记录到位误差、超调、收敛时间等

## 文件

| 文件 | 作用 |
|---|---|
| `gain_converge.py` | 主脚本：`probe` / `measure` / `analyze` |
| `common.py` | 相机、绿色方块检测、CSV |
| `calibration.json` | 相机内参 + 手眼 `T_ee_cam`（同 08，脚本只取主点 `cx/cy`） |
| `data/gain_converge.csv` | 每次试验一行（汇总） |
| `data/gain_converge_trace.csv` | 每个观测点/每步一行（画收敛曲线用） |
| `result/gain_converge_summary.csv` | 各 `mode×增益` 收敛指标统计 |
| `result/gain_converge_curve.csv` | 各 `mode×增益` 按迭代次数的平均误差曲线 |
| `result/gain_converge_curve.png` | 收敛曲线图（装了 matplotlib 才生成） |
| `result/gain_converge_report.txt` | 分析报告文本 |

## 运行

```bash
cd 10_动得顺_增益

# 1) 体检：粗测像素比例 + 做一次对中并打印每步误差，不写数据
python3 -u gain_converge.py probe
python3 -u gain_converge.py probe --mode 0 --align-gain 0.4

# 2) 正式采集：默认 2 档增益 × 2 种模式 × 每组 5 次 = 20 次
python3 -u gain_converge.py measure
python3 -u gain_converge.py measure --gains 0.4,0.8,1.2 --modes 1 --trials 5   # 加一档看超调
python3 -u gain_converge.py measure --gains 0.4 --modes 1 --trials 8            # 预实验一组
# 跳过每组的回车确认：加 --yes
# Windows 加 --port COM5；相机默认 --cam 0

# 3) 分析：分组收敛指标 + 平均收敛曲线 + 报告
python3 -u gain_converge.py analyze
```

## 坐标系约定

- **图像坐标系**：`u` 横向（列索引，向右为正，0..639），`v` 纵向（行索引，向下为正，0..479）；与 OpenCV `(x, y)` 同序，数组索引为 `img[v, u]`。检测返回的 `(u, v)` 取 `minAreaRect` 中心 `(x, y)`，没有交换。
- **相机光学系**：`Xc` 沿 u 向右、`Yc` 沿 v 向下、`Zc` 沿光轴向前；`calibration.json` 的 `T_ee_cam` 满足 `p_ee = T_ee_cam @ p_cam`。
- **与基座轴映射**：本机默认安装/姿态 `rx/ry/rz=180/0/45` 下光轴朝下，`Xc≈-Y_base`、`Yc≈-X_base`；基座 `+X` 移动对应图像 `v`，基座 `+Y` 对应图像 `u`（不是 X↔u、Y↔v）。程序每次 `calibrate_view` 都实测 `sx/sy`，不写死正负。
- **误差与比例尺**：`du = u - cx` 为横向/列误差（`cx` 对应 u），`dv = v - cy` 为纵向/行误差（`cy` 对应 v）；`kx` 是**基座 X 方向** mm/px（由 `dv` 测得），`ky` 是**基座 Y 方向** mm/px（由 `du` 测得），`sx/sy` 是方向符号。`err_mm = hypot(dv·kx, du·ky)`。不要按字面把 `kx/ky` 理解成图像 x/y。
- 画面黄十字是几何中心 `(320, 240)`，对中目标是标定主点 `(cx, cy)=(341.28, 268.80)`（`u↔cx`、`v↔cy`）。

## 交互与流程

- `probe / measure` 启动后机械臂先到观察位，终端/画面窗口提示放绿色方块；放好后按 **回车**（窗口内回车/空格也可），输入 `q` 回车取消。回车后看不到绿色方块会继续等，不往下走。
- `measure` 每个 `mode×增益` 组合开始前再确认一次（回车开始、`q` 跳过；按键只认当前焦点窗口）。
- 每次试验：
  1. 回到起始偏置位（观察位 + `start_dx/start_dy`，关节模式移动，作为统一起点）；
  2. 反复迭代：拍一帧 → 检测绿色方块中心 `(u,v)` → 算 `du=u-cx`、`dv=v-cy`、误差像素/毫米；
     - 若 `|du|<=tol` 且 `|dv|<=tol` → 判收敛，结束；
     - 否则 `dx = -dv·kx·sx·gain`、`dy = -du·ky·sy·gain`，超过 `--max-step` 就截断（`clamped=1`），按当前 `mode` 移动到新目标，读取回坐标算到位误差；
  3. 把每个观测点/动作追加到 trace CSV，把汇总追加到主 CSV，回观察位。
- `probe` 同样先 `wait_block_placed` + `calibrate_view`，然后从起始偏置位做一次对中（用 `--align-gain`、`--mode`），打印迭代过程，最后停在预览窗口等回车退出。

## 参数（常用）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--base-x` / `--base-y` / `--obs-z` | `220 / 0 / 190` | 观察位末端坐标；本实验只在这个高度平面移动 |
| `--rx` / `--ry` / `--rz` | `180 / 0 / 45` | 末端姿态（与 08/09 一致） |
| `--start-dx` / `--start-dy` | `+20 / +12` | 起始偏置（mm）；让方块一开始明显偏离画面中心，初始误差约 85 px（约 23 mm）；两个都填 0 时初始误差很小，各增益可能 1 步就收敛 |
| `--gains` | `0.4,0.8` | 对中增益档位（`measure` 用）；大于 1 会出现超调/振荡 |
| `--modes` | `0,1` | 运动模式：`0` 关节插补、`1` 直线插补 |
| `--trials` | `5` | 每个 `mode×增益` 次数（主线 5–8） |
| `--align-tol` | `3.0` | 收敛容差（像素） |
| `--align-iters` | `20` | 最多迭代次数；增益 0.4 约 8~9 次收敛 |
| `--max-step` | `40.0` | 单步最大修正（mm）。**默认放大到 40**，避免起始偏置小、增益大时步长被截断——否则各增益前几步走一样远，看不出差别 |
| `--probe-mm` | `8.0` | 粗测 k 和方向时移动的毫米数 |
| `--align-gain` / `--mode` | `0.8 / 1` | 仅 `probe` 单次演示用 |
| `--speed` | `30` | 机械臂速度 1~100 |
| `--yes` | 关 | `measure` 不等每组回车，一口气跑完 |
| `--csv` / `--trace-csv` | `data/...` | 数据文件路径 |

## CSV 列说明

**公共 8 列**：`trial_id, student_id(留空), object_type(绿色方块), height_z(obs_z), bias_or_gain_setting(增益档位), success(1=在容差内收敛), damage(0), notes`

**汇总扩展列**：
`date, mode, gain, obs_z_cmd, start_dx, start_dy, init_u/v/u_err/v_err/init_err_px/init_err_mm, final_u/v/u_err/v_err/final_err_px/final_err_mm, iterations(观测次数), moves(实际移动次数), conv_time_s(收敛用时，失败留空), overshoot_px, overshoot_mm, max_pos_err_mm(单步最大到位误差), mean_pos_err_mm, max_step_mm, total_path_mm(累计路程), clamped_n(被截断步数), failure_mode`

- `failure_mode`：`未收敛` / `丢失目标` / `移动失败` / `其他`
- `success=1` 的判定：在 `--align-iters` 内两轴像素误差都 `<= --align-tol`；这是“对中收敛成功”，不是抓取成功
- 超调定义：误差越过目标到另一侧且超过容差的偏移量（增益 >1 才会出现明显值）
- `final_err_mm` 用 `kx/ky` 把像素误差换成毫米：`sqrt((dv·kx)^2 + (du·ky)^2)`

**trace CSV 列**（每个观测点一行）：
`trial_id, mode, gain, iter, u, v, du, dv, err_px, err_mm, obs_t_s(距试验开始秒数), cmd_dx, cmd_dy, clamped, target_x, target_y, actual_x, actual_y, pos_err_mm, move_s`

- 收敛的那一行只有观测值，动作列为空；中间每行“观测值 + 随后做的动作”
- `pos_err_mm` 是本次指令目标与该次读回实际坐标的位置误差（mm）

## 分析输出怎么读

- **report 一、分组收敛指标**：每组 n、收敛次数、收敛率、迭代均值/中位数、平均用时、初始误差、末误差、平均超调、最大到位误差、总路程、截断组次数。
- **report 二、收敛曲线**：每个 `mode×增益` 在各迭代次数的平均像素误差（括号里是该点的样本数）。
- **曲线 CSV**：`mode, gain, iter, n, mean_err_px, std_err_px, mean_abs_du, mean_abs_dv`，可直接用 Excel/Python 画“平均误差–迭代”折线；`curve.png` 是自动画好的版本。
- **怎么读**：
  - 增益小 → 每步修正少、迭代多、耗时长，一般不过冲；增益大 → 迭代少、用时短，但接近/超过 1 容易超调。
  - `mode 0`（关节插补）与 `mode 1`（直线插补）同增益对比：迭代次数、单步到位误差、总路程（直线应更接近初始误差）。
  - 若某组 `clamped_n/截断组 > 0`，说明单步被 `--max-step` 截断，前期差异被掩盖，应加大 `--max-step` 或减小起始偏置重测。
  - 结论只在测过的增益、模式、起始偏置和方块位置范围内成立，不要外推。

## 常见问题

- **初始误差太小/各增益都是 1 步收敛**：方块太靠近画面中心或 `--start-dx/--start-dy` 太小；保持默认 `+20/+12` 或按需加大（单轴不要超过 60 mm，否则可能出视野）。
- **起始偏置位看不到绿色方块**：`start_dx/start_dy` 太大或方块放得太靠边；先把方块放画面中心附近，或减小偏置。
- **probe 对中失败**：看看是不是光照/阈值问题（`--mask` 调试用 08 的 `scale_k.py` 也行），或增益太大导致振荡未收敛（先用 `--align-gain 0.4` 试）。
- **分析说没有 trace 文件**：只采了主 CSV 或 trace 路径不一致；`analyze --csv ... --trace-csv ...` 指向同一次运行的 trace 文件。
- **`--grasp-z` 相关**：本课题不下抓，不需要设抓取高度。
- **依赖**：`probe/measure` 需要机械臂 + 相机 + `pymycobot`；`analyze` 不需要硬件，`matplotlib` 没有也能跑（只是不生成 png）。

## 前提与安全

1. 机械臂上电、Atom:ok、串口没被其他程序占用；清场，手放电源旁，异常直接断电。
2. 绿色方块放在观察位画面中央附近，光照稳定；本实验只在观察高度平面移动，不会下降撞桌。
3. `calibration.json` 在目录内（与 08 相同），相机分辨率必须是 640×480 才与内参匹配。
4. 每次运行 `measure` 开头会重新 `calibrate_view` 粗测 k 和方向，换光照/高度/方块后也自动重测。
