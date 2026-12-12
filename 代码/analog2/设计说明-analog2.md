# analog2 固件设计说明与现场调试要点

生成时间：2026-12-12　源文件：`analog2/analog2_route.c`（GBK，2354 行）　工程：`analog2.uvprojx`

---

## 0. 一句话

放弃 `D:\work\finals` 那套 CMake + OpenMV 视觉工程，只保留 Keil 工程（**不再用 CubeMX**，全裸寄存器）；
从旧 `analog_route.c` 重构出「**元素化路线 + 重写里程表 + 九宫格调用原 planner + 单点镜像接口 + 纯八路灰度**」的新固件，基础速度 **520**。

编译结果（UV4 命令行，AC6 V6.22）：**0 Error / 0 Warning**，
`Code=24794 RO-data=3618 RW-data=52 ZI-data=10892` → ROM ≈ 27.5 KB / RAM ≈ 10.7 KB（64K/20K，余量充足）。产物 `Objects/analog2/analog2.axf` 与 `analog2.hex` 可直接烧。

## 1. 文件与编译

| 项 | 值 |
|---|---|
| 工程 | `STM32智能车/代码/analog2.uvprojx`（Target_1，Device STM32F103C8） |
| 唯一源文件 | `STM32智能车/代码/analog2/analog2_route.c` |
| 启动/系统文件 | 沿用 `代码/RTE/Device/STM32F103C8/`（startup_stm32f10x_md.s + system_stm32f10x.c，uvprojx 里已引用） |
| 产物 | `代码/Objects/analog2/analog2.axf`、**`analog2.hex`**（烧这个） |
| IDE 编译 | 打开 analog2.uvprojx → F7 |
| 命令行编译 | `"C:\Keil_v5\UV4\UV4.exe" -b analog2.uvprojx -j0 -o build_analog2.log`（在 代码\ 目录下） |

工程文件由 `analog.uvprojx` 整份改名派生（只用一条源文件、无 RTE 组件依赖），所以 UV4 里看到的选项与老工程完全一致，不要再用 CubeMX 重新生成。

## 2. 接线（2026-12-12 **决赛扩展板 JiaYou** 实测接线）

| 功能 | 引脚 |
|---|---|
| 右轮 PWM | **PA6 = TIM3_CH1**（TIM3：PSC=71、ARR=999 → 1 kHz） |
| 左轮 PWM | **PA7 = TIM3_CH2** |
| 左轮方向 AIN1/AIN2 | **PB6 / PB5** |
| 右轮方向 BIN1/BIN2 | **PB7 / PB8** |
| 左编码器 | **PA15(A) / PB3(B)**，TIM2 **部分重映射** + 编码器模式 3（硬件四倍频），CNT 每帧清零 |
| 右编码器 | **PB0(A) / PB1(B)**，EXTI0/EXTI1 双边沿 + 状态表（软件四倍频） |
| 灰度 CD4051 地址 | **PA4 = AD0 / PA5 = AD1 / PA8 = AD2** |
| 灰度 OUT | **PA3 = ADC1_IN3**（模块 5V 供电，OUT 实测满幅 3.3V 可直接接） |
| 串口 | PA9 TX / PA10 RX，USART1 8N1，**UART_BAUD 默认 115200**（换 9600 蓝牙只改这一个宏） |
| LED | PC13，低电平点亮 |
| 保留 SWD | PA13/PA14（上电就关 JTAG 只留 SWD，因为 PA15/PB3 是 JTDI/JTDO） |

三条硬约束（违反就上不了电或跑不了车）：

1. **PA0 在这块板上硬连 3.3V**，绝不能当输入/输出；adc_init() 里把 PA0..PA3 一起配成模拟输入。
2. **PA15/PB3 复位后是 JTAG 脚**：enc_init() 先写 AFIO->MAPR 的 SWJ_CFG=010（关 JTAG 留 SWD）再配 IO，否则左编码器读不到数。同一次写入还把 TIM2_REMAP 设成 01（部分重映射）。
3. **TB6612 的 STBY 硬接 5V**，软件断不掉电机：motor_stop() = PWM 清零 + 四个方向脚全低（电机两端短接 = 刹车），x 键急停也是走这条。

> 视觉彻底放弃：本固件不解析任何串口帧，PA9/PA10 只做调试口。

## 3. 代码结构（按章节号找）

1. 「一 可调参数」——所有现场要动的量都在最上面 46–133 行
2. 「二 1ms 时基」SysTick
3. 「三 串口」4. 「四 LED」5. 「五 电机 TB6612」6. 「六 编码器」
7. **「七 里程表」** `odom_take2 / odo_step / odo_drain / odo_total_cm`（**旧格式**：每帧左右轮增量 + 调用者自己累加 done）
8. 「八 八路灰度（CD4051 + ADC1_IN3 模拟量）」`adc_init / adc_read / mux_select / adc_scan / whiteness / sense_err / cal_do / sensor_watch`（`cyc_init / busy_us` 也在这一章）
9. 「九 公共」`poll_cmd / wait_if_paused / speed_for`
10. **「十 镜像接口」** `g_mirror / mir_deg`
11. 「十一 转向」`turn_deg` + **唯一出口 `turn_exec`**
12. 「十二 找线」`scan_rot / scan_back / scan_find_line_ex`
13. **「十三 前进（元素化）」** `run_cm(target_cm, mode, elem_no)` + `NOPID_ZONES`
14. 「十四 九宫格」planner（原样移植 D:\work\finals 的算法）
15. 「十五 环岛 / 三叉」`run_cm(..., RM_RING, ...)`（旧环岛代码）/ `fork_run`
16. 「十六 里程表」`LEGS[]` + `ZONES[]` 17. 「十七 主程序」

## 4. 里程表（本次重写的核心）

**按旧固件的格式写**：`odom_take2(&dl, &dr)` 取一帧左右轮增量（cm，带符号）并把计数清零，**谁用谁累加**：

- `run_cm()` / `turn_deg()` / `turn_roll()` / `scan_rot()` / `scan_back()` 各自在本地累 `done` 或 `got`，跟老 `drive_pid` 完全一样；
- `odo_step(&dl,&dr)` 只是 `odom_take2` + 顺手累 `g_odo_total`（整场总里程，仅打印用）；
- `odo_drain()` 直接清表，不计入任何里程（找线、原地转之后调用）。
- 关键规矩（与旧固件一致）：`odom_take2()` **取走即清零**，所以同一时刻只能有一个消费者。每个元素开头 `odo_drain()` 排掉上一动作的残余帧，然后 `run_cm` 的循环自己累 `done`；`turn_deg` / `turn_roll` / `scan_rot` / `scan_back` 各自在开头 `odo_drain()`，不允许两处同时调用。
- `ENC_PER_CM = 1881.3`（2026-12-12 v28 在决赛板上的实车标定值：左 TIM2 硬件四倍频 + 右 PB0/PB1 软件四倍频）。换轮/改细分才需要重标：推 100 cm，串口读 total，`ENC_PER_CM = 实测总计数 / 100`。
- `WHEEL_BASE_CM = 12.8`（决赛车体轮距实测）、`TURN_SCALE = 1.00`：v28 的转角目标就是纯几何 `WHEEL_BASE*0.0174533/deg`（PIVOT_GAIN 100%），所以经验系数归 1；左右轮方向取反 `RIGHT_INVERT/LEFT_INVERT = 0`，编码器符号 `ENC_*_SIGN = -1`（前进为正），都按 v28 标定。

## 5. 镜像接口（用户要求的「所有转向左右翻转」）

**唯一开关**：`MIRROR_DEFAULT`（默认 0 = 正手）；上电 1 s 倒计时里按 **m** 可切换，LED 双闪表示镜像开。

**唯一执行点**：`turn_exec(deg)` → 先 `mir_deg(deg)` 翻号，再按 `TURN_ROLL` 选 `turn_roll()`（不停车边走边转）或 `turn_deg()`（停车原地转）；`mir_deg(d) = g_mirror ? -d : d`。

因此下面这些**自动全部翻转**，不需要各写一份：

- 路线表 `LEGS[].turn` 里每个角度（±90 / ±45 …）
- 九宫格 planner 输出的每一步 90°、进圈/出圈 45°
- 环岛/三角形进出口角度、以及它后面跟的转向（全走 `turn_exec`）
- 三叉左右分支（`fork_run` 用的是 `turn_exec(±FORK_DEG)`）
- 找线时的原地转动（走 `turn_exec`）

**设计决定**：planner 与所有配置数字永远在「正手坐标系」（0=N 1=E 2=S 3=W，顺时针为正），**不做节点/格子坐标镜像**。
一开始写过 `mir_node/mir_cell` 把九宫格入口/出口/目标格也镜像过去，结果是「坐标翻转 + 转向再翻转」双重镜像互相抵消、镜像后反而拿到正手路径，已删除。现场若发现镜像后九宫格进错格，只可能是入口节点填错，不要去改 planner。

## 6. 九宫格（复用原 planner）

配置在 `GridCfg G`（约 1270 行）：

```
G = { n=3, cells={5,7,9}, row=3, col=0, head=0(N), exit_node=3, in45=0(auto), out45=0(auto), cell_cm=40.0 }
```

- 4×4 节点编号 `id = row*4 + col`（0..15），朝向 0..3，状态空间 = 16×4 = 64，代价 `uint16 = legs*64 + turns`，代价表 `g_ap` 8 KB 建在 RAM。
- 三格顺序**全排列 6 种 × 每格 512 编码 × 2 绕向**，三级排序：格边最少 → 转弯最少 → 180° 最少，并列蓄水池抽样随机（避免每次都走同一条）。
- 绕圈只转 3 次（出圈朝向偏 90°，顺时针 −1 / 逆时针 +1）；进圈对齐最多 1 次 90°；45° 度出入口不进状态空间，按边界事件处理（`p in` / `p ou` 参数可在 planner 里强制）。
- 每走一格只用里程判定：`grid_edge(cell_cm * GRID_EDGE_FRAC)`，即走 98% 就转，留 2% 不撞墙。
- 自检：任何一步转向被 `g_turn_cut` 截断 / 走格失败 → `g_grid_fail=1` → 打印 `grid: FAIL, pose lost -> stop` 并停车（不硬跑）。
- `cell_cm` 现场必须量（格边长，默认 **40 cm**：v28 上电强制 40，与 CAD「菱形 120 = 3 格」一致）。

## 7. 环岛与三叉

- **环岛 / 三角形（正三角形，边 50 cm）＝ 沿用之前的环岛代码**：不再拆边、不靠里程拐弯，就是 `run_cm(cm, RM_RING)` 用一套更激进的 PID（`RING_KP=14 / RING_KD=16 / RING_STEER_MAX=620 / RING_WHEEL_MIN=60 / RING_BOOST=140 / RING_SPEED=280`）咬住白线跑完 `ROUTE[]` 里给的长度，跑完 `scan_find_line("after ring")` 确认回到线上。
  这就是老固件 `RING_LEG=18` 那段的做法（当年就是一条 LEG 配激进 PID，不在环里转向）；现场只要改 `LEGS[LEG_RING1/2]` 的 cm（先给 **260** ≈ 五边形周长 5×50 + 顶点过渡，见 §8）。
  环岛内部丢线按 `RM_RING` 处理（保持直行、不扫线），避免内侧虚线触发找线。
- **三叉**（三角形岛，边长 50、夹角 60，入口相对通道偏 30°）：`fork_run(branch)`，1=右分支转 `+FORK_DEG`、2=左分支转 `-FORK_DEG`、0=直行不转，转完 `scan_find_line("after fork")` 重新找线。

## 8. 里程表（路线）——跟旧固件一样一行一段

**数字来源（2026-12-12 晚重算）**：`STM32智能车-github/赛道图/决赛赛道总图-2026-12-12.png` 是 1:1 CAD 出图，按「九宫格菱形一条边 = 219.5 px = 120 cm」标定 **S = 1.83 px/cm**，再用三项带标注的线段反验全部对上（x=1287 竖线 258 px = 141 cm，图上标 140.00；九宫格出口柱 59 px = 32 cm，标 30.00；起点框 58×72 px = 32×40 cm，标 30/40）。长段像素误差约 ±3%，有标注时标注优先。

量出来的赛道骨架（cm，图像坐标 x 右 y 下）：
起点框 30×50 → 出框向北 **50**（标 50.00）→ **45° 倒角 15.5** → 顶部水平向东 **226** 到三叉口（x=342）→ 三叉岛：边 50 / 夹角 60° / 入口偏 30° → 主直道 **150×30**（y=130，x 277..422）→ 九宫格（菱形边 120 = 3 格 × 40，对角线 170）→ 出口缺口 **30 宽 × 80 高** → 直角楼梯：向东 **62** / 向北 **141**（图上标 140.00）→ 双线并行 + 虚线（竖线高 **140**、宽 **75**）→ 三角形环岛 ×2（外框 74×150，边长 50，角上转 60°/72°）→ 下沉 **15** 接底部回程直道 → **冲刺直道 707**（y=230，x 119..826，横穿全场底部向西）→ 回到起点框 = 终点。

```c
typedef struct { uint16_t cm; int16_t turn; } Leg;   /* turn: + 右 / - 左 / 0 不转 */

static const Leg LEGS[] = {
    {  50, +45 },   /*  1 起点框出来向北 50 */
    {  15, +45 },   /*  2 45 度倒角 15.5，转回向东 */
    { 226,   0 },   /*  3 向东 226 到三叉口 */
    {   0,   0 },   /*  4 三叉 3 选 1（FORK_BRANCH） */
    { 150,   0 },   /*  5 主直道 150x30（允许离道区） */
    {   0,   0 },   /*  6 九宫格（planner 自己走） */
    {  30, +90 },   /*  7 出格缺口 30 宽 */
    {  80, -90 },   /*  8 缺口 80 高 */
    {  62, -90 },   /*  9 向东 62 接双线 */
    { 140, +90 },   /* 10 双线并行 + 虚线 */
    {  75,   0 },   /* 11 向东 75 进环岛 */
    { 260,   0 },   /* 12 三角形环岛 1 */
    {  10,   0 },   /* 13 两环连接 */
    { 260,   0 },   /* 14 三角形环岛 2 */
    {  15, +90 },   /* 15 下到底部回程直道 */
    { 707,   0 },   /* 16 冲刺直道 707（向西横穿全场） */
    {   0,   0 },   /* 17 终点 */
};
```

表长合计 **2080 cm**；按 520 PWM（约 45 cm/s）+ 16 个转向 + 九宫格，预计 **85–95 s**，3 分钟限时够用。

表里**只有长度和转角**，跟旧固件 `analog_route.c` 的 `LEGS[]` 同形。特殊段用段号认：

| 宏 | 值 | 跑法 |
|---|---|---|
| `LEG_FORK` | 4 | `fork_run(FORK_BRANCH)`：按分支转 30° 再找线 |
| `LEG_GRID` | 6 | `grid_run()`：九宫格 planner |
| `LEG_RING1/2` | 12 / 14 | `run_cm(cm, RM_RING)`：旧环岛代码（激进 PID 贴线跑完表里的 cm） |
| `LEG_SPRINT` | 16 | `run_cm(cm, RM_SPRINT)`：`SPEED_LAST=999` |
| `LEG_END` | 17 | 停 |

`ZONES[]` 目前只有 `{10, RM_DUAL}`（双线并行 + 虚线：掉一段线只保持直行，别被旁边的虚线带跑）。`RM_BLIND` 的能力仍在（改 `ZONES[]` 就能把某段改成纯码盘盲走），新表默认不用它。

改路线时只改 `LEGS[]` 的数字和这几个段号宏；串口 `s12` = 从第 12 段开始，`o12` = 只跑第 12 段（现场定位用）。

**现场必改的三处**：① 环岛周长 260（贴线跑，跑完 `scan_find_line("after ring")` 是否一次到位）② 冲刺 707（现场实际更短就把收油点提前）③ 三叉分支 `FORK_BRANCH`（现在按 CAD 取 1 = 下切进 150 主直道，现场试 0/1/2）。

## 9. 串口命令（115200 8N1）

| 键 | 作用 |
|---|---|
| g | 立刻开始（不等倒计时） |
| c | 上电 3 s 内进观察模式：循环打印八路 ADC 原值 + 白度（0..1000）+ 偏差 e |
| k | 模拟量标定：3 秒内把车横着扫过白线，自动算每路蓝底/白线、判极性、生成 `ok_mask` |
| t | 电机自检（右+/左+/右−/左−/双+，各 300 PWM 1.2 s；**必须架空**） |
| m | 切换镜像 |
| x | 急停（600 ms 内连按两次才生效，防串口噪声） |
| p | 暂停 / 继续 |
| s12 / o12 | 从第 12 元素开始 / 只跑第 12 元素 |

## 10. 现场调参顺序（不要跳步）

1. **编码器**：推车 100 cm，核对 `ENC_PER_CM`（当前 **1881.3**，v28 标定值）；推车左右轮读数都要**增加**，反了就翻 `ENC_LEFT_SIGN / ENC_RIGHT_SIGN`。
2. **转向**：原地 `t` 前后各转 90°，量实际角度；v28 用纯几何（`TURN_SCALE=1.00`），转不够就往下调这个数（0.9 → 0.85 …）；左右不均匀调 `RIGHT_INVERT/LEFT_INVERT`（决赛板按 v28 是 0/0）。
3. **灰度**：先 `c` 看原始 ADC（蓝底应 ≈3650..4095、白线 ≈220；差不足 `CAL_MIN_SPAN=300` 的那一路会被判废），再按 `k` 3 秒扫线标定（`ok_mask` 要打成 0xFF）；白线居中时 `e` 应在 0 附近，左右移动车身看 `e` 是否 -35…+35 单调变化；方向反了改 `SENSOR_REVERSE`。
4. **直行 PID**：先 `KP`（5.5）加到能咬线，再 `KD`（7.0）压震荡，`STEER_MAX=400` 是单轮回差上限；速度已按 520 给，直道抖动就降 `SPEED_BASE` 或加 `KD`。
5. **元素长度**：用 `s` / `o` 单元素跑，按串口打印的 `walked` 与实际差改 `ROUTE[].cm`。
6. **九宫格**：先量 `cell_cm`，再确认入口节点/朝向/出口节点；镜像赛道记得按 m 切镜像。

## 11. 已知风险 / 未验证项（上真车前务必知道）

- **所有路线长度、格边长、环岛边长都是按图纸估的初值**，没有一条经过实车验证。
- 环岛/三角形用的是**旧环岛代码**（激进 PID 贴线跑固定长度），所以「ROUTE 里那条 EL_RING 的 cm」必须是实测周长 + 顶点过渡；长了会冲出环、短了会提早收油。先按 160 cm 试，看跑完 `scan_find_line("after ring")` 是「on line」还是要扫，再加减。
- 九宫格纯靠里程闭环，没有视觉校正；`cell_cm` 量错 5% 累积到第 9 格就会撞墙（`GRID_EDGE_FRAC=0.98` 只留 2% 余量）。
- 三叉 `FORK_DEG=30` 与「入口相对通道偏 30°」一致，若现场角度不是 30°，先改这个数。
- `SPEED_BASE=520`、`SPEED_LAST=999`（冲刺）——架空试转、先绕桩再上赛道。
- 本固件**没有任何视觉输入**；如果赛题要求视觉（颜色/数字/图像识别），这套方案不满足，需另加传感器或恢复视觉模块。

## 12. 与旧代码的差异（给看惯老代码的人）

| 旧 | 新 |
|---|---|
| `LEGS[]` 29 段 cm/turn + `NO_SCAN_ZONES` + `NOPID_ZONES` | **同一张「一行一段」表，13 段**（`Leg {cm, turn}`），特殊段靠段号宏认（`LEG_FORK / LEG_GRID / LEG_RING1/2 / LEG_SPRINT / LEG_END`），普通段再用 `ZONES[]` 标盲走/双线 |
| `drive_pid(target, leg_no, stop)` 一个大函数 | `run_cm(target, mode, elem)`，mode 决定丢线策略（跟随/盲走/九宫格/双线/环岛/冲刺） |
| 里程 `g_odo` 各段自增，转弯单独算 | 与旧一样：取走即清零、单消费者本地累加；另加 `g_odo_total` 只供打印（见 §14 / §15） |
| 转弯散落各处 `turn_deg` | 全部收口到 `turn_exec`（镜像唯一入口） |
| 九宫格/环岛在 D:\work\finals（C 文件另一套） | 全部并入本文件，Keil 一次编译 |
| 视觉 OpenMV 串口帧 | 无 |
---

## 13. 第二轮代码审查修正（2026-12-12，编译通过后）

改的都是「上真车会炸」的，逻辑全部重新编译验证（0 Error / 0 Warning）：

| # | 问题 | 修法 |
|---|---|---|
| 1 | 环岛 RING_TURN_LAST=1 时 3 边 + 3x120° 累计 360°，出环后又朝第 1 条边 -> 永远出不去 | 改 **0**：3 条边 + 2 次 120° = 净转 240°，末边朝外 |
| 2 | wait_if_paused() 的暂停时间算进超时/堵转计时，暂停 >800 ms 必报假 STALL（九宫格直接 FAIL）；暂停中按 x 不复检 | 新增 g_pause_ms，两处调用点 t0/t_stall += g_pause_ms；暂停后再次 poll_cmd()；暂停期间 odo_drain()（推车不进里程） |
| 3 | 九宫格 goto_state 返回 void，无邻接 / 40 步耗尽 / grid_edge 失败都不置失败 -> 失败后按旧坐标绕圈，甚至返回成功 | goto_state 改 uint8_t（1=真到位），node_step / grid_execute / grid_run 逐级传播；g_abort 与「位姿丢失」分开报（0=ABORT / -1=FAIL） |
| 4 | odom_take2 用 int16_t 收编码器：单帧 >12.14 cm 就翻号（32767/2700）——1 s 串口打印阻塞 13 ms，冲刺 >0.93 m/s 即触发；motor_test 更必翻 | 左 int32_t cl = (int32_t)(int16_t)TIM2->CNT（CNT 每帧清零，16 位安全），右 int32_t cr = enc_r（本来就是 32 位累加器，不要再窄化） |
| 5 | 倒计时里 g 没实现（按了反而推迟）；x 单按即急停，绕过了 600 ms 双击防噪 | 补 g 立即开始；x 与主循环一致走 600 ms 双击判定 |
| 6 | ROUTE[].turn 只有 EL_TURN 用，别的元素填了也被忽略 | 主循环统一：if (rc > 0 && el->turn != 0) rc = turn_exec((float)el->turn);（EL_TURN 分支只置 rc=1） |
| 7 | NOPID_ZONES 里有元素 2 的条目，但元素 2 是 EL_FORK，根本不过 run_cm | 删掉该死配置 |
| 8 | 段中丢线判据 LEG_EDGE_CM=20 左右各留 20 cm，35 cm 的元素窗口为 0 -> 永远进不了「段中找线」 | 边界改 LEG_EDGE_CM * 0.5f（10 cm） |
| 9 | G.head 是死配置，且「进格前车头 = 对角方向」这个前提无任何校验 | **只加诊断不改行为**：开跑前打印 grid: entry diag=N plan h0=? in45=? cfg head=?，现场对照；不硬拦是因为 45° 进出角本身不在状态空间里，硬拦容易误判 |

**仍保留、故意的做法**：段中丢线首扫方向 = -g_last_pid_dir（旧代码同写法，实车验证过）；g_ms / enc_r 的 1 ms 竞态无害；t_junc 不归零，靠 millis() 差值自然过期。

**上电第一条命令**：架空 -> t（电机自检）-> c（看灰度）-> k（扫线标定）-> o1 起逐条单元素跑，把 LEGS[].cm 校准完再整条跑。


---

## 14. 第三轮：按你的要求改回「旧格式」（2026-12-12）

| 要求 | 落法 |
|---|---|
| 里程表按之前的格式写 | 恢复旧固件的 `odom_take2(&l, &r)`：每次取一帧左右轮增量并清零，本地累加 done；`g_odo_total` 只做总里程打印；`odo_drain()` 只清表不计数 |
| 三角形用之前的环岛代码 | 删掉「3 边 + 3×120°」的 ring_run，`EL_RING` 直接 `run_cm(cm, RM_RING)`：一套激进 PID（14/16/620/60/140/280）咬线跑完 ROUTE 里给的长度，跑完 `scan_find_line("after ring")`。ROUTE 里两条环岛长度改 160 cm（3×50 + 顶点过渡，待现场标定） |
| 转向套用原本固件的方案 | `turn_deg()`（停车原地转，`TURN_SCALE=0.68`）与 `turn_roll()`（不停车边走边转，`TURN_ROLL_R/PWM/ADV/TURN_SCALE_ROLL`）按旧固件原样搬回；`turn_exec()` 先镜像翻号再二选一，`TURN_ROLL` 默认 **0**（老固件 v1.4.2 的实车结论：滚转半径大经常丢线）；`g_trim_cm` 恢复：滚转已前进的距离从下一元素里扣掉 |

顺带修回：`ENC_LEFT_SIGN` 改回 **(-1)**（旧硬件左编码器反向计数；原来是 +1，左边里程算成负数，`(dl+dr)/2 ≈ 0`，元素永远跑不完）。**上电第一件事：架空推车 100 cm，看 total 是否 +100、左右轮都在增加**，不对就改这两个 sign。

编译：`Code=24290 RO-data=3782 RW-data=52 ZI-data=10892`，**0 Error / 0 Warning**。

现场顺序不变：架空 -> `t` -> `c` -> `k` -> `o1…` 逐条校长度；`m` 切镜像；`p` 暂停（暂停时长已从超时里扣掉）；`x` 连按两次急停。

---

## 15. 第四轮：里程表改回旧固件的 `{ cm, turn }` 一行一段（2026-12-12）

上一轮我把「里程表」理解成编码器读写格式（`odom_take2`），这轮按你的意思改成**路线表**：表里只有长度和转角，一行一段，形式和旧固件 `analog_route.c` 的 `LEGS[]` 完全一致；数字换成新固件/新赛道的。

| 旧固件 | 新固件 |
|---|---|
| `typedef struct { uint16_t cm; int16_t turn; } Leg;` | 同形，字段名一致 |
| `{ 85, +90 },` 一行一段 | 同形，13 段 |
| 环岛靠 `RING_LEG` 段号认 | `LEG_RING1 / LEG_RING2` |
| 岔路关 PID 靠 `NOPID_ZONES` | `ZONES[] = {{4,RM_BLIND},{8,RM_DUAL}}` |
| 虚线不扫线靠 `NO_SCAN_ZONES` | 并入 `ZONES` 的 `RM_DUAL` |
| 特殊处理散在 `main` 里按段号判断 | 同：`main` 里 `seg == LEG_*` 分发 |

`Elem` 结构、`EL_*` 种类宏、表里的 `name` 字段全部删掉（名字挪到 `leg_name(seg)`）；`main` 的 `switch (el->kind)` 换成 `if (seg == LEG_*)` 链；串口打印也改成按段号打 `cm/turn`。

编译：`Code=24630 RO-data=3634 RW-data=52 ZI-data=10892`，**0 Error / 0 Warning**。

---

## 16. 第六轮：改回决赛扩展板接线（CD4051 模拟量，2026-12-12）

你说「决赛扩展板，CD4051」——上一轮按 YAHBOOM 数字模块改的那一版作废，驱动层整章按决赛那块 JiaYou 扩展板重写（§2 的接线表已经是新值，本节记录改了什么、为什么）。

| 项 | 初赛（旧） | 决赛板（现行） |
|---|---|---|
| PWM | TIM1 CH1(PA8) / CH4(PA11) | **TIM3 CH1(PA6 右) / CH2(PA7 左)**，PSC/ARR 仍是 71/999 → 1 kHz；TIM3 是通用定时器，不需要 BDTR/MOE |
| 方向 | PB12..PB15 | 左 **AIN1=PB6 / AIN2=PB5**，右 **BIN1=PB7 / BIN2=PB8** |
| 左编码器 | PB6/PB7 + TIM4 | **PA15/PB3 + TIM2 部分重映射**（AFIO->MAPR 的 TIM2_REMAP=01），编码器模式 3 |
| 右编码器 | PB8/PB9 + EXTI9_5 | **PB0/PB1 + EXTI0/EXTI1**（两个向量，共用一个状态表 ISR），软件四倍频不变 |
| 灰度 | 数字直读 PA0..PA7 | **CD4051 地址 PA4/PA5/PA8 + OUT → PA3 = ADC1_IN3**，整章恢复模拟量 |
| 串口波特率 | 写死 BRR=0x271 | UART_BAUD（默认 115200u）+ 宏自动算 BRR |

关键实现点：

- **关 JTAG 留 SWD**：AFIO->MAPR = (MAPR & ~((7u<<24)|(3u<<8))) | (2u<<24) | (1u<<8)——SWJ_CFG=010 关 JTAG，TIM2_REMAP=01 把 CH1/CH2 挪到 PA15/PB3。不关 JTAG 这两个脚永远是 JTDI/JTDO，左编码器读不到数。
- **右编码器 ISR**：EXTI0_IRQHandler / EXTI1_IRQHandler 都调同一个 enc_r_isr()，读一次 GPIOB->IDR 取 PB0/PB1 组成 2 位状态，查 Q[4][4] 状态表得 ±1/0，4 倍频。
- **里程表接口没变**：仍是 odom_take2(&l,&r) / odo_step / odo_drain，只是底层从 TIM4 换成 TIM2、从 EXTI9_5 换成 EXTI0/EXTI1。
- **ADC 三坑照抄初赛**（兼容片必踩）：① 只写 SWSTART 不启动，必须 EXTSEL=111 + EXTTRIG 再写 SWSTART；② 不看 EOC，触发后 busy_us(60) 固定等再读 DR；③ 校准完成标志不可靠，RSTCAL/CAL 后只用 delay_ms 等。
- **PA0 硬连 3.3V**：adc_init() 里先把 GPIOA->CRL 低 16 位清零（PA0..PA3 = 模拟输入），再把 PA4/PA5 配推挽、CRH 低 4 位配 PA8；PA6/PA7 的 PWM 复用保留不动。
- 上电自检又改回打 ADC：adc ch0..ch7 + white 0..1000；k 键恢复成「3 秒扫白线」标定，兜底值是蓝底 4095 / 白线 175。

编译：Code=24794 RO-data=3618 RW-data=52 ZI-data=10892，**0 Error / 0 Warning**。

**换板的现场第一件事（顺序别跳）**：① 架空按 c 看八路 ADC（蓝底 ≈3650..4095、白线 ≈220）；② 按 k 扫线标定，ok_mask 必须是 0xFF；③ 推车 100 cm 核对 ENC_PER_CM（已按 v28 改成 1881.3），左右轮都要读数增加；④ 原地转 90° 核对 TURN_SCALE（v28 是纯几何 1.00，轮距 12.8 cm）。

## 17. 第七轮：套用 v28 固件里的实车标定（2026-12-12）

`决赛/固件v28/main.c` 是现场跑过的决赛固件（同底盘、同 JiaYou 扩展板、同编码器），里面的标定值直接搬过来：

| 项 | analog2 原值 | v28 标定值 | 说明 |
|---|---|---|---|
| ENC_PER_CM | 2700.0 | **1881.3** | 决赛板实测（左 TIM2 硬件四倍频 + 右 PB0/PB1 软件四倍频） |
| WHEEL_BASE_CM | 12.8 | 12.8 | 已一致 |
| TURN_SCALE | 0.68（初赛经验值） | **1.00** | v28 转角目标 = WHEEL_BASE*0.0174533/deg，纯几何、PIVOT_GAIN 100%，无经验系数 |
| RIGHT_INVERT / LEFT_INVERT | 1 / 1 | **0 / 0** | 决赛板方向脚不取反；v28 的 motor_set 与我们的实现逐脚一致 |
| ENC_RIGHT_SIGN / ENC_LEFT_SIGN | +1 / +1 | **-1 / -1** | v28 两个轮子都是 enc_*_cm = -raw/ENC_PER_CM（前进为正） |
| GRID_CELL_CM | 28 | **40** | v28 上电强制 g_p.cell_cm = 40；与 CAD「菱形 120 = 3 格」吻合 |
| WHEEL_MIN | 160 | **150** | v28 直行差速下限 wmn = 150 |
| TURN_ROLL_R / TURN_ROLL_PWM | 20.0 / 320 | **11.9 / 358** | v28 HALF 档内轮 = 外轮×3/10（2026-12-08 实测 R 19.2→11.9 cm）；358 让外轮≈550、内轮≈165。TURN_ROLL 仍默认 0（停车原地转），要用不停车转再打开 |

编译：Code=24762 RO-data=3618 RW-data=52 ZI-data=10892，**0 Error / 0 Warning**。

**v28 里有、但我没动的地方（要你定）**：

- **速度**：v28 现场值 cruise=999 / slow=700 / creep=300，而且注释里实测「creep=300 起不动：左轮只走 1.3 cm、右 19.9 cm，抬到 550」。你之前定的是基础速度 520，我没改；**520 离 550 这个起步下限很近**，实车若起步打滑、一边走一边不走，就把 SPEED_BASE 提到 550～700。
- **九宫格参数**：v28 是 GRID_PRESET "159"（目标格 1/5/9）、exit_node=15（节点 3,3）、in45=1 / out45=1（都右偏 45°）、入口 (0,0) 朝北、eft=60；我们现在是 cells={5,7,9}、exit_node=3、in45/out45=0(auto)、入口 (3,0) 朝北。两套不能混用，按现场「九宫格入口从哪边进、哪个角是 1 号格」定。
- **三叉分支编码**：v28 的 f 参数是「0 左 / 1 直行 / 2 右」，默认 1 = 直行；我们的 FORK_BRANCH 是「0 直行 / 1 右 / 2 左」，默认 1 = 右。数值不能直接照抄。
- **进格前里程**：v28 是「循迹 50 cm + 盲走 60 cm」就进格（GRID_AT_CM=0，靠视觉 ev=7 触发）。我们纯里程，LEGS[1..5] 现在是 70 + 45 + 55 + 45，现场要按 o 分段核对，尤其 eft=60 那段（三叉口 → 入格点）。

**上电自检顺序不变**：架空 → t 电机自检 → c 看八路 ADC → k 扫线标定 → o<段号> 单段核对长度 → 整条跑。
