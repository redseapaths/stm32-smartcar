# 决赛核心代码 · 三段实现（待 review）

> 生成时间 2026-12-09 · 对应固件 `D:\work\finals\Core\Src\main.c`（FLASH 24,888 B / RAM 13,720 B，0 错 16 警）

## 一、总体约定

| 项 | 值 |
|---|---|
| 车轮 | 左 = TB6612 A 路（PWM=PA7/TIM3_CH2，方向 PB6=AIN1、PB5=AIN2）；右 = B 路（PWM=PA6/TIM3_CH1，方向 PB7=BIN1、PB8=BIN2） |
| 编码器 | 左 PA15/PB3（TIM2 部分重映射），右 PB0/PB1（EXTI 4 倍频） |
| 标定 | `ENC_PER_CM = 2700`，`WHEEL_BASE_CM = 12.8`，`TURN_CNT_PER_DEG = 603` |
| 视觉链路 | USART3 115200（硬件 PB11 + 软件采样 PB10，双通道） |
| 蓝牙 | USART1 9600（PA9/PA10） |

**帧格式（新 10 字节 / 旧 8 字节双兼容）**

```
新: AA 55 | e_lo e_hi | conf | ev | ang | dir | seq | xor     (xor = AA^55^buf0..6)
旧: AA 55 | e_lo e_hi | conf | ev | seq | xor                  (xor = AA^55^buf0..4)
```

事件码 `ev`：`0` 有线段 / `1` 拐点（带 ang、dir）/ `2` 全区丢线 / `3` 近端丢 / `4` 十字（任意角度，直行）/ `5` 终点（固件已不判）

---

## 二、第一段：视觉端事件识别（`决赛\视觉\main_v11.py`）

1. 三条 ROI：`BAND_F(0,70,320,60)` 判丢线、`BAND_N(0,150,320,62)` 算 e、`BAND_B(0,210,320,30)` 判事件。
2. `e = (bN.cx() - 160) * 10`（0.1 px 单位），固件里 `ef = e * 0.1f` 换算成 px。
3. **拐点 vs 十字（任意角度）**：沿入射段主轴 `tan(θ)` 从 `bN.cx(), bN.cy()` 外推到 y=222..236 采样 8 点：
   - 命中 ≥5 → 线穿过去 = 十字 → `ev=4`（直行）；
   - 命中 ≤4 且底部横线宽 ≥60 → 拐点 → `ev=1`，`ang = |θ_bottom − θ_near|`（3 帧中值，夹 25°~150°），`dir = 1 if bB.cx() >= cx else 0`。
4. 底部 `w >= 300` 判终点 → `ev=5`（固件侧已不使用）。
5. 输出 10 字节帧，30 帧打印一次 `e/ev/ang/dir`。

**已知风险**：`blob.rotation()` 对短 blob（h<14）不可靠 → `seg_angle()` 返回 None 时不更新角度（保留上次）；两线粘连时需靠“延长线采样”而不是形状判据。

---

## 三、第二段：主控转弯原语（`main.c:396` / `main.c:534`）

```c
static void motor_brake_side(int right);   /* IN1=IN2=1 短接制动，只动一侧 */
static void pivot_turn(int right, int16_t deg);
```

`pivot_turn` 逻辑：

1. `target = deg * TURN_CNT_PER_DEG * PIVOT_GAIN_PCT/100`（单位：编码器计数）；
2. 每 1 ms：外轮 `motor_set(outer, 0)`（右转时左轮为外轮），内轮 `motor_brake_side()`；
3. `travel = (enc_outer_cm() - 起点) * ENC_PER_CM`，`travel >= target` 退出；
4. 超时 2500 ms 强退，`motor_brake()` + 12 ms 稳定。

常量：`PIVOT_SPEED 999`、`PIVOT_GAIN_PCT 100`。

**注意点**：弧长 = 轮距 × 角度(rad)，90° → 20.1 cm → 54,270 counts；滑移会让实际转角小于推算，用 `PIVOT_GAIN_PCT` 补偿。

---

## 四、第三段：事件路由（`main.c:1750` 附近，`st_track_step()`）

```c
#if SRC_VISION
    if (g_vis_ev == 2u) { lost = 1u; }
    if (g_vis_ev == 1u && (int32_t)(g_ms - g_pivot_lock) >= 0) {
        uint8_t a = g_vis_ang; if (a < 25u) a = 90u; if (a > 150u) a = 150u;
        motor_brake(); delay_ms(25u);
        pivot_turn((int)g_vis_dir, (int16_t)a);
        g_pivot_lock = g_ms + 250u;
        return;
    }
#endif
```

- `ev=4` **不做事** = 直行；终点判定整段删除（用户要求：冲过终点）。
- `g_pivot_lock` 250 ms 冷却，防止同一个拐点连续触发两次。
- 丢线仍走原 `ST_LOST`（600 ms 后进入找线）。

---

## 五、需要 review 的点

1. `pivot_turn` 里每 1 ms 调 `motor_set` + `motor_brake_side` 是否会与 TIM3 PWM 冲突（CCR 写入顺序）。
2. 右转时 `motor_set(outer, 0)` 会把右轮设成 0 短暂“通电但占空比 0”，是否应与 `motor_brake_side` 合并成一次写。
3. 旧帧兼容分支的误判概率（`buf[6]==AA && buf[7]==55` 巧合命中）。
4. `ev==1` 在 `edge_run()`（九宫格走边）里同样会触发 `pivot_turn` 吗？——不会，因为该分支只在 `st_track_step` 里；需确认九宫格段是否也该响应拐点。
5. 视觉端 `ang` 在 45° 拐角时是否会被夹到 25°，导致转弯不足。
