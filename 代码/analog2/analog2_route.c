/* ============================================================
 *  analog2_route.c - 决赛纯灰度版：里程表 + 九宫格规划器 + 镜像接口
 *
 *  设计：
 *    1. Keil 工程（analog2.uvprojx）开发，不依赖 CubeMX
 *    2. 纯八路灰度（CD4051 八选一 + ADC1_IN3 模拟量），无视觉
 *    3. 路线由普通/镜像两张里程表按 g_mirror 自动选择；九宫格沿用旧 planner
 *       （4x4 节点 / 64 状态代价表 / 绕圈 4 边 + 3 次 90 度）
 *    4. 镜像接口：MIRROR_DEFAULT 或上电按 m 切换；所有转向只在
 *       turn_exec() 一处左右翻转
 *    5. 基础速度 520
 *
 *  硬件（决赛扩展板）：
 *    PA6  TIM3_CH1 PWM 右轮      PA7  TIM3_CH2 PWM 左轮
 *    PB6/PB5  左轮 AIN1/AIN2     PB7/PB8  右轮 BIN1/BIN2
 *    PA15/PB3 左编码器（TIM2 部分重映射，编码器模式 3，硬件四倍频）
 *    PB0/PB1  右编码器（EXTI0/EXTI1 双边沿，软件四倍频）
 *    PA4/PA5/PA8  CD4051 地址 AD0/AD1/AD2    PA3 = ADC1_IN3（灰度 OUT）
 *    PA9/PA10  USART1 调试口（总开关 UART_DEBUG_EN 默认 0=关闭）  PC13 LED（低电平亮）
 *    PB10/PB11 MPU6050 软件 I2C（SCL/SDA），只给原地转向做偏航角闭环；
 *              模块 VCC=3.3V、GND、AD0 接地(地址 0x68)，外接上拉由模块自带
 *    PA0 硬连 3.3V，不能当 IO；PA13/PA14 只留 SWD（上电关 JTAG）
 *    TB6612 的 STBY 硬接 5V；停车 = PWM=0 且 IN1=IN2=高（短接制动）
 *
 *  串口调试（仅 UART_DEBUG_EN=1 时存在；默认关闭，以下命令均不生效）：
 *    上电等待窗口（AUTO_START_MS）内任意键取消自动起跑，随后：
 *      g 立刻开始          l 打印完整路线表     k 标定（扫过白线）
 *      c 观察模式          t 电机自检           m 切换镜像
 *      s<段> 从该段开始    o<段> 只跑该段
 *      n 切换里程来源（双轮/单轮）  y 原地 4x90 度测试
 *      q/r 单轮测试  w 分档测试  d 双轮测试  i 静态自检  z 编码器符号自检
 *      u 陀螺仪监视/重新标定（内: z 归零 yaw / c 静止重标 bias / s 翻转向符号 / x 退出）
 *      a/b 翻左右编码器符号  e/f 翻左右电机方向  x 连按两次中止
 *    运行中：p 暂停/继续；x 在 600ms 内连按两次中止。
 *
 *  转向符号：+ 右转（顺时针），- 左转（逆时针）。
 *  里程表分普通 LEGS_NORMAL / 镜像 LEGS_MIRROR 两张，由 g_mirror 自动选表；
 *  两表段号一致，转向角仍只在 turn_exec() 一处按 g_mirror 翻号。
 * ============================================================ */

#include "stm32f10x.h"
#include <math.h>

/* ---------- 串口调试总开关 ----------
 * 0 = 关闭全部串口调试：不初始化 USART1/PA9/PA10，不读按键命令，不写日志，
 *     不上报遥测；所有 uart_* / boot_tx_* / runlog_* 调用在编译期直接消失。
 *     上电自动立即跑，仅保留 LED 闪码与停车保护。
 * 1 = 恢复原来的串口日志、菜单命令、陀螺监视与暂停/中止功能。
 * 改回 1 即可恢复调试；关闭期间下列调用都无运行时开销。 */
#define UART_DEBUG_EN    0

/* 编译时间戳：两次开机打印不一样 = 烧进去的不是同一个 bin */
#if UART_DEBUG_EN
static const char BUILD_STAMP[] = __DATE__ " " __TIME__;
#endif

/* 上电先进入「编码器里程测试模式」，发 x 退出后进入正常菜单。
 * 标定编码器 / 排查丢脉冲时设 1；正常比赛设 0。 */
#define ODO_TEST_BOOT   0

static void delay_ms(uint32_t ms);
static void motor_set(int32_t right, int32_t left);
static void motor_stop(void);
static void odom_take2(float *lcm, float *rcm);
static uint8_t grid_center_line(void);   /* 第3段途中对准复用九宫格的灰度居中 */

/* ==================== 路线表：改路线 / 改转向只改这里 ==================== */

/* 特殊段号：九宫格那一段在表里的行号（其余段号自动跟着表走） */
#define LEG_GRID     8

typedef struct {
    uint16_t cm;      /* 这一段要走多少厘米 */
    int16_t  turn;    /* 段末转角，+ 右 / - 左 / 0 不转 */
} Leg;

/* 普通赛道里程表（g_mirror=0）：按普通赛道实测填写。
 * 相对原表只改三处：第 9 段 -2cm、第 10 段 -3cm、第 11 段 +3cm。 */
static const Leg LEGS_NORMAL[] = {
/*  #    cm   turn   段落说明 */
    {  63,   +90 },   /*  1  起点框出框 */
    {   0,    +0 },   /*  2  空段（占位） */
    { 228,     0 },   /*  3  主直道 -> 三叉 */
    {   0,  -120 },   /*  4  三叉：原地左转进入 */
    {  40,  -140 },   /*  5  三叉短边 */
    {  78,  -125 },   /*  6  三叉长边 */
    { 142,     0 },   /*  7  主直道 -> 九宫格 */
    {   0,     0 },   /*  8  九宫格（planner，cm 被忽略） */
    {  25,   +90 },   /*  9  出九宫格（普通：27-2） */
    {  53,   -90 },   /* 10  楼梯段 1（普通：56-3） */
    {  82,   -90 },   /* 11  楼梯段 2（普通：82+3） */
    { 130,   +90 },   /* 12  双线并行 */
    { 110,     0 },   /* 13  双线后直道 */
    {   0,  +140 },   /* 14  环岛前原地右转 */
    {  52,   -60 },   /* 15  岛 1 第 1 边（普通循迹）*/
    {  84,   +72 },   /* 16  岛 1 第 2 边 */
    {  0,      0 },   /* 17  岛 2 第 3 边（空段） */
    {  38,   -18 },   /* 18  岛 2 第 4 边（普通循迹）*/
    {  15,   +80 },   /* 19  出岛转向 */
    { 715,     0 },   /* 20  冲刺直道 */
    {   0,     0 },   /* 21  终点 */
};

/* 镜像赛道里程表（g_mirror=1）：与拆分前的原表逐字相同，不改任何数字。
 * turn 仍按原表填写，物理左右由 turn_exec() 里的 mir_deg() 翻转。 */
static const Leg LEGS_MIRROR[] = {
/*  #    cm   turn   段落说明 */
    {  63,   +90 },   /*  1  起点框出框 */
    {   0,    +0 },   /*  2  空段（占位） */
    { 228,     0 },   /*  3  主直道 -> 三叉 */
    {   0,  -120 },   /*  4  三叉：原地左转进入 */
    {  40,  -140 },   /*  5  三叉短边 */
    {  78,  -125 },   /*  6  三叉长边 */
    { 142,     0 },   /*  7  主直道 -> 九宫格 */
    {   0,     0 },   /*  8  九宫格（planner，cm 被忽略） */
    {  27,   +90 },   /*  9  出九宫格 */
    {  56,   -90 },   /* 10  楼梯段 1 */
    {  82,   -90 },   /* 11  楼梯段 2 */
    { 132,   +90 },   /* 12  双线并行 */
    { 110,     0 },   /* 13  双线后直道 */
    {   0,  +140 },   /* 14  环岛前原地右转 */
    {  52,   -60 },   /* 15  岛 1 第 1 边（普通循迹）*/
    {  84,   +72 },   /* 16  岛 1 第 2 边 */
    {  0,      0 },   /* 17  岛 2 第 3 边（空段） */
    {  38,   -18 },   /* 18  岛 2 第 4 边（普通循迹）*/
    {  15,   +80 },   /* 19  出岛转向 */
    { 715,     0 },   /* 20  冲刺直道 */
    {   0,     0 },   /* 21  终点 */
};

/* 两张表段数必须一致；段号自动跟着表走：最后一段 = 终点，倒数第二段 = 冲刺直道 */
#define LEG_N_NORMAL ((int)(sizeof(LEGS_NORMAL) / sizeof(LEGS_NORMAL[0])))
#define LEG_N_MIRROR ((int)(sizeof(LEGS_MIRROR) / sizeof(LEGS_MIRROR[0])))
typedef char leg_table_count_must_match[(LEG_N_NORMAL == LEG_N_MIRROR) ? 1 : -1];
#define LEG_N        LEG_N_NORMAL
#define LEG_SPRINT   (LEG_N - 1)
#define LEG_END      (LEG_N)

/* 开机从第几段开始执行（1..LEG_N）。1 = 从头跑，8 = 直接从九宫格开始。
   ONLY_ELEM=1 时只跑这一段就结束；0 = 从这段一直跑到终点。
   开机窗口内也能用串口发 s<段> / o<段> 临时覆盖。 */
#define START_ELEM 1
#define ONLY_ELEM  0

/* ==================== 禁止 PID 区间表：改盲走 / 岔路只改这里 ==================== */

/* 元素 elem 内 done（cm）落在 [from,to) 时：
 *   - 偏差 pid 强制清零，只按里程直走；
 *   - no_scan=1 时该窗口内丢线视为正常：不扫线、不刹车、不累计丢线。
 * elem 与当前里程表行号一致（1..LEG_N）。 */
typedef struct { uint8_t elem; float from; float to; uint8_t no_scan; } NoPidZone;
static const NoPidZone NOPID_ZONES[] = {
    {  1,  20.0, 999.0, 0u },
    {  2,  0.0, 999.0, 0u },
    {  3,  18.0,  88.0, 1u },   /* 盲走区：丢线不扫线 */
    {  3, 130.0, 150.0, 0u },
    { 16,  40.0,  55.0, 0u }, 		/* 岔路 */
};
#define NOPID_N ((int)(sizeof(NOPID_ZONES) / sizeof(NOPID_ZONES[0])))

/* ==================== 限速区间表：某一段的某几厘米降速 ==================== */
/* 只影响直行基准速度，不影响原地转（SPEED_TURN）。区间 [from,to)，单位 cm。
 * 从静止进限速区时前 SLOW_LAUNCH_CM 用 SLOW_LAUNCH_PWM 起步（300 带不动）。 */
typedef struct { uint8_t elem; float from; float to; uint16_t speed; } SlowZone;
static const SlowZone SLOW_ZONES[] = {
    /* 直行限速区：{ 元素号, 起点cm, 终点cm, PWM }，区间 [from,to)，只压低不抬高。 */
    {  3u,  0.0f,  20.0f, 320u },   /* 第 3 段前 20cm 限速 320 */
    { 15u,  0.0f, 999.0f, 520u },   /* 第 15 段全段限速 520 */
    {  0u, 0.0f, 0.0f, 0u },        /* 占位行：elem 0 永不匹配，开机打印按 SLOW_N-1 计数 */
};
#define SLOW_N ((int)(sizeof(SLOW_ZONES) / sizeof(SLOW_ZONES[0])))
#define SLOW_LAUNCH_CM   3.0f
#define SLOW_LAUNCH_PWM  420

/* 第3段途中灰度对准：累计前进到该里程时停车，用八路灰度原地小脉冲把白线拉回正中，
 * 只做一次，之后继续走完本段。近距离调整复用 grid_center_line() 的容差/PWM/脉冲参数。 */
#define SEG3_GRAY_ALIGN_CM  15.0f

/* ==================== 一、可调参数 ==================== */

/* ---------- 镜像接口 ---------- */
/* 0 = 普通赛道，使用 LEGS_NORMAL；1 = 镜像赛道，使用 LEGS_MIRROR 且所有转向左右翻转。
 * 上电等待窗口（AUTO_START_MS）内按 m 可临时切换。 */
#define MIRROR_DEFAULT  1

/* ---------- 底盘标定 ---------- */
#define ENC_PER_CM_L     2682.0f  /* 左轮 计数/厘米：2026-12-13 推车 100cm 实测 268205 counts */
#define ENC_PER_CM_R     2656.0f  /* 右轮 计数/厘米：2026-12-13 推车 100cm 实测 265598 counts */
#define ENC_PER_CM       2669.0f  /* 左右平均，只用于诊断打印；里程一律走 _L/_R */
#define WHEEL_BASE_CM    12.8f    /* 左右轮中心距 */
#define TURN_SCALE_LEFT  0.85f    /* 左转（物理逆时针）转角系数：1.00=纯几何，实测偏大改小 */
#define TURN_SCALE_RIGHT 0.85f    /* 右转（物理顺时针）转角系数。
                                   * turn_exec() 先 mir_deg()，turn_deg()/scan_rot() 收到的
                                   * deg/dir 已是物理方向，按符号选系数即自动兼容镜像 */
#define RIGHT_INVERT     0        /* 1 = 右轮电机方向取反 */
#define LEFT_INVERT      0        /* 1 = 左轮电机方向取反 */
#define ENC_RIGHT_SIGN   (-1)     /* 右轮原始计数符号（推车前进为负时取 -1） */
#define ENC_LEFT_SIGN    (+1)     /* 左轮原始计数符号（推车前进为正时取 +1） */

/* 运行时可调的四个方向开关（上电 READY 里按 a/b/e/f 翻转，用来现场对方向） */
static uint8_t g_inv_l = LEFT_INVERT;
static uint8_t g_inv_r = RIGHT_INVERT;
/* 里程表用哪一路：0 = 双轮平均，1 = 仅右轮，2 = 仅左轮 */
static uint8_t g_odo_src = 0;
static int8_t  g_esl   = ENC_LEFT_SIGN;
static int8_t  g_esr   = ENC_RIGHT_SIGN;

/* ---------- 速度（基础速度 520） ---------- */
#define SPEED_BASE       720       /* 直行基准 PWM */
#define SPEED_TURN       720       /* 原地转 */
#define SPEED_MIN        300       /* 快到位降速 */
#define WHEEL_MIN        320       /* 内侧轮最低速，避免停死被拖 */
#define DECEL_CM         10.0f     /* 剩这么多厘米开始减速 */
#define GRID_TAIL_DECEL_CM  21.0f  /* 九宫格格边专用：距格边终点多少cm开始从SPEED_BASE连续降到SPEED_MIN */
#define PID_TAIL_CM      10.0f   /* last cm of every element: PID off, go straight into the turn */
#define SPEED_LAST       999       /* 冲刺段 PWM */

/* ---------- 不停车转弯（TURN_ROLL=1 才启用）----------
 * 到拐点不刹车，外轮快、内轮慢，边走边画弧。
 * 转弯中车会前进，所以用 TURN_ROLL_ADV 提前开转，已走距离从下一元素扣除（g_trim_cm）。 */
#define TURN_ROLL        0         /* 0 = 停车原地转（默认） 1 = 不停车边走边转 */
#define TURN_ROLL_R      11.9f     /* 弧线半径 cm（按内轮 = 外轮*3/10 反算） */
#define TURN_ROLL_PWM    358       /* 中心线速度（外轮 550 / 内轮 165 反算） */
#define TURN_ROLL_ADV    10.0f     /* 提前量 cm */
#define TURN_SCALE_ROLL  1.00f     /* 弧线角度修正（仅 TURN_ROLL=1 使用；
                                    * 默认的停车原地转请改 TURN_SCALE_LEFT/RIGHT） */
#define TURN_TRIM_NEXT   1         /* 1 = 把转弯中已前进的距离从下一元素扣除 */

/* 转弯时已经走出去的“沿新方向”距离，由 turn_roll 填，下一元素开头消耗 */
static float g_trim_cm = 0.0f;

/* ---------- 循迹 PID ---------- */
/* e 用白度加权算，范围约 -35..+35（偏一路约 5，偏到边上 35） */
#define KP               5.5f
#define KI               0.0f
#define KD               7.0f
#define STEER_MAX        400
#define STEER_SIGN       (+1)

/* ---------- 环岛段：已取消，不把任何段设为环岛段 ----------
 * is_ring_elem() 恒返回 0：所有段一律使用普通段的参数。
 * 下面的激进 PID 参数只保留作历史配置，不再有任何段会走该分支。 */
#define RING_KP         14.0f
#define RING_KD         16.0f
#define RING_STEER_MAX  620
#define RING_WHEEL_MIN  60
#define RING_BOOST      140
#define RING_BOOST_E    25
#define RING_SPEED      SPEED_BASE

static uint8_t is_ring_elem(int elem_no)
{
    (void)elem_no;
    return 0u;
}

/* ---------- 八路灰度：CD4051 八选一 + ADC1_IN3 ---------- */
#define SENSOR_N         8
#define SENSOR_REVERSE   0         /* 1 = X1 装在车身右侧，误差翻号 */
#define MUX_AD0_PIN      4         /* PA4 = 4051 地址 AD0 */
#define MUX_AD1_PIN      5         /* PA5 = 4051 地址 AD1 */
#define MUX_AD2_PIN      8         /* PA8 = 4051 地址 AD2 */
#define ADC_CH           3         /* PA3 = ADC1_IN3（灰度 OUT） */
#define CAL_MIN_SPAN     300       /* 白线-蓝底 至少差这么多 ADC，否则这路算废 */
#define LINE_V           400       /* 判「压到白线」的白度门槛：越高越容易判丢线。
                                     400 = 蓝底到白线的 40%（raw 约 2350/3800），
                                     蓝底噪声（白度 0-100）不会被当成线；
                                     上限 700，且不宜超过 JUNC_V(550) */
#define SCAN_ANY_V       120       /* 找线用更灵敏的门槛 */

#if UART_DEBUG_EN
/* 蓝牙模块 9600；USB-TTL 直连时可改为 115200u。
 * BRR 按 PCLK2=72MHz 自动算（12.4 定点值 = USARTDIV*16）。 */
#define UART_BAUD        9600u
/* BRR = (fck/baud) 的 12.4 定点值（= USARTDIV*16）：115200 -> 625 = 0x271
 * 原来写 (72000000+8*baud)/(16*baud) 会丢掉小数位，只剩 39 = 0x27。 */
#define UART_BRR         ((uint16_t)((72000000u + (UART_BAUD >> 1)) / UART_BAUD))
#endif

/* ---------- 丢线 / 路口 ---------- */
#define LOST_MS          300u      /* 宽限丢线多久开始处理 */
#define LOST_ARM_MS      1000u     /* 起跑最初 1s 不判丢线、不扫线（车还没压上线，全蓝正常） */
#define BOOT_BLUE_MS     350u      /* 上电采集八路全蓝基准的时长 */
#define BOOT_VERBOSE     0          /* 1 = 自动开局也排队打印完整路线表/通道表（文本较多，占启动日志缓冲）；
                                     * 0 = 只排队关键行。停在菜单时按 l 仍可完整打印 */
#define JUNC_POP         7         /* 大于等于这么多路同时压线 = 横线/路口 */
#define JUNC_V           550       /* 算作「路口横线」的硬白门槛（白度）：九宫格的灰色格底到不了这么亮 */
#define JUNC_HOLD_MS     200u      /* 路口冻结 PID 的时长 */
#define LEG_EDGE_CM      20.0f     /* 元素首尾 20cm 内丢线不扫线 */
#define MID_LOST_MS      200u      /* 元素中段丢线多久算真丢 */

/* ---------- 转弯 ---------- */
#define TURN_TIMEOUT_MS  15000u
#define STALL_MS         800u
/* 提速 2（保留，九宫格除外）：普通段停机等待减半，可现场回调。
 * LEG_SETTLE_MS 用在段间（及 GO 之前）；STOP_BRAKE_MS 只给九宫格以外的
 * run_cm / turn_deg 尾用。九宫格内部（格边、格内转向）已回退为原 GRID_BRAKE_MS=50ms。 */
#define LEG_SETTLE_MS    20u       /* 原 50ms */
#define STOP_BRAKE_MS    25u       /* 原 50ms，九宫格以外的普通段 */
#define GRID_BRAKE_MS    50u       /* 回退：九宫格格边/格内转向沿用改前原值 50ms */
#define REPORT_MS        1000u     /* 预留（当前无周期串口报告） */
#define AUTO_START_MS    0u        /* 标定/规划完成即自动起跑（0 = 不额外等待）。
                                    * 调试时改成 3000u 可恢复倒计时菜单。
                                    * 启动标定期间收到任意字节会锁存 hold，停在 READY 等 g。 */

/* ---------- MPU6050 陀螺仪：只用于原地转弯的角度闭环 ----------
 * 接线：PB10=SCL，PB11=SDA，VCC=3.3V，GND，AD0=GND，地址 0x68。
 * 模块水平安装、器件面朝上时，顺时针(右转)使 GYRO_ZOUT 为负，故 GYRO_RIGHT_SIGN=-1。
 * 若把模块倒装/翻面：上电按 u 进监视，手顺时针转板子，看 yaw_x10 是否增大；
 * 若减小，在监视里按 s 翻转符号（只影响本次上电），确认后把 GYRO_RIGHT_SIGN 改成 +1。
 * 初始化失败、上电标定被晃动、或转弯中读数失败：自动退回原轮式里程转角，不影响跑车。 */
#define GYRO_EN              1          /* 1=启用 MPU6050 闭环；0=完全按原轮式里程 */
#define GYRO_MONITOR_BOOT    0u         /* 1=上电初始化并打印横幅后自动进入陀螺监视（x退出到READY）；正常比赛设0 */
#define GYRO_ADDR7           0x68u      /* AD0=GND -> 0x68；AD0=3.3V -> 0x69 */
#define GYRO_Z_LSB_PER_DPS   32.8f      /* GYRO_CONFIG=0x10: +-1000dps */
#define GYRO_YAW_CAL         1.0f       /* 积分比例微调：手动整90度稳定读数为Y时设 900/Y；先确认监视输出不再阻塞 */
#define GYRO_RIGHT_SIGN      (-1)       /* 传感器 +Z 右手系 -> 车右转为正 */
#define GYRO_DISCARD_MS      100u       /* 唤醒后丢弃时间：覆盖~30ms启动和滤波建立；零偏采样仍为200ms */
#define GYRO_CAL_MS          200u       /* 静止采样时长 */
#define GYRO_CAL_MAX_STD_LSB 20.0f      /* 采样标准差上限(原始LSB)，约 0.61dps */
#define GYRO_CAL_MAX_SPAN    400        /* 峰峰值上限(原始LSB)，约 12.2dps */
#define GYRO_FAIL_MS         350u       /* 轮子已动、陀螺持续无进展多久判失效 */
#define GYRO_SLOW_DEG        35.0f      /* 离目标还有这么多度开始线性减速 */
#define GYRO_MIN_PWM         300       /* 陀螺转向减速段最低 PWM */
#define GYRO_STOP_TOL_DEG    5.0f       /* 最终收敛窗：航向残差在 +-5 度内即停止陀螺修正；灰度已居中时仍可由下方接管提前交给循迹/PID */
#define GYRO_PID_TAKEOVER_E  8          /* 灰度位置误差 |e|<=8：线已在中间附近，允许后续循迹/PID/居中接管 */
#define GYRO_PID_TAKEOVER_MAX_DEG 15.0f /* 灰度接管上限：粗转残差须在此窗内，防大偏差时被单帧灰度误放行 */
#define GYRO_CREEP_PWM       420        /* 补转起始 PWM：步长加大，未咬住/远差自适应加力，越过目标则减力 */
#define GYRO_CREEP_MS        14u        /* 补转起始脉宽(ms)：步长由 320*10ms 提升到 420*14ms */
#define GYRO_CREEP_COAST_MS  35u        /* 小脉冲后制动观察(ms) */
#define GYRO_CREEP_MAX       40u        /* 最多补转次数（含反向回拉；比首版24次留更多收敛余量） */
#define GYRO_CREEP_PWM_STEP  80         /* 一次补转未咬住/远差慢时下一次提高的 PWM */
#define GYRO_CREEP_PWM_MAX   650        /* 自适应补转 PWM 上限，仍受电机 0..999 限制 */
#define GYRO_CREEP_PROGRESS_DEG 0.12f   /* 大步长下朝目标变化不足此角度视为未咬合 */
#define GYRO_CREEP_MS_MIN    2u         /* 修过头时先把该方向脉冲缩短，最短2ms */
#define GYRO_CREEP_PWM_MIN   180        /* 脉冲已最短仍太强时，该方向PWM的降低下限 */
#define GYRO_CREEP_PWM_DOWN_STEP 30     /* 时长已到最短仍过头，则该方向PWM下调30 */
#define GYRO_SETTLE_DPS      3.0f       /* 制动后陀螺角速率连续低于此值视为停稳(约98LSB) */
#define GYRO_SETTLE_N        3u         /* 连续多少个有效样本低于停稳阈值 */
#define GYRO_BRAKE_MAX_MS    200u       /* 制动/小脉冲后最多继续积分观察这么久 */
/* 提前切停预测：短接制动后角速度近似按指数衰减，tau=滑行角/切停时角速度。
 * 首次未学习的方向用偏保守的默认tau；实测一次制动滑行后逐方向学习更新。
 * 宁可第一次略早停、由灰度/PID收尾，也不要在目标处高速切停后甩过头。 */
#define GYRO_LEAD_TAU_MS_DEFAULT 80.0f
#define GYRO_LEAD_TAU_MIN_MS 20.0f
#define GYRO_LEAD_TAU_MAX_MS 400.0f
#define GYRO_LEAD_MIN_RATE_DPS 40.0f   /* 切停时角速度太小时tau测量不可信，保留旧值 */
#define GYRO_LEAD_MIN_PROGRESS_DEG 1.0f /* 忽略起步最初极小段的速率毛刺 */
#define GYRO_CREEP_FAR_DEG 8.0f         /* 低速补转残差仍大于此角且每发效果很小时允许逐步加力 */

/* ---------- 找线 ---------- */
#define SCAN_DEG          30.0f
#define SCAN_SWEEP_STEPS  1        /* 转弯后找线：以理论朝向为中心左右交替，每侧最多1x30=30度，禁止先单侧搜到60度 */
#define SCAN_PWM          300
#define SCAN_BACK_CM       5.0f
#define SCAN_BACK_PWM     300
#define SCAN_MAX_ROUNDS   12
#define GRID_SCAN_ROUNDS   3       /* 未使用（预留） */
#define SCAN_ROT_MS       4000u
/* 转完是否立刻原地找线。1=找（比赛用），0=不找（标定转角用：这样
   转多少度完全由里程表决定，找线不会偷偷把车再转几十度）。 */
#define SCAN_AFTER_TURN   1

/* ---------- 三叉 ---------- */
#define FORK_DEG          40       /* 未使用（预留；当前三叉转向写在 LEGS[] 的 turn 里） */

/* ---------- 九宫格（沿用旧 planner） ---------- */
#define GRID_CELL_CM     30.0f     /* 格边长 cm，按现场实测标定 */
#define GRID_EDGE_FRAC   0.98f     /* 一条格边只走到 98%，留 2% 给转弯 */
#define GRID_SNAP_NODE   1         /* 1 = 格边看到「节点横线」就停，不靠里程比例；0 = 纯里程 */
#define GRID_SNAP_POP    4    /* 到节点判据：至少几路硬白同时亮 */
#define GRID_SNAP_MIN_CM 12.0f     /* 至少先走过这么多 cm 才允许判节点（防起步正踩在节点上） */
#define GRID_SNAP_EXTRA_CM 5.0f    /* 传感器条在前：看到节点横线后再补走 5cm，让两轮轴压到节点上再转 */
#define GRID_TURN_DEG    90.0f
#define GRID_LOST_MS     150u      /* grid edge: 8 ch all off this long -> stop & sweep in place */
#define GRID_SCAN_DEG    15.0f     /* grid line recovery step angle (deg) */
#define GRID_SCAN_STEPS  2         /* 九宫格原地找线：左右交替中心向外，每侧最多2x15=30度；原4=60度会扫到相邻格线 */
#define SWC_N            128u      /* 未使用（预留；sim_walk 用 SWC_N_SLOT） */

/* ==================== 二、1ms 时基 ==================== */

static volatile uint32_t g_ms = 0;
void SysTick_Handler(void) { g_ms++; }
static uint32_t millis(void) { return g_ms; }

static void sys_tick_init(void)
{
    SysTick->LOAD = 72000u - 1u;
    SysTick->VAL  = 0;
    SysTick->CTRL = 0x7u;
}

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = g_ms;
    while ((uint32_t)(g_ms - t0) < ms) { __NOP(); }
}

/* ==================== 三、串口 ==================== */
#if UART_DEBUG_EN

static void uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    GPIOA->CRH = (GPIOA->CRH & ~(0xFu << 4)) | (0xBu << 4);   /* PA9  复用推挽 */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFu << 8)) | (0x8u << 8);   /* PA10 输入，ODR 定上下拉 */
    GPIOA->BSRR = (1u << 10);                                 /* 上拉 */
    USART1->BRR = UART_BRR;                                      /* 72MHz / UART_BAUD */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

/* mute: boot-time planner precompute keeps the UART silent to save time */
static uint8_t g_mute = 0u;

/* Speed-up 1: RAM log buffer, shared by startup TX and runtime diagnostics.
 * Before GO: startup text occupies [g_boot_tx_r, g_boot_tx_w) from index 0.
 * At GO: unsent startup text moves to the TAIL. Runtime text grows from 0;
 * the free prefix [0, g_boot_tx_r) is reclaimed as TX drains the boot tail.
 * Once the tail is empty r=6144 and the whole buffer is available again.
 * TX never busy-waits in the control loop; runlog_dump() replays after stop. */
#define RUNLOG_SIZE 6144u
static uint8_t  g_runlog_on   = 0u;
static char     g_runlog[RUNLOG_SIZE];
static uint16_t g_runlog_n    = 0u;
static uint16_t g_runlog_drop = 0u;

/* Startup TX queue reuses the runlog buffer while it is idle. uart_char only
 * enqueues; cooperative service points pump TXE in the background, so UART
 * output no longer extends the startup critical path. */
static uint8_t  g_boot_tx_on   = 0u;
static uint16_t g_boot_tx_r    = 0u;
static uint16_t g_boot_tx_w    = 0u;
static uint16_t g_boot_tx_drop = 0u;
static uint8_t  g_boot_hold    = 0u;   /* any RX byte during calibration holds auto-go */

static void boot_tx_pump(void)
{
    while (g_boot_tx_r < g_boot_tx_w && (USART1->SR & USART_SR_TXE)) {
        USART1->DR = (uint16_t)(uint8_t)g_runlog[g_boot_tx_r++];
    }
}

static void boot_tx_char(char c)
{
    if (g_boot_tx_w < RUNLOG_SIZE) {
        g_runlog[g_boot_tx_w++] = c;
    } else if (g_boot_tx_drop < 65535u) {
        g_boot_tx_drop++;
    }
}

static void boot_tx_begin(void)
{
    boot_tx_pump();
    g_boot_tx_r = 0u;
    g_boot_tx_w = 0u;
    g_boot_tx_drop = 0u;
    g_boot_tx_on = 1u;
}

static void boot_tx_flush(void)
{
    while (g_boot_tx_r < g_boot_tx_w) boot_tx_pump();
}

static void uart_char(char c)
{
    if (g_mute) return;
    if (g_runlog_on) {
        /* In tail mode r is the first still-unsent boot byte: [0,r) is ours.
           Do not overwrite the tail. At r=RUNLOG_SIZE all 6144 slots are usable. */
        if (g_runlog_n < g_boot_tx_r) g_runlog[g_runlog_n++] = c;
        else if (g_runlog_drop < 65535u) g_runlog_drop++;
        return;
    }
    if (g_boot_tx_on) { boot_tx_char(c); return; }
    boot_tx_flush();                 /* preserve order with any queued boot text */
    while (!(USART1->SR & USART_SR_TXE)) { }
    USART1->DR = (uint16_t)(uint8_t)c;
}

static void uart_str(const char *s) { while (*s) uart_char(*s++); }

static void uart_int(int32_t v)
{
    char buf[12];
    int8_t i = 0;
    uint32_t u;
    if (v < 0) { uart_char('-'); u = (uint32_t)(-(int64_t)v); }
    else       { u = (uint32_t)v; }
    if (u == 0) { uart_char('0'); return; }
    while (u > 0 && i < 11) { buf[i++] = (char)('0' + u % 10u); u /= 10u; }
    while (i > 0) uart_char(buf[--i]);
}

static void uart_num(const char *tag, int32_t v) { uart_str(tag); uart_int(v); }

static void runlog_begin(void)
{
    uint16_t i, pend, base;
    g_boot_tx_on = 0u;
    /* Move only the unsent boot suffix [old_r, old_w) to the tail. Destination
       base=N-pend >= old_r; copy backwards because the ranges can overlap. */
    pend = (uint16_t)(g_boot_tx_w - g_boot_tx_r);
    base = (uint16_t)(RUNLOG_SIZE - pend);
    if (base != g_boot_tx_r) {
        for (i = pend; i > 0u; i--) g_runlog[base + i - 1u] = g_runlog[g_boot_tx_r + i - 1u];
    }
    g_boot_tx_r = base;
    g_boot_tx_w = RUNLOG_SIZE;
    g_runlog_n = 0u;
    g_runlog_drop = 0u;
    g_runlog_on = 1u;
    boot_tx_pump();
}

/* 停车后调用：关捕获，把缓冲逐字节从 USART1 发出去；若曾溢出给出提示。 */
static void runlog_dump(void)
{
    uint16_t i;
    uint16_t dropped = g_runlog_drop;
    uint16_t boot_dropped = g_boot_tx_drop;
    g_runlog_on = 0u;
    g_boot_tx_on = 0u;
    /* After the car has stopped it is fine to wait: first finish the startup
       backlog in the tail, then replay runtime diagnostics from index 0. */
    while (g_boot_tx_r < g_boot_tx_w) boot_tx_pump();
    for (i = 0u; i < g_runlog_n; i++) uart_char(g_runlog[i]);
    if (boot_dropped != 0u) {
        uart_str("[bootlog overflow: ");
        uart_int((int32_t)boot_dropped);
        uart_str(" chars dropped]\r\n");
    }
    if (dropped != 0u) {
        uart_str("[runlog overflow: ");
        uart_int((int32_t)dropped);
        uart_str(" chars dropped]\r\n");
    }
    g_runlog_n = 0u;
    g_runlog_drop = 0u;
    g_boot_tx_w = 0u;
    g_boot_tx_r = 0u;
    g_boot_tx_drop = 0u;
}

static int uart_try_get(void)
{
    boot_tx_pump();          /* every RX poll also advances queued startup TX */
    if (USART1->SR & USART_SR_RXNE) return (int)(USART1->DR & 0xFFu);
    if (USART1->SR & USART_SR_ORE) (void)USART1->DR;
    return -1;
}

#else   /* !UART_DEBUG_EN */

/* 串口驱动整段停用：没有 USART 寄存器访问，也没有发送缓冲与日志占用。
 * 保留同名空宏，让原调用点在预处理阶段消失，后续把开关改回 1 即可恢复。 */
static uint8_t g_mute      = 0u;   /* 兼容原调用点；关闭态无串口静音含义 */
static uint8_t g_boot_hold = 0u;   /* 关闭态恒为 0：不会等待串口按键 */

#define uart_init()           ((void)0)
#define uart_char(c)          ((void)0)
#define uart_str(s)           ((void)0)
#define uart_int(v)           ((void)0)
#define uart_num(tag, v)      ((void)0)
#define uart_try_get()        (-1)
#define boot_tx_pump()        ((void)0)
#define boot_tx_begin()       ((void)0)
#define boot_tx_flush()       ((void)0)
#define runlog_begin()        ((void)0)
#define runlog_dump()         ((void)0)

#endif  /* UART_DEBUG_EN */

/* ==================== 四、LED ==================== */

static void led_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIOC->CRH = (GPIOC->CRH & ~(0xFu << 20)) | (0x2u << 20);
    GPIOC->BSRR = (1u << 13);
}

static void led_set(int on)
{
    if (on) GPIOC->BRR  = (1u << 13);
    else    GPIOC->BSRR = (1u << 13);
}

/* ==================== 五、电机：TB6612（决赛扩展板） ==================== */

/* 右轮 PWM = PA6 = TIM3_CH1    左轮 PWM = PA7 = TIM3_CH2
 * 左轮方向 AIN1=PB6 AIN2=PB5   右轮方向 BIN1=PB7 BIN2=PB8
 * 这块板的 STBY 硬接 5V，软件断不掉电机；
 * 停车 = PWM 清零 + IN1/IN2 全高（短接制动）。 */

static void motor_gpio_dir(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    /* PB5/PB6/PB7 = 推挽输出 50MHz（CRL nibble 5..7） */
    GPIOB->CRL = (GPIOB->CRL & ~(0xFFFu << 20)) | (0x333u << 20);
    /* PB8 = 推挽输出 50MHz（CRH nibble 0）。引脚 8 在 CRH 不在 CRL，
     * 原来只写 CRL 漏了它，BIN2 一直是浮空输入，右轮方向根本设不动。 */
    GPIOB->CRH = (GPIOB->CRH & ~0x0000000Fu) | 0x00000003u;
    GPIOB->BRR = (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8);
}

static void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;         /* TIM3 挂在 APB1 */

    /* PA6/PA7 = 复用推挽 50MHz（0xB） */
    GPIOA->CRL = (GPIOA->CRL & ~(0xFFu << 24)) | (0xBBu << 24);

    TIM3->PSC  = 71;        /* 72MHz/72 = 1MHz */
    TIM3->ARR  = 999;       /* 1kHz PWM */
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
    TIM3->CCMR1 = (TIM3->CCMR1 & ~((7u << 4) | (7u << 12)))
                | (6u << 4) | (6u << 12);       /* CH1/CH2 = PWM 模式 1 */
    TIM3->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->EGR   = TIM_EGR_UG;                   /* 立刻装载 PSC/ARR */
    TIM3->CR1  |= TIM_CR1_CEN;
}

static void motor_set(int32_t right, int32_t left)
{
    if (right >  999) right =  999;
    if (right < -999) right = -999;
    if (left  >  999) left  =  999;
    if (left  < -999) left  = -999;

    if (g_inv_r) right = -right;
    if (g_inv_l) left  = -left;

    if (left >= 0)  { GPIOB->BSRR = (1u << 6); GPIOB->BRR  = (1u << 5); }
    else            { GPIOB->BRR  = (1u << 6); GPIOB->BSRR = (1u << 5); }
    if (right >= 0) { GPIOB->BSRR = (1u << 7); GPIOB->BRR  = (1u << 8); }
    else            { GPIOB->BRR  = (1u << 7); GPIOB->BSRR = (1u << 8); }

    TIM3->CCR1 = (uint16_t)(right < 0 ? -right : right);
    TIM3->CCR2 = (uint16_t)(left  < 0 ? -left  : left);
}

/* 主动刹车（短接制动）：TB6612 IN1=IN2=1 把电机两端短路，PWM=0。
 * 四个方向脚全低是滑行（coast），到位后还会滑几度/几厘米，且随电池、
 * 地面变化，故统一用短接制动。 */
static void motor_stop(void)
{
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
    GPIOB->BSRR = (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8);
}

/* ==================== 六、编码器 + 里程表 ==================== */

/* 左轮：PA15(A) / PB3(B) -> TIM2 部分重映射 + 编码器模式 3（硬件四倍频）
 * 右轮：PB0(A)  / PB1(B) -> EXTI0/EXTI1 双边沿 + 状态表（软件四倍频）
 *
 * PA15/PB3 复位后是 JTAG 的 JTDI/JTDO，必须先关 JTAG 只留 SWD，
 * 否则这两个脚配不成普通 IO（关 JTAG 不影响 SWD 下载调试）。 */

static volatile int32_t enc_r = 0;
static volatile uint8_t enc_r_state = 0;

static const int8_t Q[4][4] = {
    {  0, -1,  1,  0 },
    {  1,  0,  0, -1 },
    { -1,  0,  0,  1 },
    {  0,  1, -1,  0 }
};

/* TIM2 是 16 位计数器：用 update 中断把 s_t2_ext 按 65536 进位，扩成
 * 32 位位置 tim2_pos()，采样间隔再长也不会读丢圈数。注意 CNT 必须按
 * 无符号读——曾按 int16 读，计数越过 0x7FFF 时位置凭空掉 65536 计数
 * （34.8cm）再被 0xFFFF 进位拉回。之后不要再改写 TIM2->CNT。 */
static volatile int32_t s_t2_ext  = 0;   /* multiples of 65536 */
static int32_t          s_t2_last = 0;   /* last 32-bit position read */

static int32_t tim2_pos(void)
{
    return s_t2_ext + (int32_t)(uint16_t)TIM2->CNT;
}

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR = (uint16_t)~TIM_SR_UIF;
        /* 用 CNT 的值判方向，不看 DIR：轮子反向的瞬间 DIR 已经翻过，
           会把上溢判成下溢，一次偏移 65536 计数 = 34.8cm。 */
        if (TIM2->CNT < 0x8000u) s_t2_ext += 65536;   /* 0xFFFF -> 0 */
        else                     s_t2_ext -= 65536;   /* 0 -> 0xFFFF */
    }
}

static void enc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* 关 JTAG / 留 SWD（SWJ_CFG=010）+ TIM2 部分重映射（TIM2_REMAP=01） */
    AFIO->MAPR = (AFIO->MAPR & ~((7u << 24) | (3u << 8)))
               | (2u << 24) | (1u << 8);

    /* PA15 / PB3 = 上拉输入（0x8，上拉由 ODR=1 决定） */
    GPIOA->CRH = (GPIOA->CRH & ~0xF0000000u) | 0x80000000u;
    GPIOB->CRL = (GPIOB->CRL & ~0x0000F000u) | 0x00008000u;
    GPIOA->BSRR = (1u << 15);
    GPIOB->BSRR = (1u << 3);

    /* PB0/PB1 = 上拉输入（右编码器） */
    GPIOB->CRL = (GPIOB->CRL & ~0x000000FFu) | 0x00000088u;
    GPIOB->BSRR = (1u << 0) | (1u << 1);

    /* EXTI0/EXTI1 必须显式选 PB 口：EXTICR 复位值是 0 = PA，
     * 清成 0 之后再没置 1，PB0/PB1 的边沿永远进不了 EXTI0/EXTI1，
     * 右编码器一直是 0 —— 这就是「跑一下就 STALL」的根因。 */
    AFIO->EXTICR[0] = (AFIO->EXTICR[0] & ~0x00FFu) | 0x0011u;
    EXTI->IMR  |= (1u << 0) | (1u << 1);
    EXTI->RTSR |= (1u << 0) | (1u << 1);
    EXTI->FTSR |= (1u << 0) | (1u << 1);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);

    TIM2->PSC   = 0;
    TIM2->ARR   = 0xFFFF;
    TIM2->CCMR1 = (TIM2->CCMR1 & ~0xFFFFu) | 0x0101u;   /* CC1S/CC2S = 01 */
    TIM2->SMCR  = (TIM2->SMCR & ~7u) | 3u;              /* SMS = 编码器模式 3 */
    TIM2->CNT   = 0;
    TIM2->CR1  |= TIM_CR1_CEN;

    s_t2_ext  = 0;
    s_t2_last = tim2_pos();
    TIM2->SR   = 0;
    TIM2->DIER |= TIM_DIER_UIE;
    NVIC_SetPriority(TIM2_IRQn, 1u);
    NVIC_EnableIRQ(TIM2_IRQn);

    enc_r_state = (uint8_t)(((GPIOB->IDR & (1u << 0)) ? 0x02u : 0u)
                          | ((GPIOB->IDR & (1u << 1)) ? 0x01u : 0u));
}

static void enc_r_isr(void)
{
    uint32_t idr = GPIOB->IDR;      /* 一次读全口，避免两次读之间状态变化 */
    uint8_t st = (uint8_t)(((idr & (1u << 0)) ? 0x02u : 0u)
                         | ((idr & (1u << 1)) ? 0x01u : 0u));
    int8_t d = Q[enc_r_state][st];
    enc_r_state = st;
    enc_r += d;
    EXTI->PR = (1u << 0) | (1u << 1);
}

void EXTI0_IRQHandler(void) { enc_r_isr(); }
void EXTI1_IRQHandler(void) { enc_r_isr(); }

/* 取走两轮的增量里程（cm，带符号），并清零计数器 */
static void odom_take2(float *lcm, float *rcm)
{
    NVIC_DisableIRQ(EXTI0_IRQn);
    NVIC_DisableIRQ(EXTI1_IRQn);
    NVIC_DisableIRQ(TIM2_IRQn);
    {
        int32_t pos = tim2_pos();
        int32_t cl  = pos - s_t2_last;
        int32_t cr  = enc_r;                          /* 32 位累加器，不能截断 */
        s_t2_last = pos;
        enc_r = 0;
        *lcm = (float)(cl * g_esl)  / ENC_PER_CM_L;
        *rcm = (float)(cr * g_esr) / ENC_PER_CM_R;
    }
    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* ---- 里程表 ----
 * odom_take2() 每次取一帧左右轮增量（cm，带符号）并清零，调用者自行
 * 累加本段 done；g_odo_total 是额外记录的总里程打印值。 */
static float g_odo_total = 0.0f;
static uint32_t g_odo_glitch = 0;   /* 编码器帧跳变次数（诊断用） */

/* 丢掉计数（找线/转完之后调用），不计入里程 */
static void odo_drain(void)
{
    NVIC_DisableIRQ(EXTI0_IRQn);
    NVIC_DisableIRQ(EXTI1_IRQn);
    NVIC_DisableIRQ(TIM2_IRQn);
    s_t2_last = tim2_pos();
    enc_r = 0;
    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* 取一帧增量并计入总里程；本段距离请自己累加 */
static void odo_step(float *dl, float *dr)
{
    odom_take2(dl, dr);
    if (g_odo_src == 1)      g_odo_total += *dr;
    else if (g_odo_src == 2) g_odo_total += *dl;
    else                     g_odo_total += ((*dl) + (*dr)) * 0.5f;
}

static float odo_total_cm(void) { return g_odo_total; }

/* ==================== 七、八路灰度（CD4051 + ADC1_IN3，模拟量） ==================== */

/* 决赛扩展板接线：
 *    CD4051 地址 AD0/AD1/AD2 -> PA4/PA5/PA8      OUT -> PA3 = ADC1_IN3
 *    模块 5V 供电，OUT 满幅实测 3.3V，可直接进 PA3（接前用万用表确认 <= 3.3V）
 *
 * 极性（实测）：白光反射强 -> OUT 电压低 -> ADC 读数小。
 *    蓝底 raw 约 3650..4095（常见饱和 4095），白线 raw 约 220。
 *    白度 = (蓝底 - raw) * 1000 / (蓝底 - 白线)，0 = 蓝底，1000 = 正压白线。
 *
 * 兼容片（非 ST 正品）ADC 的三个坑，初赛已经踩过：
 *    1) 只写 SWSTART 不启动转换：必须 EXTSEL=111 + EXTTRIG，再写 SWSTART
 *    2) EOC 不可靠：不能 while(EOC)，触发后固定等 60us 直接读 DR
 *    3) 校准完成标志不可靠：RSTCAL / CAL 之后只用 delay_ms 等
 */

static uint16_t g_adc[SENSOR_N];
static uint16_t g_min[SENSOR_N];      /* 扫描到的最小值 */
static uint16_t g_max[SENSOR_N];      /* 扫描到的最大值 */
static uint16_t g_blk[SENSOR_N];      /* 蓝底读数 */
static uint16_t g_wht[SENSOR_N];      /* 白线读数 */
static uint8_t  g_ok_mask = 0xFFu;    /* 哪些通道能用 */
static uint16_t g_line_v   = LINE_V;  /* 「这一路压线」的门槛，上电按全蓝基准自标定 */
static int16_t  g_n_hard   = 0;       /* 本帧「硬白」路数（白度 >= JUNC_V），只用来判路口 */
static uint8_t  g_cal_ok  = 0;
static uint16_t g_thr[SENSOR_N];

/* 微秒级忙等：优先用 DWT 周期计数器（精确），没开起来就退回空转 */
#define DWT_CTRL_REG    (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT_REG  (*(volatile uint32_t *)0xE0001004u)
#define DEMCR_REG       (*(volatile uint32_t *)0xE000EDFCu)
static uint8_t g_cyc_ok = 0;

static void cyc_init(void)
{
    DEMCR_REG |= (1u << 24);              /* TRCENA */
    DWT_CYCCNT_REG = 0;
    DWT_CTRL_REG |= (1u << 0);            /* CYCCNTENA */
    for (volatile uint32_t k = 0; k < 200u; k++) { __NOP(); }
    if (DWT_CYCCNT_REG != 0) g_cyc_ok = 1;
}

static void busy_us(uint32_t n)
{
    if (!g_cyc_ok) {
        volatile uint32_t k;
        for (k = 0; k < n * 20u; k++) { __NOP(); }
        return;
    }
    {
        uint32_t t0 = DWT_CYCCNT_REG;
        uint32_t need = n * 72u;          /* 72MHz -> 72 周期 = 1us */
        while ((uint32_t)(DWT_CYCCNT_REG - t0) < need) { }
    }
}

/* ================= 六点五、MPU6050 陀螺仪（PB10/PB11 软件 I2C） =================
 * 只做原地转弯的偏航角反馈：读 GYRO_ZOUT_H/L，静止标定零偏，DWT 周期计数积分。
 * 不读加速度、不用 DMP；直行里程仍全部来自编码器。
 * 硬件 I2C2 的 PB10/PB11 默认就是这两个脚，这里用开漏软件时序，便于现场恢复，
 * 不新增中断，也不改扫描找线的轮式逻辑。 */

#define GYRO_SCL_BIT   10u
#define GYRO_SDA_BIT   11u
#define GYRO_SCL_MASK  (1u << GYRO_SCL_BIT)
#define GYRO_SDA_MASK  (1u << GYRO_SDA_BIT)

static uint8_t g_gyro_online = 0u;      /* WHO/寄存器初始化成功 */
static uint8_t g_gyro_ok = 0u;          /* online + 标定合格，允许闭环绕过轮式 */
static uint8_t g_gyro_who = 0u;
static uint8_t g_gyro_last_ok = 0u;
static int8_t  g_gyro_sign = GYRO_RIGHT_SIGN;
static int32_t g_gyro_bias_lsb = 0;
static int32_t g_gyro_last_raw = 0;
static float   g_gyro_last_rate_dps = 0.0f;
static float   g_gyro_yaw_deg = 0.0f;   /* 右转为正，gyro_begin() 后积分 */
static float   g_gyro_cal_std = 0.0f;
static uint32_t g_gyro_prev_cyc = 0u;
static uint32_t g_gyro_read_errs = 0u;
static uint32_t g_gyro_creep_tries = 0u;
static int32_t  g_gyro_creep_pwm_used = 0;
static int32_t  g_gyro_cut_x10 = 0;      /* 主闭环判定到位时的实测角×10（带方向） */
static int32_t  g_gyro_brake_x10 = 0;    /* 首次制动停稳后的实测角×10（尚未微调） */
static int16_t  g_gyro_gray_e = 999;     /* 陀螺终端判定时的灰度位置误差；999=没有可用线 */
static uint8_t  g_gyro_takeover = 0u;    /* 1=粗转公差内交灰度/PID 2=灰度居中接管 0=未接管（失败） */
static float    g_gyro_lead_tau_ms[2] = { GYRO_LEAD_TAU_MS_DEFAULT, GYRO_LEAD_TAU_MS_DEFAULT }; /* [0]右转 [1]左转，按实测学习 */
static float    g_gyro_cut_angle_deg = 0.0f;
static float    g_gyro_cut_rate_dps = 0.0f; /* 切停时朝目标的角速度，正值deg/s */
static int32_t  g_gyro_cut_rate_x10 = 0;
static int32_t  g_gyro_lead_x10 = 0;      /* 切停时按所记tau预测还会滑多少度×10 */
static int32_t  g_gyro_coast_x10 = 0;     /* cut->首次制动停稳实际滑行角×10 */
static uint8_t  g_gyro_bus_err = 0u;    /* SCL 释放超时：本次事务无效 */

static void gyro_i2c_delay(void) { busy_us(2u); }
static void gyro_scl_low(void)  { GPIOB->BRR = GYRO_SCL_MASK; gyro_i2c_delay(); }
static void gyro_sda_low(void)  { GPIOB->BRR = GYRO_SDA_MASK; gyro_i2c_delay(); }
static void gyro_sda_high(void) { GPIOB->BSRR = GYRO_SDA_MASK; gyro_i2c_delay(); }
static void gyro_scl_high(void)
{
    uint32_t guard = 0u;
    GPIOB->BSRR = GYRO_SCL_MASK;
    while (!(GPIOB->IDR & GYRO_SCL_MASK) && guard++ < 3000u) { }   /* 等从机放钟 */
    if (!(GPIOB->IDR & GYRO_SCL_MASK)) g_gyro_bus_err = 1u;
    gyro_i2c_delay();
}

static uint8_t gyro_bus_idle(void)
{
    uint32_t both = GYRO_SCL_MASK | GYRO_SDA_MASK;
    return ((GPIOB->IDR & both) == both) ? 1u : 0u;
}

static void gyro_i2c_init(void)
{
    uint8_t i;
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = GYRO_SCL_MASK | GYRO_SDA_MASK;   /* 开漏输出先写 1 = 释放 */
    GPIOB->CRH = (GPIOB->CRH & ~((0xFu << 8) | (0xFu << 12)))
               | (0x7u << 8) | (0x7u << 12);        /* PB10/PB11: 50MHz 开漏输出 */
    gyro_i2c_delay();
    gyro_sda_high();
    gyro_scl_high();
    /* 若上次复位时从机还拉着 SDA，补 9 个 SCL，让它把字节吐完 */
    for (i = 0u; i < 9u && !(GPIOB->IDR & GYRO_SDA_MASK); i++) {
        gyro_scl_low();
        gyro_scl_high();
    }
    gyro_sda_low();
    gyro_scl_high();
    gyro_sda_high();
}

static void gyro_i2c_start(void)
{
    gyro_sda_high();
    gyro_scl_high();
    gyro_sda_low();
    gyro_scl_low();
}

static void gyro_i2c_stop(void)
{
    gyro_sda_low();
    gyro_scl_high();
    gyro_sda_high();
}

static uint8_t gyro_i2c_write_byte(uint8_t b)
{
    uint8_t i, ack;
    for (i = 0u; i < 8u; i++) {
        if (b & 0x80u) gyro_sda_high(); else gyro_sda_low();
        b <<= 1;
        gyro_scl_high();
        gyro_scl_low();
    }
    gyro_sda_high();        /* 主机释放 SDA，从机拉低 = ACK */
    gyro_scl_high();
    ack = (uint8_t)((GPIOB->IDR & GYRO_SDA_MASK) == 0u);
    gyro_scl_low();
    return ack;
}

static uint8_t gyro_i2c_read_byte(uint8_t send_ack)
{
    uint8_t i, v = 0u;
    gyro_sda_high();        /* 释放 SDA 给从机发数据 */
    for (i = 0u; i < 8u; i++) {
        v <<= 1;
        gyro_scl_high();
        if (GPIOB->IDR & GYRO_SDA_MASK) v |= 1u;
        gyro_scl_low();
    }
    if (send_ack) gyro_sda_low(); else gyro_sda_high();
    gyro_scl_high();
    gyro_scl_low();
    gyro_sda_high();
    return v;
}

static uint8_t gyro_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t ok = 0u;
    g_gyro_bus_err = 0u;
    gyro_i2c_start();
    if (gyro_i2c_write_byte((uint8_t)((GYRO_ADDR7 << 1) | 0u))
        && gyro_i2c_write_byte(reg)
        && gyro_i2c_write_byte(val)) ok = 1u;
    gyro_i2c_stop();
    gyro_i2c_delay();
    /* 时钟释放超时或 SDA 被拉死：即使表面 ACK 也判本次写失败。 */
    if (g_gyro_bus_err || !gyro_bus_idle()) ok = 0u;
    return ok;
}

static uint8_t gyro_read_regs(uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t i;
    g_gyro_bus_err = 0u;
    gyro_i2c_start();
    if (!gyro_i2c_write_byte((uint8_t)((GYRO_ADDR7 << 1) | 0u))
        || !gyro_i2c_write_byte(reg)) {
        gyro_i2c_stop();
        return 0u;
    }
    gyro_i2c_start();       /* repeated START */
    if (!gyro_i2c_write_byte((uint8_t)((GYRO_ADDR7 << 1) | 1u))) {
        gyro_i2c_stop();
        return 0u;
    }
    for (i = 0u; i < n; i++) buf[i] = gyro_i2c_read_byte((uint8_t)(i + 1u < n));
    gyro_i2c_stop();
    gyro_i2c_delay();
    /* 卡死/短地时读到全 0 会伪装成有效样本；事务结束必须确认总线真正释放。 */
    if (g_gyro_bus_err || !gyro_bus_idle()) return 0u;
    return 1u;
}

static uint8_t gyro_read_raw(int16_t *raw_z)
{
    uint8_t b[2];
    if (!gyro_read_regs(0x47u, b, 2u)) return 0u;   /* GYRO_ZOUT_H=0x47, GYRO_ZOUT_L=0x48 */
    *raw_z = (int16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
    return 1u;
}

/* Cooperative power-on services: ADC blue baseline, nonblocking TX, early RX hold. */
static void boot_blue_start(void);
static void boot_blue_poll(void);
static void boot_blue_finish(void);
static void boot_service_wait(uint32_t ms);
static void boot_poll(void);

static uint8_t gyro_calibrate(void)
{
    int64_t sum = 0, sumsq = 0;
    int32_t n = 0, bias;
    int16_t raw = 0, zmin = 32767, zmax = -32768;
    float mean, var, std;
    uint32_t t0;
    uint8_t ok;

    if (!g_gyro_online) return 0u;
    uart_str("[gyro] calibrating bias_z (keep car STILL) ...");
    t0 = millis();
    while ((uint32_t)(millis() - t0) < GYRO_DISCARD_MS) {
        (void)gyro_read_raw(&raw);
        boot_poll();                /* TX + blue baseline + early-key latch */
        delay_ms(2);
    }
    t0 = millis();
    while ((uint32_t)(millis() - t0) < GYRO_CAL_MS) {
        if (gyro_read_raw(&raw)) {
            sum += (int64_t)raw;
            sumsq += (int64_t)raw * (int64_t)raw;
            n++;
            if (raw < zmin) zmin = raw;
            if (raw > zmax) zmax = raw;
        }
        boot_poll();                /* keep sampling gray and listening while settling */
        delay_ms(2);
    }
    uart_str("\n");
    if (n < 50) {
        g_gyro_ok = 0u;
        uart_str("[gyro] calibrate FAIL: too few samples; wheel-odometer fallback\n");
        return 0u;
    }
    mean = (float)sum / (float)n;
    var = (float)sumsq / (float)n - mean * mean;
    if (var < 0.0f) var = 0.0f;
    std = sqrtf(var);
    bias = (int32_t)(mean >= 0.0f ? mean + 0.5f : mean - 0.5f);
    g_gyro_bias_lsb = bias;
    g_gyro_cal_std = std;
    uart_str("[gyro] bias_z="); uart_int(bias);
    uart_str(" LSB, std_x100="); uart_int((int32_t)(std * 100.0f));
    uart_str(", span="); uart_int((int32_t)zmax - (int32_t)zmin);
    uart_str(", n="); uart_int(n);
    uart_str("\n");
    ok = (uint8_t)(std <= GYRO_CAL_MAX_STD_LSB && ((int32_t)zmax - (int32_t)zmin) <= GYRO_CAL_MAX_SPAN);
    if (ok) {
        g_gyro_ok = 1u;
        uart_str("[gyro] calibrate OK: closed-loop turns ON (sign=");
        uart_int((int32_t)g_gyro_sign);
        uart_str(")\n");
    } else {
        g_gyro_ok = 0u;
        uart_str("[gyro] calibrate REJECT: moved/noisy; wheel-odometer fallback. Press u then c while STILL\n");
    }
    return ok;
}

static void gyro_init(void)
{
    uint8_t i, who = 0u, ok = 1u;
    uint8_t cfg0[4];

    g_gyro_online = 0u;
    g_gyro_ok = 0u;
    g_gyro_who = 0u;
    g_gyro_cal_std = 0.0f;
    if (!GYRO_EN) {
        uart_str("[gyro] disabled by GYRO_EN=0 (wheel odometer only)\n");
        return;
    }
    if (!g_cyc_ok) {
        uart_str("[gyro] init FAIL: DWT cycle counter unavailable; wheel fallback\n");
        return;
    }
    uart_str("\n[gyro] MPU6050 soft-I2C PB10=SCL PB11=SDA addr=");
    uart_int((int32_t)GYRO_ADDR7);
    uart_str("\n");
    gyro_i2c_init();
    gyro_i2c_delay();
    if (!gyro_bus_idle()) {
        uart_str("[gyro] I2C lines still low after bus recovery: check wiring/short; wheel fallback\n");
        return;
    }
    g_gyro_bus_err = 0u;
    for (i = 0u; i < 3u; i++) {
        if (gyro_read_regs(0x75u, &who, 1u)) break;
        delay_ms(15);
    }
    if (i >= 3u) {
        uart_str("[gyro] WHO_AM_I read FAIL: check PB10/PB11, 3V3, GND, AD0=GND, pullups; wheel fallback\n");
        return;
    }
    g_gyro_who = who;
    uart_num("[gyro] WHO_AM_I=", (int32_t)who);
    uart_str(" (expect 104 / 0x68)\n");
    if (!(who == 0x68u || who == 0x70u || who == 0x71u || who == 0x72u || who == 0x98u)) {
        uart_str("[gyro] unknown WHO_AM_I, not an MPU6050-compatible gyro; wheel fallback\n");
        return;
    }
    /* Fast boot: no DEVICE_RESET (saves 100ms). Every register used below is
       written explicitly; MCU reset does not require resetting the sensor. */
    ok &= gyro_write_reg(0x6Bu, 0x01u); boot_service_wait(25);    /* wake, gyro X PLL */
    ok &= gyro_write_reg(0x6Cu, 0x00u);                 /* enable all axes */
    ok &= gyro_write_reg(0x1Au, 0x03u);                 /* DLPF ~42Hz */
    ok &= gyro_write_reg(0x19u, 0x04u);                 /* sample 1k/(1+4)=200Hz */
    ok &= gyro_write_reg(0x1Bu, 0x10u);                 /* +-1000dps, 32.8 LSB/dps */
    if (!ok || !gyro_read_regs(0x1Bu, cfg0, 4u)) {
        uart_str("[gyro] register setup FAIL (I2C ack); wheel fallback\n");
        return;
    }
    if ((cfg0[0] & 0x18u) != 0x10u) {
        uart_str("[gyro] GYRO_CONFIG readback mismatch; wheel fallback\n");
        return;
    }
    g_gyro_online = 1u;
    g_gyro_bias_lsb = 0;
    g_gyro_last_rate_dps = 0.0f;
    g_gyro_yaw_deg = 0.0f;
    uart_str("[gyro] init OK: +-1000dps, DLPF 42Hz, sample 200Hz\n");
    (void)gyro_calibrate();
}

static void gyro_begin(void)
{
    g_gyro_yaw_deg = 0.0f;
    g_gyro_last_rate_dps = 0.0f;
    g_gyro_last_raw = 0;
    g_gyro_last_ok = 0u;
    g_gyro_prev_cyc = DWT_CYCCNT_REG;
}

static void gyro_resync(void)
{
    g_gyro_prev_cyc = DWT_CYCCNT_REG;
}

/* 返回自上次调用以来积分出的角度增量：右转为正、左转为负。 */
static float gyro_update_deg(void)
{
    uint32_t now = DWT_CYCCNT_REG;
    uint32_t dc = now - g_gyro_prev_cyc;
    int16_t raw;
    float rate, dth;
    if (dc > 7200000u) dc = 0u;       /* >100ms 的空档（串口/暂停）不积分 */
    if (!gyro_read_raw(&raw)) {
        g_gyro_read_errs++;
        g_gyro_last_ok = 0u;
        return 0.0f;
    }
    g_gyro_prev_cyc = now;          /* only advance on a valid sample: failed intervals are recovered on the next success */
    g_gyro_last_ok = 1u;
    g_gyro_last_raw = (int32_t)raw;
    rate = ((float)raw - (float)g_gyro_bias_lsb) / GYRO_Z_LSB_PER_DPS;
    g_gyro_last_rate_dps = rate;
    dth = rate * ((float)dc / 72000000.0f) * (float)g_gyro_sign * GYRO_YAW_CAL;
    g_gyro_yaw_deg += dth;
    return dth;
}

#if UART_DEBUG_EN
static void gyro_turn_log(float cmd_deg, float actual_deg, float wheel_cm, float target_deg)
{
    uart_str("  [turn gyro] cmd_x10="); uart_int((int32_t)(cmd_deg * 10.0f));
    uart_str(" actual_x10="); uart_int((int32_t)(actual_deg * 10.0f));
    uart_str(" target_x10="); uart_int((int32_t)((cmd_deg > 0.0f ? target_deg : -target_deg) * 10.0f));
    uart_str(" err_x10="); uart_int((int32_t)((actual_deg - cmd_deg) * 10.0f));
    uart_str(" wheel_mm="); uart_int((int32_t)(wheel_cm * 10.0f));
    uart_str(" tries="); uart_int((int32_t)g_gyro_creep_tries);
    uart_str(" creep_pwm="); uart_int((int32_t)g_gyro_creep_pwm_used);
    uart_str(" rerr="); uart_int((int32_t)g_gyro_read_errs);
    uart_str(" cut_x10="); uart_int(g_gyro_cut_x10);
    uart_str(" brake_x10="); uart_int(g_gyro_brake_x10);
    uart_str(" lead_x10="); uart_int(g_gyro_lead_x10);
    uart_str(" coast_x10="); uart_int(g_gyro_coast_x10);
    uart_str(" wcut_dps_x10="); uart_int(g_gyro_cut_rate_x10);
    uart_str(" tau_ms_x10="); uart_int((int32_t)(g_gyro_lead_tau_ms[(cmd_deg > 0.0f) ? 0 : 1] * 10.0f));
    uart_str(" gray_e="); uart_int((int32_t)g_gyro_gray_e);
    uart_str(" take="); uart_int((int32_t)g_gyro_takeover);
    uart_str("\n");
}
#else
#define gyro_turn_log(cmd_deg, actual_deg, wheel_cm, target_deg) ((void)0)
#endif

#if UART_DEBUG_EN
/* 监视模式专用：9600 波特发送改为 RAM 环形缓冲 + 主循环非阻塞泵送。
 * 这样打印遥测时仍持续采样积分，手动转 90 度不会再因为串口阻塞丢掉一段角度。 */
#define MON_TX_SIZE 512u
#define MON_TX_MASK (MON_TX_SIZE - 1u)
static char g_mon_tx[MON_TX_SIZE];
static uint16_t g_mon_tx_r = 0u;
static uint16_t g_mon_tx_w = 0u;
static uint16_t g_mon_tx_drop = 0u;

static void mon_tx_pump(void)
{
    while (g_mon_tx_r != g_mon_tx_w && (USART1->SR & USART_SR_TXE)) {
        USART1->DR = (uint16_t)(uint8_t)g_mon_tx[g_mon_tx_r];
        g_mon_tx_r = (uint16_t)((g_mon_tx_r + 1u) & MON_TX_MASK);
    }
}

static void mon_tx_char(char c)
{
    uint16_t next = (uint16_t)((g_mon_tx_w + 1u) & MON_TX_MASK);
    if (next == g_mon_tx_r) {
        if (g_mon_tx_drop < 65535u) g_mon_tx_drop++;
        return;
    }
    g_mon_tx[g_mon_tx_w] = c;
    g_mon_tx_w = next;
}

static void mon_tx_str(const char *s) { while (*s) mon_tx_char(*s++); }

static void mon_tx_int(int32_t v)
{
    char buf[12];
    int8_t i = 0;
    uint32_t u;
    if (v < 0) { mon_tx_char('-'); u = (uint32_t)(-(int64_t)v); }
    else       { u = (uint32_t)v; }
    if (u == 0) { mon_tx_char('0'); return; }
    while (u > 0 && i < 11) { buf[i++] = (char)('0' + u % 10u); u /= 10u; }
    while (i > 0) mon_tx_char(buf[--i]);
}

static void mon_tx_num(const char *tag, int32_t v) { mon_tx_str(tag); mon_tx_int(v); }

/* 退出监视前把缓冲发完，再交回阻塞式 uart_str，避免两套发送交错。 */
static void mon_tx_drain(void)
{
    uint32_t t0 = millis();
    while (g_mon_tx_r != g_mon_tx_w && (uint32_t)(millis() - t0) < 500u) mon_tx_pump();
}

/* u 键/上电自动：实时陀螺仪监视，不驱动电机。遥测异步发送，采样积分连续。 */
static void gyro_monitor(void)
{
    uint32_t t_print;
    motor_stop();
    if (!GYRO_EN) {
        uart_str("gyro monitor: disabled by GYRO_EN=0\n");
        return;
    }
    if (!g_gyro_online) gyro_init();
    if (!g_gyro_online) {
        uart_str("gyro monitor: offline (check wiring, then retry u)\n");
        return;
    }
    g_mon_tx_r = 0u; g_mon_tx_w = 0u; g_mon_tx_drop = 0u;
    gyro_begin();
    mon_tx_str("\n=== GYRO MONITOR (motor stopped) ===\n");
    mon_tx_str(" Hold board flat, rotate CLOCKWISE (= right turn, top view): yaw_x10 should INCREASE.\n");
    mon_tx_str(" Keys inside monitor: z=zero yaw  c=recal bias (hold STILL)  s=flip sign  x=exit\n");
    mon_tx_str(" Telemetry is buffered: UART printing no longer pauses gyro integration.\n");
    t_print = millis();
    while (1) {
        int c = uart_try_get();
        if (c >= 0) {
            if (c == 'x' || c == 'X') break;
            else if (c == 'z' || c == 'Z') {
                gyro_begin();
                mon_tx_str("  yaw -> 0\n");
            } else if (c == 's' || c == 'S') {
                g_gyro_sign = (int8_t)(-g_gyro_sign);
                gyro_begin();
                mon_tx_num("  sign -> ", (int32_t)g_gyro_sign);
                mon_tx_str(" (RAM only; set GYRO_RIGHT_SIGN for permanent)\n");
            } else if (c == 'c' || c == 'C') {
                mon_tx_drain();          /* 标定内部用阻塞打印，先把待发遥测排空 */
                gyro_begin();
                (void)gyro_calibrate();
                gyro_begin();
                t_print = millis();
            }
        }
        (void)gyro_update_deg();
        if ((uint32_t)(millis() - t_print) >= 500u) {
            mon_tx_str("gyro raw="); mon_tx_int(g_gyro_last_raw);
            mon_tx_str(" rate_x100="); mon_tx_int((int32_t)(g_gyro_last_rate_dps * 100.0f));
            mon_tx_str(" yaw_x10="); mon_tx_int((int32_t)(g_gyro_yaw_deg * 10.0f));
            mon_tx_str(" bias="); mon_tx_int(g_gyro_bias_lsb);
            mon_tx_str(" sign="); mon_tx_int((int32_t)g_gyro_sign);
            mon_tx_str(" ok="); mon_tx_int(g_gyro_ok);
            mon_tx_str(" err="); mon_tx_int((int32_t)g_gyro_read_errs);
            mon_tx_str(" drop="); mon_tx_int((int32_t)g_mon_tx_drop);
            mon_tx_str("\n");
            t_print = millis();
        }
        mon_tx_pump();
        delay_ms(2);
    }
    motor_stop();
    mon_tx_drain();
}
#else   /* !UART_DEBUG_EN */
#define gyro_monitor()        ((void)0)
#endif  /* UART_DEBUG_EN */

static void adc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_ADC1EN;

    /* 先把 ADC1 复位一次：上电残留状态会让第一次转换永远不启动 */
    RCC->APB2RSTR |= RCC_APB2RSTR_ADC1RST;
    for (volatile uint32_t k = 0; k < 200u; k++) { __NOP(); }
    RCC->APB2RSTR &= ~RCC_APB2RSTR_ADC1RST;
    for (volatile uint32_t k = 0; k < 200u; k++) { __NOP(); }

    /* PA0..PA3 = 输入/模拟（PA0 板上硬连 3.3V，绝不能推挽输出；
       PA3 = ADC1_IN3 模拟输入）
       PA4/PA5 = 4051 地址推挽输出 50MHz
       只改低 16 位，PA6/PA7 的 PWM 复用配置在 pwm_init 里，别动 */
    GPIOA->CRL &= ~0x0000FFFFu;
    GPIOA->CRL = (GPIOA->CRL & ~0x00FF0000u) | 0x00330000u;
    /* PA8 = 4051 地址 AD2，推挽输出 50MHz */
    GPIOA->CRH = (GPIOA->CRH & ~0x0000000Fu) | 0x00000003u;
    GPIOA->BRR = (1u << MUX_AD0_PIN) | (1u << MUX_AD1_PIN) | (1u << MUX_AD2_PIN);

    /* ADC 时钟 = PCLK2/6 = 12MHz（不能超过 14MHz） */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;

    ADC1->CR1   = 0;                    /* 独立模式、12 位 */
    ADC1->CR2   = ADC_CR2_ADON;         /* 清掉 CONT/EXTTRIG 残留 */
    ADC1->SMPR2 = 0xB6DB6Du;            /* ch0..ch9 采样 55.5 周期（SMP=101） */
    ADC1->SQR1  = 0;                    /* 规则序列长度 = 1 */
    ADC1->CR2  |= ADC_CR2_ADON;
    delay_ms(10);                       /* 实测 tSTAB 要够，1ms 不够 */

    /* 自校准（上电做一次，否则读数有固定偏差）；完成标志不可靠，只等时间 */
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    delay_ms(5);
    ADC1->CR2 |= ADC_CR2_CAL;
    delay_ms(5);
    ADC1->CR2 = ADC_CR2_ADON;
    delay_ms(2);
}

static uint32_t g_adc_wait_us = 60;    /* EXTTRIG 触发后约 40us 就有结果 */

/* 读一个通道（0..7）：EXTSEL=111(SWSTART) + EXTTRIG，再写 SWSTART 触发；
 * 不看 EOC（这颗片子标志位时好时坏），固定等时间直接读 DR。 */
static uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR3 = ch;
    ADC1->CR2 |= (7u << 17) | ADC_CR2_EXTTRIG;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    busy_us(g_adc_wait_us);
    return (uint16_t)(ADC1->DR & 0x0FFFu);
}

/* 选通 4051 的某一路（AD0 = 低位） */
static void mux_select(uint8_t ch)
{
    uint32_t odr = GPIOA->ODR
                 & ~((1u << MUX_AD0_PIN) | (1u << MUX_AD1_PIN) | (1u << MUX_AD2_PIN));
    if (ch & 1u) odr |= (1u << MUX_AD0_PIN);
    if (ch & 2u) odr |= (1u << MUX_AD1_PIN);
    if (ch & 4u) odr |= (1u << MUX_AD2_PIN);
    GPIOA->ODR = odr;
    /* 模拟开关切换后要等输出稳住：72MHz 下 60 次空转约 2us */
    for (volatile uint32_t k = 0; k < 60u; k++) { __NOP(); }
}

static void adc_scan(void)
{
    uint8_t i;
    for (i = 0; i < SENSOR_N; i++) {
        mux_select(i);
        g_adc[i] = adc_read(ADC_CH);
    }
}

/* 白度：0 = 蓝底，1000 = 白线（超出范围钳住）。
 * 本模块白线读数比蓝底低（whiteness 里按标定方向自动翻号）。 */
static int32_t whiteness(uint8_t i)
{
    int32_t span = (int32_t)g_wht[i] - (int32_t)g_blk[i];
    int32_t num, v;
    if (span < 0) span = -span;
    if (span < CAL_MIN_SPAN) return 0;

    num = (int32_t)g_adc[i] - (int32_t)g_blk[i];
    if (g_wht[i] < g_blk[i]) num = -num;      /* 蓝底高 / 白线低 */

    v = num * 1000 / span;
    if (v < 0)    v = 0;
    if (v > 1000) v = 1000;
    return v;
}

/* 线的位置误差 -35(最左) .. +35(最右)，用白度加权。
 * 岔路处理：先按"连续压线段"分簇，只取离上一帧最近的那一簇算质心，
 * 免得旁边岔路那一簇把质心拽向岔口。一路都没压返回 999。 */
static int16_t g_center_i = 35;    /* 上一帧位置，单位 0.1 通道，35 = 正中 */

static int16_t sense_err(int16_t *vsum_out, int16_t *n_on_out)
{
    static const int16_t W[SENSOR_N] = { -35, -25, -15, -5, 5, 15, 25, 35 };
    int32_t vsum = 0, n = 0, i, k;
    uint8_t on[SENSOR_N];
    int32_t vv[SENSOR_N];
    int32_t best_a = -1, best_b = -1, best_c = 35, best_d = 0x7FFFFFFF;
    int32_t nh = 0;

    adc_scan();

    for (i = 0; i < SENSOR_N; i++) {
        int32_t v = 0;
        if (g_ok_mask & (uint8_t)(1u << i)) v = whiteness((uint8_t)i);
        vv[i] = v;
        on[i] = (v >= (int32_t)g_line_v) ? 1u : 0u;
        if (on[i]) n++;
        if (v >= JUNC_V) nh++;      /* 硬白路数，只用来判路口横线 */
        vsum += v;
    }
    g_n_hard = (int16_t)nh;
    if (vsum_out) *vsum_out = (int16_t)(vsum / 1000);
    if (n_on_out) *n_on_out = (int16_t)n;

    /* 找出所有连续簇，挑中心离上一帧最近的一簇 */
    i = 0;
    while (i < SENSOR_N) {
        int32_t a, b;
        if (!on[i]) { i++; continue; }
        a = i; b = i;
        while (b + 1 < SENSOR_N && on[b + 1]) b++;
        {
            int32_t cs = 0, cw = 0;
            for (k = a; k <= b; k++) { cs += vv[k] * (k * 10 + 5); cw += vv[k]; }
            if (cw > 0) {
                int32_t c = cs / cw;              /* 0..70 -> 通道 0.0..7.0 */
                int32_t dd = c - g_center_i;
                if (dd < 0) dd = -dd;
                if (dd < best_d) { best_d = dd; best_a = a; best_b = b; best_c = c; }
            }
        }
        i = b + 1;
    }
    if (best_a < 0) return 999;

    g_center_i = best_c;

    {
        int32_t wsum = 0, vsel = 0, e;
        for (k = best_a; k <= best_b; k++) {
            uint8_t pos = SENSOR_REVERSE ? (uint8_t)(SENSOR_N - 1 - k) : (uint8_t)k;
            wsum += vv[k] * (int32_t)W[pos];
            vsel += vv[k];
        }
        if (vsel <= 0) return 999;
        e = wsum / vsel;
        if (e >  999) e =  999;
        if (e < -999) e = -999;
        return (int16_t)e;
    }
}

/* ---- 标定：上电按 'k'，3 秒内把车横着扫过白线 ---- */
static void cal_do(void)
{
    uint8_t i;
    uint16_t snap[SENSOR_N];
    uint32_t t0;
    int32_t to_max = 0, to_min = 0, denom;
    uint8_t white_is_max;

    uart_str("\r\n=== CALIBRATE (analog) ===\r\n");

    /* 先拍一张：此刻车通常压在线上，用来判断"白线是大还是小" */
    adc_scan();
    for (i = 0; i < SENSOR_N; i++) snap[i] = g_adc[i];
    for (i = 0; i < SENSOR_N; i++) { g_min[i] = 4095; g_max[i] = 0; }

    uart_str("put the car ON the white line, then slide it sideways within 3s ...\r\n");

    t0 = millis();
    while ((uint32_t)(millis() - t0) < 3000u) {
        adc_scan();
        for (i = 0; i < SENSOR_N; i++) {
            if (g_adc[i] < g_min[i]) g_min[i] = g_adc[i];
            if (g_adc[i] > g_max[i]) g_max[i] = g_adc[i];
        }
        led_set(1); delay_ms(20);
        led_set(0); delay_ms(20);
    }

    /* 极性判定：snap 是"按 k 那一刻"的读数（车压在白线上）
     *   snap 接近 min -> 白线是低值 -> white_is_max = 0（本硬件） */
    for (i = 2; i <= 5; i++) {
        uint16_t sv = snap[i];
        if (sv < g_min[i] || sv > g_max[i]) continue;
        to_max += (int32_t)(g_max[i] - sv);
        to_min += (int32_t)(sv - g_min[i]);
    }
    denom = to_max + to_min;
    if (denom <= 0)                               white_is_max = 0;
    else if ((to_max - to_min) * 10 >  denom * 3) white_is_max = 0;
    else if ((to_min - to_max) * 10 >  denom * 3) white_is_max = 1;
    else                                          white_is_max = 0;
    uart_str(white_is_max ? "snap near MAX -> white = MAX\r\n"
                          : "snap near MIN -> white = MIN\r\n");

    g_ok_mask = 0;
    uart_str("ch  min  max  span  blk  wht  thr  ok\r\n");
    for (i = 0; i < SENSOR_N; i++) {
        int32_t span = (int32_t)g_max[i] - (int32_t)g_min[i];
        if (span < CAL_MIN_SPAN) {
            uart_str("  ch"); uart_int(i); uart_str(": span too small, DISABLED\r\n");
            continue;
        }
        if (white_is_max) { g_blk[i] = g_min[i]; g_wht[i] = g_max[i]; }
        else              { g_blk[i] = g_max[i]; g_wht[i] = g_min[i]; }
        g_thr[i] = (uint16_t)(((uint32_t)g_blk[i] + g_wht[i]) / 2u);
        g_ok_mask = (uint8_t)(g_ok_mask | (uint8_t)(1u << i));

        uart_str("  ch"); uart_int(i);
        uart_str(" : ");  uart_int(g_min[i]);
        uart_str(" ");    uart_int(g_max[i]);
        uart_str(" ");    uart_int(span);
        uart_str("  b="); uart_int(g_blk[i]);
        uart_str(" w=");  uart_int(g_wht[i]);
        uart_str(" t=");  uart_int(g_thr[i]);
        uart_str(" OK\r\n");
    }

    if (g_ok_mask == 0) {
        uart_str("!! no channel has enough contrast: check power / height / sensor gap\r\n");
        g_cal_ok = 0;
        return;
    }

    g_cal_ok = 1;
    uart_str("white is "); uart_str(white_is_max ? "MAX" : "MIN");
    uart_str(", ok_mask=0x");
#if UART_DEBUG_EN
    {
        static const char hx[] = "0123456789ABCDEF";
        uart_char(hx[(g_ok_mask >> 4) & 0xF]);
        uart_char(hx[g_ok_mask & 0xF]);
    }
#endif
    uart_str("\r\n=== CALIBRATE DONE ===\r\n");
}

/* 没标定时的兜底：蓝底 4095 / 白线 175（真跑前务必按 k 标定一次） */
static void cal_default(void)
{
    uint8_t i;
    for (i = 0; i < SENSOR_N; i++) {
        g_blk[i] = 4095; g_wht[i] = 175; g_thr[i] = 2135;
    }
    g_ok_mask = 0xFFu;
    g_cal_ok = 0;
}

/* ================= 上电「八路全蓝」基准标定 =================
 * 车摆在地上（八路全蓝 = 没有线）时上电，用最初 BOOT_BLUE_MS 的采样：
 *   1) 每路蓝底基准 g_blk[i] = 均值（抹掉各路亮度差、电源差）；
 *   2) 丢线门槛 g_line_v = max(LINE_V, 4x 噪声对应的白度)，上限 700；
 *   3) 反差不够（span < CAL_MIN_SPAN）的通道屏蔽。
 */
static uint8_t  g_bb_on = 0u, g_bb_done = 0u;
static uint32_t g_bb_t0 = 0u, g_bb_n = 0u;
static uint32_t g_bb_sum[SENSOR_N];
static uint16_t g_bb_mn[SENSOR_N], g_bb_mx[SENSOR_N];
static uint8_t  g_bb_masked = 0u;

static void boot_blue_start(void)
{
    uint8_t i;
    for (i = 0; i < SENSOR_N; i++) {
        g_bb_sum[i] = 0u;
        g_bb_mn[i] = 4095u;
        g_bb_mx[i] = 0u;
    }
    g_bb_n = 0u;
    g_bb_masked = 0u;
    g_bb_on = 1u;
    g_bb_done = 0u;
    g_bb_t0 = millis();
}

/* Finalize once the full BOOT_BLUE_MS sampling interval has elapsed. */
static void boot_blue_compute(void)
{
    uint8_t i;
    uint32_t n = g_bb_n;
    int32_t span, nz, need_v, lv = (int32_t)LINE_V;

    if (!g_bb_on || g_bb_done) return;
    g_bb_on = 0u;
    g_bb_done = 1u;
    led_set(0);
    if (n == 0u) n = 1u;
    for (i = 0; i < SENSOR_N; i++) {
        uint32_t mean = g_bb_sum[i] / n;
        g_blk[i] = (uint16_t)mean;
        g_thr[i] = (uint16_t)(((uint32_t)g_blk[i] + g_wht[i]) / 2u);
        span = (int32_t)g_wht[i] - (int32_t)g_blk[i];
        if (span < 0) span = -span;
        nz = (int32_t)g_bb_mx[i] - (int32_t)g_bb_mn[i];
        if ((uint32_t)span < CAL_MIN_SPAN) {
            g_ok_mask = (uint8_t)(g_ok_mask & (uint8_t)~(1u << i));
            g_bb_masked = (uint8_t)(g_bb_masked | (1u << i));
            continue;
        }
        need_v = (nz * 4 * 1000) / span;
        if (need_v < (int32_t)LINE_V) need_v = (int32_t)LINE_V;
        if (need_v > lv) lv = need_v;
    }
    if (lv > 700) lv = 700;
    g_line_v = (uint16_t)lv;
    if (g_bb_masked) {
        uart_str("!! MASKED ch");
        for (i = 0; i < SENSOR_N; i++) if (g_bb_masked & (1u << i)) { uart_char(' '); uart_int(i); }
        uart_str(" (blue looks like a line) n="); uart_int((int32_t)n);
        uart_str("\r\n");
    }
    if (g_ok_mask == 0u) uart_str("!! all channels masked, check wiring / power\r\n");
}

/* One short ADC scan while the window is open; finalize at the deadline. */
static void boot_blue_poll(void)
{
    uint8_t i;
    if (!g_bb_on || g_bb_done) return;
    if ((uint32_t)(millis() - g_bb_t0) < BOOT_BLUE_MS) {
        adc_scan();
        for (i = 0; i < SENSOR_N; i++) {
            g_bb_sum[i] += g_adc[i];
            if (g_adc[i] < g_bb_mn[i]) g_bb_mn[i] = g_adc[i];
            if (g_adc[i] > g_bb_mx[i]) g_bb_mx[i] = g_adc[i];
        }
        g_bb_n++;
        return;
    }
    boot_blue_compute();
}

/* Nonblocking startup service: queue TX, sample blue baseline, latch any RX
 * byte as a request to hold in READY instead of auto-starting. */
static void boot_poll(void)
{
    boot_tx_pump();
    boot_blue_poll();
    while (uart_try_get() >= 0) g_boot_hold = 1u;
}

/* If gyro init returns early, finish the remaining gray sampling time here. */
static void boot_blue_finish(void)
{
    while (g_bb_on && !g_bb_done) boot_poll();
    g_bb_on = 0u;
    g_bb_done = 1u;
    led_set(0);
}

/* Cooperative wait for startup only: services ADC sampling, RX and UART TX. */
static void boot_service_wait(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < ms) boot_poll();
}

/* 观察模式：不跑车，只看八路 ADC 与白度，方便调高度 / 看对比度 */
static void sensor_watch(void)
{
    uart_str("\r\n=== ANALOG WATCH ===\r\n");
    uart_str("adc(0..4095) and whiteness(0..1000). 'k'=recal, 'x'=quit\r\n");
    while (1) {
        int c = uart_try_get();
        int16_t vs = 0, non = 0, e;
        uint8_t i;
        if (c == 'x' || c == 'X') {
            g_center_i = 35;              /* 退出观察，别把观察时的位置带进正式跑 */
            uart_str("quit watch\r\n");
            return;
        }
        if (c == 'k' || c == 'K') { cal_do(); continue; }

        e = sense_err(&vs, &non);
        (void)e;                 /* e only feeds the watch printout; keep it consumed with UART off */

        uart_str("adc:");
        for (i = 0; i < SENSOR_N; i++) { uart_char(' '); uart_int(g_adc[i]); }
        uart_str("  w:");
        for (i = 0; i < SENSOR_N; i++) { uart_char(' '); uart_int(whiteness(i)); }
        uart_num("  e=", (e == 999 ? 999 : (int32_t)e));
        uart_num(" v=", vs);
        uart_str("\r\n");

        led_set(1); delay_ms(100); led_set(0); delay_ms(100);
    }
}

/* ==================== 八、公共状态 ==================== */

static uint8_t  g_abort  = 0;
static uint8_t  g_paused = 0;
static uint32_t g_pause_ms = 0;   /* time spent inside the last wait_if_paused() */

/* 'x' 要 600ms 内连按两次：不接串口线时 RX 悬空，电机噪声会被误当成 'x' */
static uint8_t poll_cmd(void)
{
    static uint32_t x_t = 0;
    static uint8_t  x_cnt = 0;
    int c;
    while ((c = uart_try_get()) >= 0) {
        if (c == 'x' || c == 'X') {
            uint32_t now = millis();
            if (x_cnt && (uint32_t)(now - x_t) < 600u) { g_abort = 1; x_cnt = 0; }
            else { x_cnt = 1; x_t = now; }
        } else if (c == 'p' || c == 'P') {
            g_paused = !g_paused;
        }
    }
    if (x_cnt && (uint32_t)(millis() - x_t) >= 600u) x_cnt = 0;
    return g_abort;
}

static void wait_if_paused(void)
{
    uint32_t tp;

    g_pause_ms = 0;
    if (!g_paused) return;

    motor_stop();
    led_set(1);
    uart_str("  paused (press p to continue)\r\n");
    tp = millis();
    while (g_paused) {
        int c = uart_try_get();
        if (c == 'p' || c == 'P') g_paused = 0;
        if (c == 'x' || c == 'X') { g_abort = 1; g_paused = 0; }
        odo_drain();   /* pushing the car while paused must not bank counts */
        led_set(((millis() / 200u) & 1u) ? 0 : 1);
        delay_ms(5);
    }
    g_pause_ms = millis() - tp;
    led_set(0);
    uart_str("  resumed\r\n");
}

static int32_t speed_for(float remain, int32_t full)
{
    int32_t sp = full;
    if (remain < DECEL_CM) {
        sp = SPEED_MIN + (int32_t)((float)(full - SPEED_MIN) * remain / DECEL_CM);
        if (sp < SPEED_MIN) sp = SPEED_MIN;
    }
    return sp;
}

/* 九宫格格边专用末端缓行（只在纯格边 pure/elem_no<0 使用）。
 * 旧版基础速度约520时，格边最后10cm从约520线性降到300；提速到760后，
 * 同样的10cm末段仍偏快，容易冲过节点。这里把减速坡提前并拉长到
 * GRID_TAIL_DECEL_CM=21cm：从SPEED_BASE=760连续降到SPEED_MIN=300，
 * 最后10cm约为520->300，与旧版格边末端的减速手感一致。
 * 普通路段仍走 DECEL_CM，转向和格内补走逻辑均不使用本函数。 */
static int32_t grid_edge_speed_for(float remain)
{
    int32_t sp = SPEED_BASE;
    if (remain < GRID_TAIL_DECEL_CM) {
        sp = SPEED_MIN + (int32_t)((float)(SPEED_BASE - SPEED_MIN) * remain / GRID_TAIL_DECEL_CM);
        if (sp < SPEED_MIN) sp = SPEED_MIN;
    }
    return sp;
}

/* ==================== 九、镜像接口 ==================== */

/* 镜像接口：唯一开关 g_mirror（运行时按 m 切换）。
 * g_mirror=0 -> 普通赛道，使用 LEGS_NORMAL[]（普通实测里程）。
 * g_mirror=1 -> 镜像赛道，使用 LEGS_MIRROR[]（与拆分前的表相同）。
 * 转向：两表都按原转向编号填写，turn_exec() 按 g_mirror 把每个转角取反；
 * 九宫格入口/出口/目标格及 45 度进出角仍按正手坐标系填写，planner 不做坐标镜像。 */
static uint8_t g_mirror = MIRROR_DEFAULT;

static const Leg *active_legs(void) { return g_mirror ? LEGS_MIRROR : LEGS_NORMAL; }

static float mir_deg(float d) { return g_mirror ? -d : d; }

/* ==================== 十、转弯（纯里程表） ==================== */

static int8_t  g_turn_cut  = 0;   /* 1 = 这次转弯被超时截断，九宫格位姿不可信 */
static uint8_t g_grid_fail = 0;   /* 1 = 九宫格出错，整段放弃 */
static uint8_t g_grid_busy = 0u;  /* 1 = 正在执行九宫格运动（内部沿用原 50ms 稳定等待） */
static uint8_t g_stop_code = 0;   /* 停车原因码：见 halt_blink()，LED 闪几下就是几 */
static int8_t  g_last_turn_dir = 0;  /* +1 右 / -1 左，丢线时先朝这边摸 */
static int8_t  g_last_pid_dir  = 0;  /* 最后一次 PID 修正方向 */

/* 本次两轮增量折合为沿转向方向前进的轮式弧长(cm)：
 * 双轮=(外轮前进-内轮后退)/2；只右轮(1)或只左轮(2)时单轮走的是整段弧长，不能取半。
 * dir>0 右转：左轮前进、右轮后退；dir<0 左转相反。 */
static float turn_wheel_step(float dl, float dr, int32_t dir)
{
    float d;
    if (g_odo_src == 1u) {
        d = (dir > 0) ? -dr : dr;
        return (d > 0.0f) ? d : 0.0f;
    }
    if (g_odo_src == 2u) {
        d = (dir > 0) ? dl : -dl;
        return (d > 0.0f) ? d : 0.0f;
    }
    d = (dir > 0) ? (dl - dr) : (dr - dl);
    return (d > 0.0f) ? d * 0.5f : 0.0f;
}

/* deg > 0 右转，deg < 0 左转。两轮反向原地转。 */
static int8_t turn_deg_wheel(float deg)
{
    float need, got;
    uint32_t t0, t_stall, t_ramp;
    float stall_ref;
    int32_t dir;

    if (deg == 0.0f) return 1;

    need = 3.14159265f * WHEEL_BASE_CM * (deg > 0 ? deg : -deg) / 360.0f;
    need *= (deg > 0.0f) ? TURN_SCALE_RIGHT : TURN_SCALE_LEFT;

    got = 0.0f;
    t0 = millis();
    t_stall = millis();
    stall_ref = 0.0f;
    dir = (deg > 0) ? 1 : -1;

    odo_drain();          /* 丢掉停下来的滑行计数 */
    t_ramp = millis();

    while (got < need) {
        float dl, dr;
        int32_t sp;

        if (poll_cmd()) { motor_stop(); return 0; }
        wait_if_paused();
        if (poll_cmd()) { motor_stop(); return 0; }   /* 'x' while paused */
        t0      += g_pause_ms;                        /* do not turn a pause into a stall */
        t_stall += g_pause_ms;

        odom_take2(&dl, &dr);

        /* 只有两轮位移差才是转角，直行滑行差≈0 不计入。
           一帧 >1cm 只可能是 16 位计数器进位上/下溢判错（或取数漏一次进位），
           这种帧必须丢掉，否则一次就把整个转角算完，转弯被"吞掉"。 */
        if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
            g_odo_glitch++;
            odo_drain();
        } else {
            got += turn_wheel_step(dl, dr, dir);
        }

        sp = speed_for(need - got, SPEED_TURN);
        /* 软起步：从静止一下给 520，轮子先打滑再咬住，每次转多少全看
           地面和电池电压，这就是「转角随机、改系数没用」的主因。
           前 150ms 从 300 线性升到目标速度。 */
        {
            uint32_t el = (uint32_t)(millis() - t_ramp);
            if (el < 150u) {
                int32_t cap = 300 + (int32_t)((SPEED_TURN - 300) * (int32_t)el / 150);
                if (sp > cap) sp = cap;
            }
        }
        if (dir > 0) motor_set(-sp,  sp);
        else         motor_set( sp, -sp);

        if (got - stall_ref > 0.2f) { stall_ref = got; t_stall = millis(); }
        else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_turn_cut = 1;
            g_stop_code = 3u;
            uart_str("  ** STALL: cannot turn **\r\n");
            return -1;
        }
        if ((uint32_t)(millis() - t0) > TURN_TIMEOUT_MS) {
            motor_stop();
            g_turn_cut = 1;
            g_stop_code = 4u;
            uart_str("  ** TIMEOUT: turn **\r\n");
            return -1;
        }

        led_set(1);
        delay_ms(2);
        led_set(0);
    }

    motor_stop();                    /* 主动刹车：剩下的只是制动瞬间的滑行 */
    {
        uint32_t t_end = millis();
        uint8_t k;
        float dl, dr;

        /* 制动滑行也算转角：边刹边读，直到轮停住或 200ms */
        while (got < need && (uint32_t)(millis() - t_end) < 200u) {
            odom_take2(&dl, &dr);
            if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
                g_odo_glitch++;
            } else {
                got += turn_wheel_step(dl, dr, dir);
            }
            delay_ms(2);
        }
        /* 回退：九宫格格内转向用原 50ms；普通段保留 25ms */
        delay_ms(g_grid_busy ? GRID_BRAKE_MS : STOP_BRAKE_MS);

        /* 制动后还差一点：小脉冲补转，最多 4 次 */
        for (k = 0u; k < 4u && got < need; k++) {
            int32_t cs = 160;
            if (poll_cmd()) { motor_stop(); return 0; }
            if (dir > 0) motor_set(-cs,  cs);
            else         motor_set( cs, -cs);
            delay_ms(14);
            motor_stop();
            t_end = millis();
            while ((uint32_t)(millis() - t_end) < 40u && got < need) {
                odom_take2(&dl, &dr);
                if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
                    g_odo_glitch++;
                } else {
                    got += turn_wheel_step(dl, dr, dir);
                }
                delay_ms(2);
            }
            delay_ms(15);
        }
    }
    g_center_i = 35;
    g_last_turn_dir = (int8_t)dir;
    g_turn_cut = 0;
    return 1;
}

/* 陀螺仪闭环原地转：名义单位仍与 turn_deg(deg) 一致，deg>0 右转(顺时针)。
 * 轮式里程同时累计，只作三件事：起步堵转/编码器监测、陀螺失效时无缝切换回轮式、
 * 日志对比。实际停止判据是 MPU6050 的偏航积分，不再依赖 TURN_SCALE_LEFT/RIGHT。 */
/* 制动停稳后的终端验收：轨道实际角度并不完全等于几何角，只要灰度已经
 * 压在中间附近，剩余航向误差在 GYRO_PID_TAKEOVER_MAX_DEG 内就交给外层找线、
 * 直行 PID 或九宫格灰度居中继续修正。陀螺只保留粗定位，不再与灰度争最后几度。
 * 返回 1=灰度可接管；0=偏离过大/未见到线，仍需陀螺修粗差。 */
static uint8_t gyro_gray_takeover_ok(float err)
{
    int16_t vs = 0, non = 0, e;
    g_center_i = 35;                  /* 从正中重新选最近连续簇，不带入转弯前的中心 */
    e = sense_err(&vs, &non);
    (void)vs; (void)non;
    g_gyro_gray_e = e;
    if (e == 999) return 0u;
    if (e > GYRO_PID_TAKEOVER_E || e < -GYRO_PID_TAKEOVER_E) return 0u;
    if (err > GYRO_PID_TAKEOVER_MAX_DEG || err < -GYRO_PID_TAKEOVER_MAX_DEG) return 0u;
    g_center_i = 35;
    g_gyro_takeover = 2u;
    return 1u;
}

static int8_t turn_deg_gyro(float deg)
{
    float target, need_cm, scale, got_w, angle, best_g, wheel_at_best;
    uint32_t t0, t_stall, t_gprog, t_ramp, t_end;
    int32_t dir;
    uint8_t err_run = 0u, gyro_lost = 0u;

    g_gyro_creep_tries = 0u;
    g_gyro_creep_pwm_used = 0;
    g_gyro_cut_x10 = 0;
    g_gyro_brake_x10 = 0;
    g_gyro_cut_angle_deg = 0.0f;
    g_gyro_cut_rate_dps = 0.0f;
    g_gyro_cut_rate_x10 = 0;
    g_gyro_lead_x10 = 0;
    g_gyro_coast_x10 = 0;
    g_gyro_gray_e = 999;
    g_gyro_takeover = 0u;
    if (deg == 0.0f) return 1;
    target = (deg > 0.0f) ? deg : -deg;
    scale = (deg > 0.0f) ? TURN_SCALE_RIGHT : TURN_SCALE_LEFT;
    need_cm = 3.14159265f * WHEEL_BASE_CM * target / 360.0f * scale;
    dir = (deg > 0.0f) ? 1 : -1;
    got_w = 0.0f;
    angle = 0.0f;
    best_g = 0.0f;
    wheel_at_best = 0.0f;

    odo_drain();
    gyro_begin();
    t0 = millis();
    t_stall = t0;
    t_gprog = t0;
    t_ramp = t0;

    while (1) {
        uint32_t now;
        float dl, dr, prog_g, rem, remain, cap_f;
        float omega_g = 0.0f, lead_deg = 0.0f;
        int32_t sp, cap;

        if (poll_cmd()) { motor_stop(); return 0; }
        if (g_paused) {
            /* 暂停到达：先短接电机，但继续积分这段制动惯性角并累计同向轮式弧长；
               停稳后才进入按键等待，恢复时 resync 只丢掉已静止的等待时间。 */
            uint32_t tp = millis(), pd;
            uint8_t still = 0u, pause_lost = 0u;
            motor_stop();
            while (1) {
                float dlp, drp;
                odom_take2(&dlp, &drp);
                if (dlp < -1.0f || dlp > 1.0f || drp < -1.0f || drp > 1.0f) {
                    g_odo_glitch++;
                } else {
                    got_w += turn_wheel_step(dlp, drp, dir);
                }
                angle += gyro_update_deg();
                if (!g_gyro_last_ok) {
                    if (++err_run > 20u) { pause_lost = 1u; motor_stop(); break; }
                } else {
                    err_run = 0u;
                }
                pd = (uint32_t)(millis() - tp);
                if (pd >= (uint32_t)(g_grid_busy ? GRID_BRAKE_MS : STOP_BRAKE_MS)) {
                    if (dlp > -0.005f && dlp < 0.005f && drp > -0.005f && drp < 0.005f) still++;
                    else still = 0u;
                    if (still >= 4u) break;
                }
                if (pd >= GYRO_BRAKE_MAX_MS) break;
                delay_ms(2);
            }
            pd = (uint32_t)(millis() - tp);
            t0 += pd;
            t_stall += pd;
            t_gprog += pd;
            t_ramp += pd;
            if (pause_lost) {
                g_gyro_ok = 0u;
                uart_str("  !! [gyro] I2C read lost while pausing -> wheel-odometer fallback\n");
            }
            wait_if_paused();
            if (g_pause_ms) {
                t0 += g_pause_ms;
                t_stall += g_pause_ms;
                t_gprog += g_pause_ms;
                t_ramp += g_pause_ms;
            }
            gyro_resync();
            if (poll_cmd()) { motor_stop(); return 0; }
            if (pause_lost) {
                remain = need_cm - got_w;
                if (remain <= 0.05f) {
                    g_center_i = 35; g_last_turn_dir = (int8_t)dir; g_turn_cut = 0; return 1;
                }
                return turn_deg_wheel((float)dir * remain * 360.0f / (3.14159265f * WHEEL_BASE_CM * scale));
            }
            continue;
        }

        odom_take2(&dl, &dr);
        if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
            g_odo_glitch++;
            odo_drain();
        } else {
            got_w += turn_wheel_step(dl, dr, dir);
        }

        angle += gyro_update_deg();
        now = millis();
        if (!g_gyro_last_ok) {
            if (++err_run > 20u) {
                g_gyro_ok = 0u;
                uart_str("  !! [gyro] I2C read lost during turn -> wheel-odometer fallback\n");
                motor_stop();
                remain = need_cm - got_w;
                if (remain <= 0.05f) {
                    g_center_i = 35; g_last_turn_dir = (int8_t)dir; g_turn_cut = 0; return 1;
                }
                return turn_deg_wheel((float)dir * remain * 360.0f / (3.14159265f * WHEEL_BASE_CM * scale));
            }
        } else {
            err_run = 0u;
        }

        prog_g = (float)dir * angle;
        if (prog_g > best_g + 0.25f) {
            best_g = prog_g;
            wheel_at_best = got_w;
            t_stall = now;
            t_gprog = now;
        }
        /* 两个轮子明确在转，陀螺却连续没有角度进展：传感器/符号问题，退回轮式。 */
        if ((uint32_t)(now - t_gprog) > GYRO_FAIL_MS && (got_w - wheel_at_best) > 0.5f) {
            g_gyro_ok = 0u;
            uart_str("  !! [gyro] no angle progress while wheels move -> wheel-odometer fallback\n");
            motor_stop();
            remain = need_cm - got_w;
            if (remain <= 0.05f) {
                g_center_i = 35; g_last_turn_dir = (int8_t)dir; g_turn_cut = 0; return 1;
            }
            return turn_deg_wheel((float)dir * remain * 360.0f / (3.14159265f * WHEEL_BASE_CM * scale));
        }

        /* 提前切停：不是等到已转够角度才松油门。若当前角速度在短接制动tau内
         * 还会继续转 lead_deg，那么 prog_g+lead_deg 已到目标就立即停机，
         * 让惯性把车带到目标附近。先慢后修，不先把车高速甩过目标。 */
        if (g_gyro_last_ok) {
            omega_g = (float)dir * (float)g_gyro_sign * g_gyro_last_rate_dps * GYRO_YAW_CAL;
            if (omega_g > 0.0f) {
                int32_t ti = (dir > 0) ? 0 : 1;
                lead_deg = omega_g * g_gyro_lead_tau_ms[ti] * 0.001f;
            }
        }
        if (prog_g >= target || (g_gyro_last_ok && omega_g > 0.0f && prog_g >= GYRO_LEAD_MIN_PROGRESS_DEG && prog_g + lead_deg >= target)) {
            g_gyro_cut_x10 = (int32_t)(angle * 10.0f);
            g_gyro_cut_angle_deg = angle;
            g_gyro_cut_rate_dps = (g_gyro_last_ok) ? omega_g : 0.0f;
            g_gyro_cut_rate_x10 = (int32_t)(g_gyro_cut_rate_dps * 10.0f);
            g_gyro_lead_x10 = (int32_t)(lead_deg * 10.0f);
            break;
        }

        /* 角度减速曲线：最后 GYRO_SLOW_DEG 度从 SPEED_TURN 线性降到 GYRO_MIN_PWM。 */
        rem = target - prog_g;
        if (rem < GYRO_SLOW_DEG) {
            sp = GYRO_MIN_PWM + (int32_t)((float)(SPEED_TURN - GYRO_MIN_PWM) * rem / GYRO_SLOW_DEG);
            if (sp < GYRO_MIN_PWM) sp = GYRO_MIN_PWM;
        } else {
            sp = SPEED_TURN;
        }
        /* 原有软起步：前 150ms 从 300 线性升到 SPEED_TURN，减少起步打滑。 */
        {
            uint32_t el = (uint32_t)(millis() - t_ramp);
            if (el < 150u) {
                cap = 300 + (int32_t)((SPEED_TURN - 300) * (int32_t)el / 150);
                cap_f = (float)cap;
                if ((float)sp > cap_f) sp = cap;
            }
        }
        if (dir > 0) motor_set(-sp, sp);
        else         motor_set(sp, -sp);

        if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_turn_cut = 1;
            g_stop_code = 3u;
            gyro_turn_log(deg, angle, got_w, target);
            uart_str("  ** STALL: no gyro rotation while turning **\n");
            return -1;
        }
        if ((uint32_t)(millis() - t0) > TURN_TIMEOUT_MS) {
            motor_stop();
            g_turn_cut = 1;
            g_stop_code = 4u;
            gyro_turn_log(deg, angle, got_w, target);
            uart_str("  ** TIMEOUT: gyro turn **\n");
            return -1;
        }

        led_set(1);
        delay_ms(2);
        led_set(0);
    }

    /* 主动短接制动。制动期间继续读陀螺（不能清零，否则丢掉真实过冲）；同时等轮子停稳。 */
    motor_stop();
    t_end = millis();
    {
        uint8_t still = 0u, gstable = 0u;
        while (1) {
            uint32_t el;
            float dl, dr, dt;
            odom_take2(&dl, &dr);
            if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
                g_odo_glitch++;
            } else {
                got_w += turn_wheel_step(dl, dr, dir);
            }
            dt = gyro_update_deg();
            angle += dt;
            if (!g_gyro_last_ok) {
                if (++err_run > 20u) {
                    g_gyro_ok = 0u;
                    uart_str("  !! [gyro] I2C read lost during brake -> wheel-odometer fallback\n");
                    {
                        float remain = need_cm - got_w;
                        if (remain <= 0.05f) {
                            g_center_i = 35; g_last_turn_dir = (int8_t)dir; g_turn_cut = 0; return 1;
                        }
                        return turn_deg_wheel((float)dir * remain * 360.0f / (3.14159265f * WHEEL_BASE_CM * scale));
                    }
                }
                gstable = 0u;
            } else {
                err_run = 0u;
                if (g_gyro_last_rate_dps > -GYRO_SETTLE_DPS && g_gyro_last_rate_dps < GYRO_SETTLE_DPS) gstable++;
                else gstable = 0u;
            }
            el = (uint32_t)(millis() - t_end);
            if (el >= (uint32_t)(g_grid_busy ? GRID_BRAKE_MS : STOP_BRAKE_MS)) {
                if (dl > -0.005f && dl < 0.005f && dr > -0.005f && dr < 0.005f) still++;
                else still = 0u;
                if (still >= 4u && gstable >= GYRO_SETTLE_N) break;
            }
            if (el >= GYRO_BRAKE_MAX_MS) break;
            delay_ms(2);
        }
    }
    g_gyro_brake_x10 = (int32_t)(angle * 10.0f);
    {
        float coast_g = (float)dir * (angle - g_gyro_cut_angle_deg);
        g_gyro_coast_x10 = (int32_t)(coast_g * 10.0f);
        if (g_gyro_cut_rate_dps >= GYRO_LEAD_MIN_RATE_DPS && coast_g > 0.05f) {
            uint8_t ti = (dir > 0) ? 0u : 1u;
            float tau_ms = coast_g / g_gyro_cut_rate_dps * 1000.0f;
            if (tau_ms < GYRO_LEAD_TAU_MIN_MS) tau_ms = GYRO_LEAD_TAU_MIN_MS;
            if (tau_ms > GYRO_LEAD_TAU_MAX_MS) tau_ms = GYRO_LEAD_TAU_MAX_MS;
            g_gyro_lead_tau_ms[ti] = tau_ms;      /* 该物理方向下一次用实测值预测 */
        }
    }

    /* 到位后的终端微调：右转/左转脉冲各有独立的PWM与脉宽记忆。
     * 没咬住（朝目标进展不足）-> 只加力该方向：先加PWM，满额后加脉宽。
     * 修过头并越过目标超出容差 -> 只削弱该方向：先减半脉宽至最短，再降PWM。
     * 每次脉冲后短接制动，持续积分直到角速率稳定或到上限，避免把残动误判为已停。 */
    {
        uint8_t k;
        int32_t cpwm[2] = { GYRO_CREEP_PWM, GYRO_CREEP_PWM };   /* [0]=右转(顺时针) 脉冲 [1]=左转(逆时针) 脉冲 */
        uint16_t cms[2] = { GYRO_CREEP_MS, GYRO_CREEP_MS };
        float prog_before = 0.0f, moved_g = 0.0f;
        g_gyro_creep_tries = 0u;
        g_gyro_creep_pwm_used = 0;
        err_run = 0u;
        for (k = 0u; k < GYRO_CREEP_MAX; k++) {
            float err, err_before, err_after;
            int32_t pdir, cs;
            uint16_t on_ms;
            uint8_t idx;
            uint32_t tp;
            if (poll_cmd()) { motor_stop(); gyro_turn_log(deg, angle, got_w, target); return 0; }
            wait_if_paused();
            if (g_pause_ms) gyro_resync();
            if (poll_cmd()) { motor_stop(); gyro_turn_log(deg, angle, got_w, target); return 0; }
            err = target - (float)dir * angle;     /* >0 还差，<0 转过头了 */
            if (err > -GYRO_STOP_TOL_DEG && err < GYRO_STOP_TOL_DEG) {
                g_gyro_takeover = 1u;              /* 已在粗转合格窗：不补转，交给后续灰度/PID */
                break;
            }
            if (gyro_gray_takeover_ok(err)) break; /* 线已居中附近：由灰度居中/直行 PID 收尾 */
            err_before = err;
            pdir = (err > 0.0f) ? dir : -dir;      /* 朝目标实际需要的转向 */
            idx = (pdir > 0) ? 0u : 1u;
            cs = cpwm[idx];
            on_ms = cms[idx];
            g_gyro_creep_tries = (uint32_t)(k + 1u);
            g_gyro_creep_pwm_used = cs;
            prog_before = (float)dir * angle;
            if (pdir > 0) motor_set(-cs, cs);
            else          motor_set(cs, -cs);
            tp = millis();
            while ((uint32_t)(millis() - tp) < on_ms) {
                angle += gyro_update_deg();
                if (!g_gyro_last_ok) {
                    if (++err_run > 20u) { gyro_lost = 1u; break; }
                } else {
                    err_run = 0u;
                }
                delay_ms(2);
            }
            motor_stop();
            if (gyro_lost) break;
            tp = millis();
            {
                uint8_t stable_rate = 0u;
                while (1) {
                    uint32_t el;
                    angle += gyro_update_deg();
                    if (!g_gyro_last_ok) {
                        stable_rate = 0u;
                        if (++err_run > 20u) { gyro_lost = 1u; break; }
                    } else {
                        err_run = 0u;
                        if (g_gyro_last_rate_dps > -GYRO_SETTLE_DPS && g_gyro_last_rate_dps < GYRO_SETTLE_DPS) stable_rate++;
                        else stable_rate = 0u;
                    }
                    el = (uint32_t)(millis() - tp);
                    if (el >= GYRO_CREEP_COAST_MS && stable_rate >= GYRO_SETTLE_N) break;
                    if (el >= GYRO_BRAKE_MAX_MS) break;
                    delay_ms(2);
                }
            }
            if (gyro_lost) break;
            /* Positive means this physical pulse moved in the direction needed to reduce err_before. */
            moved_g = (((float)dir * angle) - prog_before) * ((err_before > 0.0f) ? 1.0f : -1.0f);
            err_after = target - (float)dir * angle;
            uart_num("    [creep] n=", (int32_t)(k + 1u));
            uart_num(" pwm=", cs);
            uart_num(" ms=", (int32_t)on_ms);
            uart_num(" moved_x10=", (int32_t)(moved_g * 10.0f));
            uart_num(" err_before_x10=", (int32_t)(err_before * 10.0f));
            uart_num(" err_after_x10=", (int32_t)(err_after * 10.0f));
            uart_num(" rerr=", (int32_t)g_gyro_read_errs);
            uart_str("\n");
            if (moved_g < GYRO_CREEP_PROGRESS_DEG) {
                if (cpwm[idx] < GYRO_CREEP_PWM_MAX) {
                    cpwm[idx] += GYRO_CREEP_PWM_STEP;
                    if (cpwm[idx] > GYRO_CREEP_PWM_MAX) cpwm[idx] = GYRO_CREEP_PWM_MAX;
                } else if (cms[idx] < GYRO_CREEP_MS) {
                    cms[idx]++;
                }
            } else if ((err_before * err_after) < 0.0f && (err_after >= GYRO_STOP_TOL_DEG || err_after <= -GYRO_STOP_TOL_DEG)) {
                /* This direction crossed the target too far: remember a weaker pulse for it only. */
                if (cms[idx] > GYRO_CREEP_MS_MIN) {
                    uint16_t half = (uint16_t)(cms[idx] / 2u);
                    if (half < GYRO_CREEP_MS_MIN) half = GYRO_CREEP_MS_MIN;
                    cms[idx] = half;
                } else if (cpwm[idx] > GYRO_CREEP_PWM_MIN) {
                    cpwm[idx] -= GYRO_CREEP_PWM_DOWN_STEP;
                    if (cpwm[idx] < GYRO_CREEP_PWM_MIN) cpwm[idx] = GYRO_CREEP_PWM_MIN;
                }
            } else if ((err_after > GYRO_CREEP_FAR_DEG || err_after < -GYRO_CREEP_FAR_DEG) &&
                       err_before * err_after > 0.0f && moved_g < 0.5f * ((err_before > 0.0f) ? err_before : -err_before)) {
                /* 咬住且方向正确，但离目标仍较远而每发只挪一点：逐步加大该方向出力，
                 * 先把大残差快点补回来；越过目标时由上面的阻尼分支自动收力。 */
                if (cpwm[idx] < GYRO_CREEP_PWM_MAX) {
                    cpwm[idx] += GYRO_CREEP_PWM_STEP;
                    if (cpwm[idx] > GYRO_CREEP_PWM_MAX) cpwm[idx] = GYRO_CREEP_PWM_MAX;
                }
            }
        }
        if (gyro_lost) {
            motor_stop();
            g_gyro_ok = 0u;
            uart_str("  !! [gyro] I2C read lost during final correction -> pose not trusted, stop\n");
        }
    }

    {
        float final_err = target - (float)dir * angle;
        if (!gyro_lost && g_gyro_takeover == 0u) {
            if (final_err > -GYRO_STOP_TOL_DEG && final_err < GYRO_STOP_TOL_DEG) {
                g_gyro_takeover = 1u;
            } else {
                (void)gyro_gray_takeover_ok(final_err); /* last pulse may have brought the line into range */
            }
        }
    }
    gyro_turn_log(deg, angle, got_w, target);
    if (gyro_lost || g_gyro_takeover == 0u) {
        motor_stop();
        g_turn_cut = 1;
        g_stop_code = 9u;
        uart_str("  ** TURN FAIL: gyro residual outside coarse window and no gray takeover (or read lost) **\n");
        return -1;
    }
    g_center_i = 35;
    g_last_turn_dir = (int8_t)dir;
    g_turn_cut = 0;
    return 1;
}

/* 原地转唯一入口：陀螺就绪走角度闭环；未接/标定被拒/运行中失效走原轮式里程。 */
static int8_t turn_deg(float deg)
{
    if (GYRO_EN && g_gyro_ok) return turn_deg_gyro(deg);
    return turn_deg_wheel(deg);
}

/* ============ 不停车转弯（原固件方案）============
 * 原理与旧代码一致：两轮都正转，外轮快、内轮慢，转角仍然用两轮位移差算（ω=(v_out-v_in)/B）。
 * dir = deg 的符号：>0 右转（顺时针），<0 左转。 */
static int8_t turn_roll(int16_t deg)
{
    float adeg, need, got, stall_ref, r;
    int32_t v_out, v_in, dir;
    uint32_t t0, t_stall;

    if (deg == 0) return 1;

    adeg  = (deg > 0) ? (float)deg : -(float)deg;
    need  = 3.14159265f * WHEEL_BASE_CM * adeg / 360.0f * TURN_SCALE_ROLL;
    r     = WHEEL_BASE_CM / (2.0f * TURN_ROLL_R);
    v_out = (int32_t)(TURN_ROLL_PWM * (1.0f + r));
    v_in  = (int32_t)(TURN_ROLL_PWM * (1.0f - r));
    dir   = (deg > 0) ? 1 : -1;
    got   = 0.0f;
    stall_ref = 0.0f;

    if (v_out > 999) v_out = 999;
    if (v_in  > 999) v_in  = 999;
    if (v_in  < 0)   v_in  = 0;

    uart_str("  roll-turn ");
    uart_int((int32_t)deg);
    uart_str(" deg, need=");
    uart_int((int32_t)(need * 10.0f));
    uart_str("mm  L=");
    uart_int(v_out);
    uart_str(" R=");
    uart_int(v_in);
    uart_str("\r\n");

    odo_drain();                            /* 丢掉之前的计数（车本身还在动） */
    t0 = millis();
    t_stall = t0;

    while (got < need) {
        float dl, dr, d;

        if (poll_cmd()) { motor_stop(); return 0; }
        wait_if_paused();
        if (poll_cmd()) { motor_stop(); return 0; }
        t0      += g_pause_ms;
        t_stall += g_pause_ms;

        odom_take2(&dl, &dr);
        if (g_odo_src) {
            d = (dir > 0) ? -dr : dr;
            if (d > 0.0f) got += d;
        } else {
            d = (dir > 0) ? (dl - dr) : (dr - dl);
            if (d > 0.0f) got += d * 0.5f;
        }

        if (dir > 0) motor_set(v_in,  v_out);   /* 右转：右内 左外 */
        else         motor_set(v_out, v_in);    /* 左转：左内 右外 */

        if (got - stall_ref > 0.2f) { stall_ref = got; t_stall = millis(); }
        else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_stop_code = 3u;
            uart_str("  ** STALL: roll turn **\r\n");
            return -1;
        }
        if ((uint32_t)(millis() - t0) > TURN_TIMEOUT_MS) {
            motor_stop();
            g_stop_code = 4u;
            uart_str("  ** TIMEOUT: roll turn **\r\n");
            return -1;
        }

        led_set(1);
        delay_ms(2);
        led_set(0);
    }

    motor_stop();
    delay_ms(g_grid_busy ? GRID_BRAKE_MS : STOP_BRAKE_MS);
    uart_str("  roll done, walked=");
    uart_int((int32_t)(got * 10.0f));
    uart_str("mm\r\n");

    /* 这段圆弧让车沿"新方向"已经前进 adv，下一元素里程要扣掉它 */
    {
        float th = adeg * 3.14159265f / 180.0f;
        float adv = TURN_ROLL_R * sinf(th) - TURN_ROLL_ADV * cosf(th);
        if (adv < 0.0f) adv = 0.0f;
        if (adv > 80.0f) adv = 80.0f;
        g_trim_cm = TURN_TRIM_NEXT ? adv : 0.0f;
        uart_str("  rolled forward ");
        uart_int((int32_t)(g_trim_cm * 10.0f));
        uart_str("mm along the next element (will be trimmed)\r\n");
    }

    g_last_turn_dir = (int8_t)dir;
    g_turn_cut = 0;
    return 1;
}

/* 全车唯一的转向出口：镜像在这里翻号 */
static int8_t turn_exec(float deg)
{
    float d = mir_deg(deg);

    g_turn_cut = 0;
    if (TURN_ROLL) return turn_roll((int16_t)d);   /* 原固件方案：不停车边走边转 */
    return turn_deg(d);                            /* 原固件默认：停车原地转 */
}

/* ==================== 十一、丢线找线 ==================== */

static int scan_any_line(void)
{
    uint8_t i;
    adc_scan();
    for (i = 0; i < SENSOR_N; i++) {
        if (!(g_ok_mask & (uint8_t)(1u << i))) continue;
        if (whiteness(i) >= SCAN_ANY_V) return 1;
    }
    return 0;
}

/* 原地转 deg；转到、或途中任一路压线就停。1=见到线 0=没见到 -1=按了 x 或堵转 */
static int scan_rot(float deg, int32_t dir)
{
    /* dir 是物理方向，不要再按镜像翻一次：计划转向的镜像已经在
       turn_exec(mir_deg) 里做完，这里再翻会双重镜像，找线往反方向转。 */
    float need = 3.14159265f * WHEEL_BASE_CM * (deg > 0 ? deg : -deg) / 360.0f
               * ((dir > 0) ? TURN_SCALE_RIGHT : TURN_SCALE_LEFT);
    float got = 0.0f, stall_ref = 0.0f;
    uint32_t t0 = millis(), t_stall = millis();
    int32_t sp;

    odo_drain();   /* 先丢掉残留 */

    while (got < need) {
        float dl, dr, d;
        if (poll_cmd()) { motor_stop(); return -1; }
        wait_if_paused();
        t0 += g_pause_ms;
        t_stall += g_pause_ms;
        if (poll_cmd()) { motor_stop(); return -1; }

        odom_take2(&dl, &dr);
        if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
            g_odo_glitch++;
        } else if (g_odo_src) {
            float sw = (g_odo_src == 2u) ? dl : dr;   /* 2 = 只用左轮 */
            d = (dir > 0) ? -sw : sw;
            if (d > 0.0f) got += d;
        } else {
            d = (dir > 0) ? (dl - dr) : (dr - dl);
            if (d > 0.0f) got += d * 0.5f;
        }

        if (got - stall_ref > 0.2f) {
            stall_ref = got;
            t_stall = millis();
        } else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_stop_code = 3u;
            uart_str("  ** [scan] STALL: no rotation **\r\n");
            return -1;
        }

        if (scan_any_line()) { motor_stop(); g_center_i = 35; return 1; }

        sp = speed_for(need - got, SCAN_PWM);
        if (dir > 0) motor_set(-sp,  sp);
        else         motor_set( sp, -sp);

        if ((uint32_t)(millis() - t0) > SCAN_ROT_MS) break;
        led_set(1);
        delay_ms(4);
        led_set(0);
    }
    motor_stop();
    delay_ms(120);
    if (scan_any_line()) { g_center_i = 35; return 1; }
    return 0;
}

/* 后退 cm，扫到线就停。1=见到线 0=退够了 -1=按了 x 或堵转 */
static int scan_back(float cm)
{
    float got = 0.0f, stall_ref = 0.0f;
    uint32_t t0 = millis(), t_stall = millis();

    odo_drain();

    while (got < cm) {
        float dl, dr, d;
        if (poll_cmd()) { motor_stop(); return -1; }
        wait_if_paused();
        t0 += g_pause_ms;
        t_stall += g_pause_ms;
        if (poll_cmd()) { motor_stop(); return -1; }

        odom_take2(&dl, &dr);
        if (dl < -1.0f || dl > 1.0f || dr < -1.0f || dr > 1.0f) {
            g_odo_glitch++;
        } else {
            d = (dl + dr) * 0.5f;
            if (d < 0.0f) got += -d;
        }

        if (got - stall_ref > 0.2f) {
            stall_ref = got;
            t_stall = millis();
        } else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_stop_code = 3u;
            uart_str("  ** [back] STALL: no moving **\r\n");
            return -1;
        }

        if (scan_any_line()) { motor_stop(); g_center_i = 35; return 1; }

        motor_set(-SCAN_BACK_PWM, -SCAN_BACK_PWM);

        if ((uint32_t)(millis() - t0) > 8000u) break;
        delay_ms(4);
    }
    motor_stop();
    delay_ms(120);
    if (scan_any_line()) { g_center_i = 35; return 1; }
    return 0;
}

/* 主入口：已在线直接放行。否则以转弯后的理论朝向为0度，原地左右交替
 * 找线：先向d1一侧走SCAN_DEG，随即反向走2*SCAN_DEG到对侧同幅位置；
 * 下一轮再向两侧各多外扩SCAN_DEG，每侧最多SCAN_SWEEP_STEPS步。
 * 不再沿上次转弯方向先连续搜到60度；九宫格/连续弯里相邻格线通常与
 * 当前理论朝向差约90度，先单侧深入会先碰到那条线而误当成目标线。
 * 扫不到才后退SCAN_BACK_CM后重试。first_dir!=0时用它作为首选侧。 */
static int8_t scan_find_line_ex(const char *why, int8_t first_dir)
{
    int32_t r;
    int16_t k, j;
    int8_t f;
    int8_t d1 = (first_dir != 0) ? first_dir
              : ((g_last_turn_dir != 0) ? g_last_turn_dir : (int8_t)+1);
    float target = 0.0f;

    (void)why;
    if (scan_any_line()) return 1;

    for (r = 1; r <= SCAN_MAX_ROUNDS; r++) {
        for (k = 1; k <= SCAN_SWEEP_STEPS; k++) {
            for (j = 0; j < 2; j++) {
                int8_t side = (j == 0) ? d1 : (int8_t)(-d1);
                float aim = SCAN_DEG * (float)k * (float)side;
                float delta = aim - target;
                float mag = (delta >= 0.0f) ? delta : -delta;
                f = (int8_t)scan_rot(mag, (delta >= 0.0f) ? +1 : -1);
                if (f < 0) { odo_drain(); return g_abort ? 0 : -1; }
                if (f == 1) goto found;
                target = aim;
            }
        }
        if (target != 0.0f) {
            /* 最后一轮停在-d1侧；沿原路对称回到理论朝向再决定是否后退。 */
            f = (int8_t)scan_rot((target > 0.0f) ? target : -target,
                                 (target > 0.0f) ? -1 : +1);
            if (f < 0) { odo_drain(); return g_abort ? 0 : -1; }
            if (f == 1) goto found;
            target = 0.0f;
        }
        f = scan_back(SCAN_BACK_CM);
        if (f < 0) { odo_drain(); return g_abort ? 0 : -1; }
        if (f == 1) goto found;
    }

    g_stop_code = 5u;
    uart_str("  ** [align] FAIL: still no line after ");
    uart_int(SCAN_MAX_ROUNDS);
    uart_str(" rounds, stopping **\r\n");
    motor_stop();
    odo_drain();
    return -1;

found:
    motor_stop();
    delay_ms(10);
    odo_drain();       /* 找线走的距离不计入里程表 */
    g_center_i = 35;
    return 1;
}

static int8_t scan_find_line(const char *why) { return scan_find_line_ex(why, 0); }

/* 九宫格找线救援：只在原地小角度左右摆头找线，绝不前进/后退 —— 所以不改变
 * 里程表位置（格边位置误差不会因找线再累积）。扫到线即停；扫不到把头转回
 * 原朝向再放行（不判死）。返回 1 = 有结论（扫到了或放弃继续），0 = 被 x 打断。 */
static int8_t grid_recover_line(void)
{
    int8_t d1 = (g_last_turn_dir != 0) ? g_last_turn_dir : +1;
    int16_t k, j;
    int8_t f;
    float target = 0.0f;

    motor_stop();
    delay_ms(20);
    if (scan_any_line()) { g_center_i = 35; return 1; }

    /* 理论朝向为中心，左右交替外扩：+15,-15,+30,-30（d1=+1为例）。
     * 每侧上限GRID_SCAN_STEPS*GRID_SCAN_DEG=30度，先到目标线就停；
     * 不在单侧连续深挖，避免把隔壁90度方向的格线当成转弯后的目标线。 */
    for (k = 1; k <= GRID_SCAN_STEPS; k++) {
        for (j = 0; j < 2; j++) {
            int8_t side = (j == 0) ? d1 : (int8_t)(-d1);
            float aim = GRID_SCAN_DEG * (float)k * (float)side;
            float delta = aim - target;
            float mag = (delta >= 0.0f) ? delta : -delta;
            f = (int8_t)scan_rot(mag, (delta >= 0.0f) ? +1 : -1);
            if (f < 0) { if (!g_abort) { g_stop_code = 3u; } return 0; }
            if (f == 1) return 1;
            target = aim;
        }
    }
    /* 没找到线：沿原路对称回到原朝向，让下一段仍按原朝向行驶。 */
    if (target != 0.0f) {
        f = (int8_t)scan_rot((target > 0.0f) ? target : -target,
                             (target > 0.0f) ? -1 : +1);
        if (f < 0) { if (!g_abort) { g_stop_code = 3u; } return 0; }
        if (f == 1) return 1;
    }
    return 1;
}

/* 九宫格专用找线：有任意一路见到线就放行，否则原地摆头扫（grid_recover_line）。
 * 返回 1 = 有结论（扫到了或放弃继续），0 = 被 x 打断。 */
static int8_t scan_find_line_grid(const char *why)
{
    (void)why;
    if (scan_any_line()) return 1;
    if (!grid_recover_line()) return 0;
    return 1;
}

/* ==================== 十二、走距离（里程表引擎） ==================== */

/* run_cm()：按里程表直走，直行段用 PID 循迹；需要关 PID 的窗口由
 * NOPID_ZONES 表给出。elem_no <= 0 表示九宫格格边（pure：不修正转向，
 * 只看里程/节点横线）。sprint = 1 仅用于冲刺段（全速、不减速）。
 * 返回 1 = 走完，0 = 被 x 打断，-1 = 堵转/超时/找线失败。 */

static uint8_t in_nopid(int elem, float done)
{
    int k;
    if (elem <= 0) return 0u;
    for (k = 0; k < NOPID_N; k++) {
        if (NOPID_ZONES[k].elem == (uint8_t)elem &&
            done >= NOPID_ZONES[k].from && done < NOPID_ZONES[k].to) return 1u;
    }
    return 0u;
}

/* 同一张表的 no_scan 标志：窗口内丢线不触发找线 */
static uint8_t in_no_scan(int elem, float done)
{
    int k;
    if (elem <= 0) return 0u;
    for (k = 0; k < NOPID_N; k++) {
        if (NOPID_ZONES[k].elem == (uint8_t)elem && NOPID_ZONES[k].no_scan &&
            done >= NOPID_ZONES[k].from && done < NOPID_ZONES[k].to) return 1u;
    }
    return 0u;
}

/* SLOW_ZONES：窗口内只压低直行速度，不抬高 */
static int32_t speed_cap(int elem, float done, int32_t sp)
{
    int k;
    if (elem <= 0) return sp;
    for (k = 0; k < SLOW_N; k++) {
        if (SLOW_ZONES[k].elem != (uint8_t)elem) continue;
        if (done < SLOW_ZONES[k].from || done >= SLOW_ZONES[k].to) continue;
        {
            int32_t want = (int32_t)SLOW_ZONES[k].speed;
            /* 刚进区间那几厘米是从静止起步：300 带不动，先给一脚 */
            if ((done - SLOW_ZONES[k].from) < SLOW_LAUNCH_CM && want < SLOW_LAUNCH_PWM)
                want = SLOW_LAUNCH_PWM;
            if (want < sp) sp = want;
        }
    }
    return sp;
}

static int8_t run_cm(float target_cm, uint8_t sprint, int elem_no)
{
    float done = 0.0f;
    uint32_t t0 = millis(), t_stall = millis();
    uint32_t t_lost = 0, t_junc = 0, t_glost = 0;
    uint32_t leg_to = 10000u + (uint32_t)(target_cm * 150.0f);
    float stall_ref = 0.0f;
    float e_prev = 0.0f, e_int = 0.0f;
    uint8_t e_first = 1;
    uint32_t t_arm = millis();   /* 起跑时刻：最初 LOST_ARM_MS 内不判丢线 */
    uint8_t stall_n = 0;
    int16_t last_e = 0;
    uint8_t seen_line = 0;
    uint8_t snapped = 0u;
    uint8_t seg3_aligned = 0u;   /* 第3段灰度对准已执行标记：本段只触发一次 */
    /* elem_no <= 0 = 九宫格格边：纯里程，不修正转向、不扫线 */
    uint8_t pure = (uint8_t)(elem_no <= 0 ? 1u : 0u);
    uint8_t  is_ring = is_ring_elem(elem_no);
    float    kp  = is_ring ? RING_KP : KP;
    float    kd  = is_ring ? RING_KD : KD;
    float    smx = is_ring ? (float)RING_STEER_MAX : (float)STEER_MAX;
    int32_t  spd = is_ring ? RING_SPEED : SPEED_BASE;
    int32_t  wmn = is_ring ? RING_WHEEL_MIN : WHEEL_MIN;

    if (is_ring) {
        uart_str("  [RING] aggressive PID: kp_x10=");
        uart_int((int32_t)(kp * 10.0f));
        uart_str(" kd_x10=");
        uart_int((int32_t)(kd * 10.0f));
        uart_str(" steer_max=");
        uart_int((int32_t)smx);
        uart_str(" speed=");
        uart_int(spd);
        uart_str(" wheel_min=");
        uart_int(wmn);
        uart_str(" boost=");
        uart_int(RING_BOOST);
        uart_str(" tail_no_pid(mm)=");
        uart_int((int32_t)(PID_TAIL_CM * 10.0f));
        uart_str("\r\n");
    }

    odo_drain();          /* 上一动作残留不计入本元素 */
    if (!pure && g_trim_cm > 0.0f) {
        target_cm -= g_trim_cm;
        if (target_cm < 1.0f) target_cm = 1.0f;
        g_trim_cm = 0.0f;
    }

    /* 元素 1 开跑：先补一脚（520 从静止可能带不动），顺便自检两轮编码器。
       这段里程随后丢掉，不算进第一个元素。 */
    if (elem_no == 1 && !pure) {
        float qa, qb;
        motor_set(700, 700);
        delay_ms(150);
        motor_stop();
        odom_take2(&qa, &qb);
        if (qa < -0.1f && qb > 0.1f) {
            g_esl = (int8_t)(-g_esl);
            uart_str("  !! LEFT encoder sign auto-flipped\r\n");
        } else if (qb < -0.1f && qa > 0.1f) {
            g_esr = (int8_t)(-g_esr);
            uart_str("  !! RIGHT encoder sign auto-flipped\r\n");
        } else if (qa * qb < 0.0f) {
            uart_str("  !! both encoders negative? check motor wiring\r\n");
        }
        if (qa < 0.1f && qa > -0.1f && (qb > 0.3f || qb < -0.3f)) {
            g_odo_src = 1u;
            uart_str("  !! LEFT encoder reads 0 -> odometry uses RIGHT wheel only\r\n");
        }
        if (qb < 0.1f && qb > -0.1f && (qa > 0.3f || qa < -0.3f)) {
            g_odo_src = 2u;
            uart_str("  !! RIGHT encoder reads 0 -> odometry uses LEFT wheel only\r\n");
        }
        odo_drain();
        t0      = millis();
        t_stall = millis();
        stall_ref = done;
        t_arm   = millis();
    }

    while (done < target_cm) {
        float dl, dr;
        int16_t vs = 0, non = 0;
        int16_t e;
        float pid = 0.0f;
        int32_t sp, steer, pr, pl;
        uint8_t frozen, no_pid;

        if (poll_cmd()) { motor_stop(); return 0; }
        wait_if_paused();
        if (poll_cmd()) { motor_stop(); return 0; }   /* 'x' while paused */
        t0      += g_pause_ms;                        /* do not turn a pause into a stall */
        t_stall += g_pause_ms;

        odo_step(&dl, &dr);
        if (g_odo_src == 1)      done += dr;
        else if (g_odo_src == 2) done += dl;
        else                     done += (dl + dr) * 0.5f;

        /* 第3段走到 15cm：先停车，用八路灰度原地微调车头把线对到正中，再一次执行。
         * grid_center_line() 末尾已 odo_drain()：原地转动的编码器计数不进本次里程；
         * 对准耗时不计入段超时，PID/堵转状态清零后从静止继续剩余里程。 */
        if (!pure && elem_no == 3 && !seg3_aligned && done >= SEG3_GRAY_ALIGN_CM) {
            uint32_t t_align = millis();
            uint32_t align_ms;
            seg3_aligned = 1u;
            motor_stop();
            uart_str("  [align] seg3 gray center at mm=");
            uart_int((int32_t)(done * 10.0f));
            uart_str("\r\n");
            if (!grid_center_line()) { motor_stop(); return 0; }   /* x abort */
            align_ms = millis() - t_align;
            t0      += align_ms;
            t_arm   += align_ms;
            t_stall  = millis();
            stall_ref = done;
            stall_n  = 0u;
            e_first  = 1u;
            e_int    = 0.0f;
            last_e   = 0;
            t_lost   = 0u;
            t_junc   = 0u;
            g_last_pid_dir = 0;
            uart_str("  [align] seg3 resume\r\n");
        }

        e = sense_err(&vs, &non);
#if GRID_SNAP_NODE
        /* 格边不再死等里程：每个节点都是十字横线，看到横线就当到节点。
           里程比例误差、打滑都不会累积到下一格。 */
        if (pure && done >= GRID_SNAP_MIN_CM && g_n_hard >= GRID_SNAP_POP) {
            snapped = 1u;
            break;
        }
#endif
        /* 九宫格格边（pure）不在尾段关 PID：格边短，最后 10cm 占比大，
           提前关 PID 会让节点前偏差撞线；普通段保留尾段关 PID。
           环岛激进 PID 段也必须遵守同一个 PID_TAIL_CM：最后 10cm 这里得到
           no_pid=1，随后 pid 被清零，只按里程直行，环岛段不例外。 */
        no_pid = (uint8_t)((in_nopid(elem_no, done) ||
                            (!pure && target_cm - done < PID_TAIL_CM)) ? 1u : 0u);

        if (pure) {
            /* 格边循迹：e==999 = 八路全部丢线；持续 GRID_LOST_MS 后停车
               原地摆头找线（不前进/后退，位置不变），找不到则保持直行。 */
            if (e == 999) {
                if (t_lost == 0u || (uint32_t)(millis() - t_lost) > 500u) {
                    t_lost = millis();
                }
                if (done > 4.0f) {
                    if (t_glost == 0u) t_glost = millis();
                    else if ((uint32_t)(millis() - t_glost) >= GRID_LOST_MS) {
                        t_glost = 0u;
                        motor_stop();
                        if (!grid_recover_line()) {
                            motor_stop();
                            if (g_abort) { return 0; }
                            g_stop_code = 3u;
                            return -1;
                        }
                        odo_drain();
                        t_stall = millis();
                        stall_ref = done;
                    }
                }
                e = 0;
                e_first = 1;
            } else {
                t_glost = 0u;
            }
        } else if (e == 999) {  /* 八路全部丢线 */
            {
                float remain = target_cm - done;
                uint8_t nosc = in_no_scan(elem_no, done);
                uint8_t mid = 0u;
                if (nosc) {
                    /* 盲跑区（no_scan=1）：本来就没有线，不扫线/不刹车/不累计计时，只按里程直走 */
                    e = 0;
                    e_first = 1;
                    t_lost = 0;
                } else {
                    mid = (uint8_t)((done > LEG_EDGE_CM && remain > LEG_EDGE_CM) ? 1 : 0);
                    uint32_t trig = mid ? MID_LOST_MS : LOST_MS;
                    /* 起跑最初 1s：车还没压上线，全蓝是正常的，不扫线也不急刹 */
                    if ((uint32_t)(millis() - t_arm) < LOST_ARM_MS) trig = 0x7FFFFFFFu;

                    if (t_lost == 0) t_lost = millis();

                    if ((uint32_t)(millis() - t_lost) > trig) {
                        if (mid) {
                            /* 元素中段丢线：停车找线（扫不到会后退再扫），
                               首扫方向取上次 PID 修正的反方向 */
                            int8_t af;
                            int8_t first = (int8_t)(-g_last_pid_dir);
                            motor_stop();
                            af = scan_find_line_ex("mid lost", first);
                            if (af == 0) { motor_stop(); return 0; }
                            if (af < 0)  { motor_stop(); return -1; }
                            { float jl, jr; odom_take2(&jl, &jr); }
                            t_lost = 0; t_stall = millis(); stall_ref = done;
                            e_first = 1;
                            e = 0;
                        } else if (done <= LEG_EDGE_CM && !seen_line) {
                            /* 元素前 LEG_EDGE_CM 内且从未见过线：原地找线 */
                            int8_t af;
                            motor_stop();
                            af = scan_find_line("head lost");
                            if (af == 0) { motor_stop(); return 0; }
                            if (af < 0)  { motor_stop(); return -1; }
                            { float jl, jr; odom_take2(&jl, &jr); }
                            t_lost = 0; t_stall = millis(); stall_ref = done;
                            e_first = 1;
                            e = 0;
                        } else {
                            e = 0;      /* 元素首尾：保持直行 */
                            e_first = 1;
                        }
                    } else {
                        e = last_e;     /* 还没到判丢线时间：沿用上一帧误差 */
                    }
                }
                }
        } else {
            t_lost = 0;
            last_e = e;
            seen_line = 1;
        }

        /* 横向宽白（路口/横线）：暂停修正，免得被带偏 */
        if (g_n_hard >= JUNC_POP) t_junc = millis();   /* 灰底不算路口 */
        frozen = (uint8_t)((t_junc && (uint32_t)(millis() - t_junc) < JUNC_HOLD_MS) ? 1 : 0);

        if (e != 999 && !frozen) {
            float de;
            if (e_first) { e_prev = (float)e; e_first = 0; }
            de = (float)e - e_prev;
            e_int += (float)e;
            pid = kp * (float)e + KI * e_int + kd * de;
            if (is_ring) {
                /* 环岛咬线：大偏差时再额外补一脚差速，随后仍受 smx 上限约束 */
                if (e >= RING_BOOST_E)       pid += (float)RING_BOOST;
                else if (e <= -RING_BOOST_E) pid -= (float)RING_BOOST;
            }
            if (pid >  smx) pid =  smx;
            if (pid < -smx) pid = -smx;
            e_prev = (float)e;
        } else {
            e_first = 1;
        }

        if (no_pid) { pid = 0.0f; e_first = 1; }

        last_e = e;

        /* 速度 + 差速 */
        if (sprint) sp = SPEED_LAST;
        else if (pure) sp = grid_edge_speed_for(target_cm - done);   /* 九宫格格边末端缓行 */
        else if (target_cm - done < DECEL_CM) sp = speed_for(target_cm - done, spd);
        else sp = spd;
        sp = speed_cap(elem_no, done, sp);      /* 限速区间表 */

        steer = (int32_t)(pid * STEER_SIGN);
        if (steer > 10)       g_last_pid_dir = 1;
        else if (steer < -10) g_last_pid_dir = -1;
        pr = sp - steer;      /* e>0：线在右 → 右轮慢 → 车往右拐 */
        pl = sp + steer;

        {
            int32_t wm = (wmn > sp) ? sp : wmn;   /* 限速区里别把轮子推回上限之上 */
            if (pr < wm) { pr = wm; pl = 2 * sp - pr; }
            if (pl < wm) { pl = wm; pr = 2 * sp - pl; }
        }
        if (pr > 999) pr = 999;
        if (pl > 999) pl = 999;
        if (pr < 0) pr = 0;
        if (pl < 0) pl = 0;

        motor_set(pr, pl);

        /* 堵转判据：只要任一个车轮的编码器还在动就不算堵。以前只看
           (dl+dr)/2，两轮符号相反时平均恒≈0，明明在跑也会 800ms 后误判
           STALL（"一碰白线就停"就是这个）。真的不动时先补一脚油门，连推
           三次都推不动才停车。 */
        if (done - stall_ref > 0.2f ||
            dl > 0.03f || dl < -0.03f || dr > 0.03f || dr < -0.03f) {
            stall_ref = done;
            t_stall = millis();
        } else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            if (stall_n < 3u) {
                stall_n++;
                motor_set(700, 700);
                delay_ms(160);
                t_stall   = millis();
                stall_ref = done;
            } else {
                motor_stop();
                g_stop_code = 1u;
                uart_str("  ** STALL: encoder not moving **\r\n");
                return -1;
            }
        }
        if ((uint32_t)(millis() - t0) > leg_to) {
            motor_stop();
            g_stop_code = 2u;
            uart_str("  ** TIMEOUT: run took too long **\r\n");
            return -1;
        }

        led_set(1);
        delay_ms(2);
        led_set(0);
    }

#if GRID_SNAP_NODE
    if (snapped) {
        /* 看到节点横线时传感器条已压在线上，支点还在后面：
           补走 GRID_SNAP_EXTRA_CM 再交给 grid_face 原地转。 */
        float ex = 0.0f;
        uint32_t tex = millis();
        while (ex < GRID_SNAP_EXTRA_CM) {
            float xl, xr;
            int32_t esp;
            if (poll_cmd()) { motor_stop(); return 0; }
            if ((uint32_t)(millis() - tex) > 3000u) break;
            odom_take2(&xl, &xr);
            if (xl > -1.0f && xl < 1.0f && xr > -1.0f && xr < 1.0f) {
                if (g_odo_src == 1)      ex += xr;
                else if (g_odo_src == 2) ex += xl;
                else                     ex += (xl + xr) * 0.5f;
            }
            esp = speed_for(GRID_SNAP_EXTRA_CM - ex, SPEED_BASE);
            motor_set(esp, esp);
            delay_ms(2);
        }
        done += ex;
    }
#endif

    motor_stop();
    /* 回退：pure 模式就是九宫格 grid_edge，沿用原 50ms；普通段保留 25ms */
    delay_ms(pure ? GRID_BRAKE_MS : STOP_BRAKE_MS);
    return 1;
}

/* ==================== 十三、九宫格（沿用旧 planner） ====================
 * 模型：4x4 节点阵（0..3 行列），节点之间的边 = 1 格；格 1..9 由节点围成。
 * 状态 = (节点 0..15, 朝向 0N1E2S3W) 共 64 个，代价打包 uint16 = legs*64+turns。
 * 绕格一圈 = 4 条边 + 3 次 90 度（转 3 次回原点，出圈朝向偏 90 度）。
 * 规划三级排序：格边最少 -> 转弯最少 -> 180 度最少。 */

static uint8_t g_row = 3u, g_col = 0u, g_head = 0u;

static uint8_t node_id(uint8_t r, uint8_t c) { return (uint8_t)((r << 2) | c); }

/* 九宫格参数（默认值按现场：入口节点 (3,0)，出口节点 3；目标格按赛道上印的号码 1..9） */
typedef struct {
    uint8_t n;              /* 目标格个数 1..3 */
    uint8_t cells[3];       /* 目标格：赛道上印的号码 1..9（1 挨进格顶点，9 挨出格顶点） */
    uint8_t row, col;       /* 入口节点 */
    uint8_t head;           /* 进格后的朝向 */
    uint8_t exit_node;      /* 出口节点 */
    uint8_t in45;           /* 0=auto 1=右偏 2=左偏 */
    uint8_t out45;
    float   cell_cm;
} GridCfg;

static GridCfg G = { 3u, { 3u, 4u, 9u }, 3u, 0u, 0u, 3u, 0u, 0u, GRID_CELL_CM };

/* 目标格编号 = 赛道上印的号码：
 *      1 2 3
 *      4 5 6
 *      7 8 9
 *   1 紧挨进格顶点，9 紧挨出格顶点，行号沿「进格后第一段行进方向」递增。
 * 落到模型节点（行向南、列向东）：图上格 (pr,pc) 的四个角 = 模型 (2-pc, pr) 起的那格。 */
static uint8_t corner_of(uint8_t cell, uint8_t idx)
{
    uint8_t pr = (uint8_t)((cell - 1u) / 3u);   /* 图上行 0..2 */
    uint8_t pc = (uint8_t)((cell - 1u) % 3u);   /* 图上列 0..2 */
    uint8_t r  = (uint8_t)(2u - pc);            /* 模型行 */
    uint8_t c  = pr;                            /* 模型列 */
    switch (idx) {
    case 0u:  return node_id(r, c);
    case 1u:  return node_id(r, c + 1u);
    case 2u:  return node_id(r + 1u, c + 1u);
    default:  return node_id(r + 1u, c);
    }
}

#define NST 64u
#define STW(l, t) ((uint16_t)(((uint16_t)(l) << 6) | (uint16_t)(t)))
#define STL(w)    ((uint8_t)((w) >> 6))
#define STT(w)    ((uint8_t)((w) & 63u))
#define W_INF     0xFFFFu

/* 顺时针 / 逆时针起圈朝向：TL:E TR:S BR:W BL:N ；TL:S TR:W BR:N BL:E */
static const uint8_t CWH[4]  = { 1u, 2u, 3u, 0u };
static const uint8_t CCWH[4] = { 2u, 3u, 0u, 1u };

static uint8_t  g_ap_ok = 0u;
static uint8_t g_plan_ok = 0u;   /* 1 = 九宫格规划已在开机时算好 */
static uint16_t g_ap[16][NST][4];    /* [目标][出发状态][到达朝向] -> legs*64+turns，8KB */

static uint8_t turn_n(uint8_t a, uint8_t b)
{
    uint8_t d = (uint8_t)((b + 4u - a) & 3u);
    return (d == 0u) ? 0u : 1u;      /* 180 度也只算 1 次 */
}

static int8_t nbr8(uint8_t n, uint8_t d)
{
    uint8_t r = (uint8_t)(n >> 2), c = (uint8_t)(n & 3u);
    if (d == 0u) { return (r > 0u) ? (int8_t)(n - 4u) : (int8_t)-1; }
    if (d == 1u) { return (c < 3u) ? (int8_t)(n + 1u) : (int8_t)-1; }
    if (d == 2u) { return (r < 3u) ? (int8_t)(n + 4u) : (int8_t)-1; }
    return (c > 0u) ? (int8_t)(n - 1u) : (int8_t)-1;
}

/* 到目标的代价表：反向 Bellman-Ford，一次算全 16 个目标 x 4 种到达朝向 */
static void build_ap(void)
{
    uint8_t to, s, he, d, it, ch;
    for (to = 0u; to < 16u; to++) {
        for (s = 0u; s < NST; s++) {
            g_ap[to][s][0] = W_INF; g_ap[to][s][1] = W_INF;
            g_ap[to][s][2] = W_INF; g_ap[to][s][3] = W_INF;
        }
        for (he = 0u; he < 4u; he++) { g_ap[to][to * 4u + he][he] = 0u; }
        for (it = 0u; it < 64u; it++) {
            ch = 0u;
            for (s = 0u; s < NST; s++) {
                uint8_t n = (uint8_t)(s >> 2);
                uint8_t h = (uint8_t)(s & 3u);
                for (he = 0u; he < 4u; he++) {
                    for (d = 0u; d < 4u; d++) {
                        int8_t nx = nbr8(n, d);
                        uint8_t t;
                        uint16_t cand;
                        if (nx < 0) { continue; }
                        t = (uint8_t)((uint8_t)nx * 4u + d);
                        if (g_ap[to][t][he] == W_INF) { continue; }
                        cand = (uint16_t)(g_ap[to][t][he] + STW(1u, turn_n(h, d)));
                        if (cand < g_ap[to][s][he]) { g_ap[to][s][he] = cand; ch = 1u; }
                    }
                }
            }
            if (!ch) { break; }
        }
    }
}

/* 走一条格边：循迹到 cell 厘米（只走 GRID_EDGE_FRAC），丢线保持直行。 */
static uint8_t grid_edge(float cell)
{
    int8_t rv = run_cm(cell * GRID_EDGE_FRAC, 0u, -1);
    if (rv == 0) { g_abort = 1; return 0u; }
    if (rv < 0)  { g_grid_fail = 1u; return 0u; }
    return 1u;
}

/* 找线后的微调：原地小脉冲把线拉到传感器条正中。
 * 九宫格每次转向/出格后都调用；main 里第 1 段和第 19 段的段末转弯复用。
 * 返回 1 = 结束（居中/超时/线丢），0 = 被 x 打断。物理反馈不套镜像。 */
#define GRID_CENTER_TOL       4
#define GRID_CENTER_PWM       190
#define GRID_CENTER_PULSE_MS  8
#define GRID_CENTER_MAX_MS    600u
#define GRID_CENTER_MAX_STEPS 60u
static uint8_t grid_center_line(void)
{
    uint32_t t0 = millis();
    uint8_t k;
    for (k = 0u; k < GRID_CENTER_MAX_STEPS; k++) {
        int16_t vs = 0, non = 0, e;
        int32_t dir;
        if (poll_cmd()) { motor_stop(); return 0u; }
        e = sense_err(&vs, &non);
        (void)vs; (void)non;
        if (e == 999) break;
        if (e <= GRID_CENTER_TOL && e >= -GRID_CENTER_TOL) break;
        if ((uint32_t)(millis() - t0) > GRID_CENTER_MAX_MS) break;
        dir = (e > 0) ? 1 : -1;          /* e>0 线在右 → 物理右转 */
        if (dir > 0) motor_set(-GRID_CENTER_PWM,  GRID_CENTER_PWM);
        else         motor_set( GRID_CENTER_PWM, -GRID_CENTER_PWM);
        delay_ms(GRID_CENTER_PULSE_MS);
        motor_stop();
        delay_ms(4);
    }
    motor_stop();
    delay_ms(20);
    odo_drain();
    g_center_i = 35;
    return 1u;
}

/* 转到 want 朝向（模型空间）；转角经 turn_exec 自动带镜像。
 * 返回 1 = 到位，0 = 失败或被 x 打断（调用方看 g_abort 区分）。 */
static uint8_t grid_face(uint8_t want)
{
    int8_t d = (int8_t)((want + 4u - g_head) % 4u);
    if (d != 0) {
        int8_t s = (d == 3) ? -1 : 1;
        uint8_t n = (d == 2) ? 2u : 1u;
        uint8_t k;
        for (k = 0u; k < n; k++) {
            int8_t rv = turn_exec((float)s * GRID_TURN_DEG);
            if (rv <= 0) {
                if (!g_abort) { g_grid_fail = 1u; }
                return 0u;
            }
        }
        g_head = want;
        if (!scan_find_line_grid("grid turn")) {
            if (!g_abort) { g_grid_fail = 1u; }
            return 0u;
        }
        if (!grid_center_line()) { return 0u; }   /* x abort */
    } else {
        g_head = want;
    }
    return 1u;
}

/* 走到相邻节点 */
static uint8_t node_step(uint8_t next)
{
    uint8_t nr = (uint8_t)(next >> 2);
    uint8_t nc = (uint8_t)(next & 3u);
    uint8_t dir;

    if (nr + 1u == g_row)      { dir = 0u; }   /* 向北 */
    else if (nc == g_col + 1u) { dir = 1u; }   /* 向东 */
    else if (nr == g_row + 1u) { dir = 2u; }   /* 向南 */
    else                       { dir = 3u; }   /* 向西 */

    if (!grid_face(dir)) { return 1u; }
    if (!grid_edge(G.cell_cm)) {
        if (!g_abort) { g_grid_fail = 1u; }   /* keep 'x' distinct from a lost pose */
        return 1u;
    }
    g_row = nr;
    g_col = nc;
    return 0u;
}

/* 沿代价场走到 dst，并以 want 朝向到达 */
static uint8_t goto_state(uint8_t dst, uint8_t want)   /* 1 = really arrived */
{
    uint8_t guard = 0u, ok = 0u;

    while (guard++ < 40u) {
        uint8_t cur = node_id(g_row, g_col);
        uint16_t bestw = W_INF;
        uint8_t bd = 0xFFu, d;
        if (cur == dst && g_head == want) { ok = 1u; break; }
        for (d = 0u; d < 4u; d++) {
            int8_t nx = nbr8(cur, d);
            uint16_t w;
            if (nx < 0) { continue; }
            w = g_ap[dst][(uint8_t)nx * 4u + d][want];
            if (w == W_INF) { continue; }
            w = (uint16_t)(w + STW(1u, turn_n(g_head, d)));
            if (w < bestw) { bestw = w; bd = d; }
        }
        if (bd == 0xFFu) { ok = 0u; break; }
        if (node_step((uint8_t)nbr8(cur, bd)) != 0u) { ok = 0u; break; }
    }
    return ok;                                        /* guard exhausted = pose unknown */
}

/* 从某个角进圈绕一整圈：4 条边 + 3 次同向 90 度，出来朝向偏 90 度 */
static void circle_dir(uint8_t corner_idx, uint8_t cw)
{
    uint8_t st = cw ? CWH[corner_idx & 3u] : CCWH[corner_idx & 3u];
    uint8_t i;
    if (!grid_face(st)) { return; }
    for (i = 0u; i < 4u; i++) {
        if (g_grid_fail || g_abort) { return; }
        if (!grid_edge(G.cell_cm)) { return; }
        if (i < 3u) {
            int8_t rv = turn_exec(cw ? GRID_TURN_DEG : -GRID_TURN_DEG);
            if (rv <= 0) {
                if (!g_abort) { g_grid_fail = 1u; }
                return;
            }
            if (!scan_find_line_grid("grid loop")) {
                if (!g_abort) { g_grid_fail = 1u; }
                return;
            }
            if (!grid_center_line()) { return; }     /* x abort */
        }
    }
    g_head = cw ? (uint8_t)((st + 3u) & 3u) : (uint8_t)((st + 1u) & 3u);
}

/* ---- 规划：全排列 x 每格(4 角 x 2 绕向) x 入口朝向 ---- */

typedef struct { uint8_t corner; uint8_t ci; uint8_t head; uint8_t cw; } LoopStep;

static LoopStep g_ls[3];
static uint8_t  g_lsn;
static uint8_t  g_plan_in45;
static uint8_t  g_plan_out45;
static uint8_t  g_plan_hex;
static uint8_t  g_plan_h0;
static uint16_t g_plan_legs, g_plan_turns, g_plan_t180;
static uint16_t g_rng = 0xACE1u;

static uint16_t rnd16(void)
{
    g_rng = (uint16_t)(g_rng * 1103u + 12345u);
    return g_rng;
}

/* 节点相对九宫格中心的外向对角角度（0=N 90=E 180=S 270=W），非角节点返回 -1 */
static int16_t diag_out(uint8_t node, uint8_t inward)
{
    int16_t dx = (int16_t)((int16_t)(node & 3u) * 2 - 3);
    int16_t dy = (int16_t)((int16_t)(node >> 2) * 2 - 3);
    int16_t ex = inward ? (int16_t)-dx : dx;
    int16_t ey = inward ? (int16_t)-dy : dy;
    if (ex * ex != 9 || ey * ey != 9) { return -1; }
    if (ex > 0 && ey < 0) { return 45; }
    if (ex > 0 && ey > 0) { return 135; }
    if (ex < 0 && ey > 0) { return 225; }
    return 315;
}

/* 角度差 -> 45 度往哪边转：+45 右(1)，-45 左(2) */
static uint8_t side45(int16_t from_deg, int16_t to_deg)
{
    int16_t d = (int16_t)(to_deg - from_deg);
    while (d < 0) { d = (int16_t)(d + 360); }
    while (d >= 360) { d = (int16_t)(d - 360); }
    if (d == 45)  { return 1u; }
    if (d == 315) { return 2u; }
    return 0u;
}

/* 在代价场上干跑一遍（不动电机），数 180 度次数与转弯次数 */
#define SWC_N_SLOT 128u
static uint32_t g_swc_key[SWC_N_SLOT];
static uint16_t g_swc_val[SWC_N_SLOT];
static uint8_t  g_swc_ok[SWC_N_SLOT];

static void sim_walk_raw(uint8_t n0, uint8_t h0, uint8_t dst, uint8_t want,
                         uint8_t *t180, uint8_t *nt)
{
    uint8_t n = n0, h = h0, guard = 0u;
    *t180 = 0u; *nt = 0u;
    while (guard++ < 40u) {
        uint8_t d, bd = 0xFFu;
        uint16_t bw = W_INF;
        if (n == dst && h == want) { break; }
        for (d = 0u; d < 4u; d++) {
            int8_t nx = nbr8(n, d);
            uint16_t w;
            if (nx < 0) { continue; }
            w = g_ap[dst][(uint8_t)nx * 4u + d][want];
            if (w == W_INF) { continue; }
            w = (uint16_t)(w + STW(1u, turn_n(h, d)));
            if (w < bw) { bw = w; bd = d; }
        }
        if (bd == 0xFFu) { break; }
        if (((bd + 4u - h) & 3u) == 2u) { (*t180)++; }
        (*nt)++;
        n = (uint8_t)nbr8(n, bd);
        h = bd;
    }
}

static void sim_walk(uint8_t n0, uint8_t h0, uint8_t dst, uint8_t want,
                     uint8_t *t180, uint8_t *nt)
{
    uint32_t key = ((uint32_t)n0 << 9) | ((uint32_t)h0 << 7) |
                   ((uint32_t)dst << 2) | (uint32_t)(want & 3u);
    uint32_t idx = ((key * 2654435761u) >> 24) & (SWC_N_SLOT - 1u);
    if (g_swc_ok[idx] != 0u && g_swc_key[idx] == key) {
        uint16_t v = g_swc_val[idx];
        *t180 = (uint8_t)(v >> 8); *nt = (uint8_t)(v & 0xFFu);
        return;
    }
    sim_walk_raw(n0, h0, dst, want, t180, nt);
    g_swc_key[idx] = key;
    g_swc_val[idx] = (uint16_t)(((uint16_t)*t180 << 8) | *nt);
    g_swc_ok[idx] = 1u;
}

static const uint8_t PERM[6][3] = {
    { 0u, 1u, 2u }, { 0u, 2u, 1u }, { 1u, 0u, 2u },
    { 1u, 2u, 0u }, { 2u, 0u, 1u }, { 2u, 1u, 0u }
};

static void grid_plan_compute(uint8_t en, uint8_t exn)
{
    uint8_t n = G.n, pi, i;
    uint16_t code;
    uint8_t hi_ok[4], he_ok[4], nhi, nhe, k, j;
    int16_t din, dout;
    uint8_t best_cn[3], best_ci[3], best_hd[3], best_cw[3], best_cell[3];
    uint8_t best_h0 = 0u, best_hex = 0u;
    uint16_t bestL = 0xFFFFu, bestT = 0xFFFFu, best180 = 0xFFFFu;
    uint16_t ties = 0u;
    uint16_t code_max;
    uint32_t t0 = millis();
    (void)t0;                   /* plan timing is printed only when UART debug is on */

    g_lsn = 0u;
    if (n == 0u) { return; }
    if (n > 3u) { n = 3u; }
    code_max = (uint16_t)((n == 3u) ? 512u : ((n == 2u) ? 64u : 8u));

    din  = diag_out(en, 1u);
    dout = diag_out(exn, 0u);

    nhi = 0u; nhe = 0u;
    for (k = 0u; k < 4u; k++) {
        if (din  < 0 || side45(din,  (int16_t)(k * 90)) != 0u) { hi_ok[nhi++] = k; }
        if (dout < 0 || side45((int16_t)(k * 90), dout) != 0u) { he_ok[nhe++] = k; }
    }
    if (nhi == 0u || nhe == 0u) { return; }

    if (!g_ap_ok) { build_ap(); g_ap_ok = 1u; }

    for (pi = 0u; pi < 6u; pi++) {
        uint8_t ok_perm = 1u;
        for (i = 0u; i < n; i++) {
            if (PERM[pi][i] >= n) { ok_perm = 0u; }
            if (i > 0u && PERM[pi][i] == PERM[pi][0]) { ok_perm = 0u; }
            if (n == 3u && i == 2u &&
                (PERM[pi][2] == PERM[pi][0] || PERM[pi][2] == PERM[pi][1])) { ok_perm = 0u; }
        }
        if (ok_perm == 0u) { continue; }

        for (code = 0u; code < code_max; code++) {
            uint8_t cq[3], cwv[3];
            uint8_t hb, k2, ok, bh, cur, h;
            uint16_t L, T, bw, w0, ant, t180;
            uint8_t cell0, corner0, want0;
            for (i = 0u; i < n; i++) {
                uint8_t q = (uint8_t)((code >> (3u * i)) & 7u);
                cq[i] = (uint8_t)(q >> 1);
                cwv[i] = (uint8_t)(q & 1u);
            }

            cell0 = G.cells[PERM[pi][0]];
            if (cell0 < 1u || cell0 > 9u) { continue; }
            corner0 = corner_of(cell0, cq[0]);
            want0 = cwv[0] ? CWH[cq[0]] : CCWH[cq[0]];

            hb = 0xFFu; w0 = W_INF;
            for (k2 = 0u; k2 < nhi; k2++) {
                uint16_t w = g_ap[corner0][(uint8_t)(en * 4u + hi_ok[k2])][want0];
                if (w < w0) { w0 = w; hb = hi_ok[k2]; }
            }
            if (hb == 0xFFu || w0 == W_INF) { continue; }

            L = (uint16_t)(w0 >> 6);
            T = (uint16_t)(w0 & 63u);
            {
                uint8_t c180 = 0u, cnt = 0u;
                sim_walk(en, hb, corner0, want0, &c180, &cnt);
                t180 = c180; ant = cnt;
            }
            L = (uint16_t)(L + 4u);
            T = (uint16_t)(T + 3u);
            h = cwv[0] ? (uint8_t)((want0 + 3u) & 3u) : (uint8_t)((want0 + 1u) & 3u);
            cur = corner0;

            ok = 1u;
            for (i = 1u; i < n && ok != 0u; i++) {
                uint8_t cell = G.cells[PERM[pi][i]];
                uint8_t corner, want, a1 = 0u, n1 = 0u;
                uint16_t ww;
                if (cell < 1u || cell > 9u) { ok = 0u; break; }
                corner = corner_of(cell, cq[i]);
                want = cwv[i] ? CWH[cq[i]] : CCWH[cq[i]];
                ww = g_ap[corner][cur * 4u + h][want];
                if (ww == W_INF) { ok = 0u; break; }
                L = (uint16_t)(L + (ww >> 6));
                T = (uint16_t)(T + (ww & 63u));
                sim_walk(cur, h, corner, want, &a1, &n1);
                t180 = (uint16_t)(t180 + a1);
                L = (uint16_t)(L + 4u);
                T = (uint16_t)(T + 3u);
                h = cwv[i] ? (uint8_t)((want + 3u) & 3u) : (uint8_t)((want + 1u) & 3u);
                cur = corner;
            }
            if (ok == 0u) { continue; }

            bw = W_INF; bh = 0u;
            for (j = 0u; j < nhe; j++) {
                uint16_t w = g_ap[exn][cur * 4u + h][he_ok[j]];
                if (w < bw) { bw = w; bh = he_ok[j]; }
            }
            if (bw == W_INF) { continue; }
            {
                uint8_t a1 = 0u, n1 = 0u;
                sim_walk(cur, h, exn, bh, &a1, &n1);
                t180 = (uint16_t)(t180 + a1);
            }
            L = (uint16_t)(L + (bw >> 6));
            T = (uint16_t)(T + (bw & 63u));
            (void)ant;

            if (L > bestL) { continue; }
            if (L == bestL && T > bestT) { continue; }
            if (L == bestL && T == bestT && t180 > best180) { continue; }

            if (L == bestL && T == bestT && t180 == best180) {
                ties++;
                if ((rnd16() % ties) != 0u) { continue; }
            } else {
                ties = 1u;
            }
            bestL = L; bestT = T; best180 = t180;
            best_h0 = hb; best_hex = bh;
            for (i = 0u; i < n; i++) {
                uint8_t cell = G.cells[PERM[pi][i]];
                best_cell[i] = cell;
                best_cn[i]   = corner_of(cell, cq[i]);
                best_ci[i]   = cq[i];
                best_cw[i]   = cwv[i];
                best_hd[i]   = cwv[i] ? CWH[cq[i]] : CCWH[cq[i]];
            }
        }
    }

    if (ties == 0u) { uart_str("plan: NONE\r\n"); return; }

    g_lsn = n;
    for (i = 0u; i < n; i++) {
        g_ls[i].corner = best_cn[i];
        g_ls[i].ci     = best_ci[i];
        g_ls[i].head   = best_hd[i];
        g_ls[i].cw     = best_cw[i];
    }
    g_plan_h0    = best_h0;
    g_plan_hex   = best_hex;
    g_plan_legs  = bestL;
    g_plan_turns = bestT;
    g_plan_t180  = best180;

    /* 入口 / 出口 45 度左右：由进格朝向、出格朝向反推 */
    g_plan_in45  = (din  >= 0) ? side45(din,  (int16_t)(best_h0 * 90)) : 0u;
    g_plan_out45 = (dout >= 0) ? side45((int16_t)(best_hex * 90), dout) : 0u;

    uart_str("plan: order=");
    for (i = 0u; i < n; i++) { uart_int(best_cell[i]); uart_char(','); }
    uart_str(" legs=");  uart_int(bestL);
    uart_str(" turns="); uart_int(bestT);
    uart_str(" t180=");  uart_int(best180);
    uart_str(" h0=");    uart_int(best_h0);
    uart_str(" in45=");  uart_int(g_plan_in45);
    uart_str(" out45="); uart_int(g_plan_out45);
    uart_str(" ms=");    uart_int((int32_t)(millis() - t0));
    uart_str("\r\n");
}

static void grid_execute(uint8_t out45)
{
    uint8_t i;
    for (i = 0u; i < g_lsn; i++) {
        if (g_grid_fail || g_abort) { return; }
        if (!goto_state(g_ls[i].corner, g_ls[i].head)) {
            if (!g_abort) { g_grid_fail = 1u; }
            return;
        }
        uart_str("  loop corner="); uart_int(g_ls[i].corner);
        uart_str(" head=");  uart_int(g_ls[i].head);
        uart_str(" ci=");    uart_int(g_ls[i].ci);
        uart_str(" cw=");    uart_int(g_ls[i].cw);
        uart_str("\r\n");
        circle_dir(g_ls[i].ci, g_ls[i].cw);          /* 角序号 0..3，不是节点号 */
        if (g_grid_fail || g_abort) { return; }
    }
    if (g_grid_fail || g_abort) { return; }
    if (!goto_state(G.exit_node, g_plan_hex)) {    /* 按规划朝到位，out45 才一致 */
        if (!g_abort) { g_grid_fail = 1u; uart_str("  exit fail\r\n"); }
        return;
    }
    if (out45 != 0u) {
        int8_t rv2 = turn_exec((out45 == 2u) ? -45.0f : 45.0f);
        if (rv2 <= 0) {
            if (!g_abort) { g_grid_fail = 1u; }
            return;
        }
        uart_str("  out45\r\n");
        if (!scan_find_line_grid("grid out45")) {
            if (!g_abort) { g_grid_fail = 1u; }
            return;
        }
        if (!grid_center_line()) { return; }
    }
}

/* 九宫格整段：需要时先偏 45 度进格，依次绕目标格，再按规划朝向出格 */
static int8_t grid_run_core(void)
{
    uint8_t en  = node_id(G.row, G.col);
    uint8_t exn = G.exit_node;

    g_grid_fail = 0u;
    g_row = (uint8_t)(en >> 2);
    g_col = (uint8_t)(en & 3u);
    g_head = G.head;

    uart_str("grid: cell=");
    uart_int((int32_t)(G.cell_cm * 10.0f));
    uart_str("mm entry=");
    uart_int(en);
    uart_str(" exit=");
    uart_int(exn);
    uart_str(" mir=");
    uart_int(g_mirror);
    uart_str("\r\n");

    if (!g_plan_ok || g_lsn == 0u) {
        uint32_t tq = millis();
        (void)tq;               /* elapsed time is only logged over UART */
        grid_plan_compute(en, exn);      /* 开机没算成时的兜底 */
        g_plan_ok = 1u;
        uart_num("grid: plan computed now ms=", (int32_t)(millis() - tq));
        uart_str("\r\n");
    } else {
        uart_str("grid: using boot-time plan (legs=");
        uart_int(g_plan_legs);
        uart_str(" turns=");
        uart_int(g_plan_turns);
        uart_str(" t180=");
        uart_int(g_plan_t180);
        uart_str(" h0=");
        uart_int(g_plan_h0);
        uart_str(" in45=");
        uart_int(g_plan_in45);
        uart_str(" out45=");
        uart_int(g_plan_out45);
        uart_str(")\r\n");
    }
    if (g_lsn == 0u) { uart_str("grid: no plan\r\n"); return -1; }

    uart_str("grid go: legs=");  uart_int(g_plan_legs);
    uart_str(" turns=");         uart_int(g_plan_turns);
    uart_str(" t180=");          uart_int(g_plan_t180);
    uart_str("\r\n");

    {   /* entry geometry self-check (print only): the car must arrive on the diagonal */
        int16_t dg = diag_out(en, 1u);
        (void)dg;               /* diagnostic only printed over UART */
        uart_str("grid: entry diag=");
        uart_int((int32_t)(dg < 0 ? -1 : (dg / 90)));
        uart_str(" (x90deg) plan h0="); uart_int(g_plan_h0);
        uart_str(" in45=");        uart_int(g_plan_in45);
        uart_str(" cfg head=");     uart_int(G.head);
        uart_str("\r\n");
    }

    {
        uint8_t in45  = (G.in45  != 0u) ? G.in45  : g_plan_in45;
        uint8_t out45 = (G.out45 != 0u) ? G.out45 : g_plan_out45;
        int8_t rv;
        if (G.in45 != 0u && G.in45 != g_plan_in45) {
            uart_str("grid: in45 cfg="); uart_int(G.in45);
            uart_str(" plan="); uart_int(g_plan_in45);
            uart_str(" (cfg wins)\r\n");
        }
        if (G.out45 != 0u && G.out45 != g_plan_out45) {
            uart_str("grid: out45 cfg="); uart_int(G.out45);
            uart_str(" plan="); uart_int(g_plan_out45);
            uart_str(" (cfg wins)\r\n");
        }
        if (in45 != 0u) {
            rv = turn_exec((in45 == 2u) ? -45.0f : 45.0f);
            if (rv <= 0) {
                if (g_abort) { uart_str("grid: aborted by x\r\n"); return 0; }
                g_grid_fail = 1u; return -1;
            }
            if (!scan_find_line_grid("grid in45")) {
                if (g_abort) { uart_str("grid: aborted by x\r\n"); return 0; }
                g_grid_fail = 1u; return -1;
            }
            if (!grid_center_line()) { uart_str("grid: aborted by x\r\n"); return 0; }
        }
        g_head = g_plan_h0;
        grid_execute(out45);
    }
    if (g_abort)     { uart_str("grid: aborted by x\r\n"); return 0; }
    if (g_grid_fail) { g_stop_code = 6u; uart_str("grid: FAIL, pose lost -> stop\r\n"); return -1; }

    uart_str("grid: exit node=");
    uart_int(g_row); uart_char(','); uart_int(g_col);
    uart_str(" head="); uart_int(g_head);
    uart_str("\r\n");
    return 1;
}

/* 回退九宫格相关提速：整个九宫格运动期间置位 g_grid_busy，turn_deg 据此
 * 对格内转向沿用原 GRID_BRAKE_MS=50ms。用包装函数覆盖所有提前 return 路径。 */
static int8_t grid_run(void)
{
    int8_t rv;
    g_grid_busy = 1u;
    rv = grid_run_core();
    g_grid_busy = 0u;
    return rv;
}

/* ==================== 十四、环岛 / 三叉 ==================== */

/* 环岛 / 三叉没有独立例程：都是当前里程表里的普通段 + 段末 turn，
 * 跑完后由 main 统一执行转向和找线。 */

/* ==================== 十五、路线执行 ====================
 * 当前里程表（LEGS_NORMAL / LEGS_MIRROR）在文件顶部；一行一段，cm = 直走距离，turn = 段末转角。
 * 特殊段：LEG_GRID 交给 grid_run()（表里 cm 被忽略），LEG_SPRINT 为
 * 冲刺段（全速），LEG_END 只作终点。所有距离都按现场实测微调。 */

#if UART_DEBUG_EN
static const char *leg_name(uint8_t seg)
{
    switch (seg) {
    case LEG_GRID:   return "9-grid planner";
    case LEG_SPRINT: return "sprint straight 707 (west)";
    case LEG_END:    return "FINISH";
    case  4:         return "fork: pivot 120L at right vertex";
    case  5:         return "fork ring: right edge 50 to apex";
    case  6:         return "fork long: left edge to lower-left corner";
    case 14:         return "islands: pivot 150R into the loop";
    case 15:         return "islands s1: 40 then 60L";
    case 16:         return "islands s2: follow line";
    case 17:         return "islands s3: 90 then 72R";
    case 18:         return "islands s4: follow line";
    default:         return "follow line";
    }
}
#endif  /* UART_DEBUG_EN: route names are printed only in the serial logs */

static void elem_print(int seg)
{
    uart_str("[");
    uart_int(seg);
    uart_str("/");
    uart_int(LEG_N);
    uart_str("] ");
    uart_str(leg_name((uint8_t)seg));
    uart_str("  cm=");
    uart_int(active_legs()[seg - 1].cm);
    if (active_legs()[seg - 1].turn) {
        uart_str(" turn=");
        uart_int(active_legs()[seg - 1].turn);
    }
    uart_str("   (odo=");
    uart_int((int32_t)(g_odo_total * 10.0f));
    uart_str("mm)\r\n");
}

/* ==================== 十六、电机自检 ==================== */

static void motor_test(void)
{
    static const char *tag[5] = { "RIGHT +   pwm=300", "LEFT  +   pwm=300",
                                  "RIGHT -   pwm=300", "LEFT  -   pwm=300",
                                  "BOTH  +   pwm=300" };
    (void)tag;                  /* labels only used by the serial report */
    static const int32_t pr[5] = { 300, 0, -300, 0, 300 };
    static const int32_t pl[5] = { 0, 300, 0, -300, 300 };
    int k;
    uart_str("\r\n=== MOTOR TEST (power cycle to exit) ===\r\n");
    for (k = 0; k < 5; k++) {
        float l = 0.0f, r = 0.0f;
        motor_set(pr[k], pl[k]);
        odom_take2(&l, &r);
        delay_ms(1200);
        odom_take2(&l, &r);
        uart_str(tag[k]);
        uart_str("  L mm=");
        uart_int((int32_t)(l * 10.0f));
        uart_str("  R mm=");
        uart_int((int32_t)(r * 10.0f));
        uart_str("\r\n");
        motor_stop();
        delay_ms(300);
    }
    uart_str("=== done: LEFT + should be POSITIVE, LEFT - NEGATIVE ===\r\n");
}

/* 打印当前四个方向开关 */
static void enc_state(void)
{
    uart_str("  state: enc sign L/R=");
    uart_int(g_esl);
    uart_str("/");
    uart_int(g_esr);
    uart_str("  motor inv L/R=");
    uart_int(g_inv_l);
    uart_str("/");
    uart_int(g_inv_r);
    uart_str("\r\n");
}

/* 电机/编码器方向自检：两轮同时 +400 走 0.8s，打印各自编码器读数。
 * 左右同号 = 方向一致；反号 = 有一边编码器（或电机）装反了。 */
static void drive_test(void)
{
    float l = 0.0f, r = 0.0f;
    uart_str("  [d] drive test: BOTH +400 for 800ms\r\n");
    odom_take2(&l, &r);
    motor_set(400, 400);
    delay_ms(800);
    motor_stop();
    odom_take2(&l, &r);
    uart_str("  L mm=");
    uart_int((int32_t)(l * 10.0f));
    uart_str("   R mm=");
    uart_int((int32_t)(r * 10.0f));
    uart_str("   (same sign = ok, opposite = use a/b)\r\n");
    enc_state();
}

/* 单轮/分档测试：pwm 给左右，ms 时长，打印两轮编码器增量 */
static void wheel_test(int32_t prr, int32_t pll, uint16_t ms)
{
    float l = 0.0f, r = 0.0f;
    odom_take2(&l, &r);
    motor_set(prr, pll);
    delay_ms(ms);
    motor_stop();
    odom_take2(&l, &r);
    uart_str("    pwm R/L=");
    uart_int(prr);
    uart_str("/");
    uart_int(pll);
    uart_str("  L mm=");
    uart_int((int32_t)(l * 10.0f));
    uart_str("  R mm=");
    uart_int((int32_t)(r * 10.0f));
    uart_str("\r\n");
}

/* ================= 静态自检（车不动，i 键） =================
 * 一次把「同一套代码为什么每次行为不一样」能查的都打到同一屏：
 *   1) 编译时间戳：两次开机不一样，说明烧进去的不是同一个 bin；
 *   2) 运行配置回显：镜像 / 里程源 / 左右编码器符号 / 电机方向；
 *   3) 编码器静态噪声：电机停转 2s，编码器自己跳数 = 线上有干扰。
 *      右轮是 EXTI 软件四倍频，最怕这个；虚假计数会让同一段距离每次差很多；
 *   4) 上电基准健康度：蓝底太暗（<2500）或太亮（>3900）= 开机时车压在线
 *      或白区上，八路阈值全错 —— 这是「同一套代码循迹行为突变」的头号原因。
 */
static void diag_static(void)
{
    uint8_t i, bad = 0u;
    int32_t nl = 0, nr = 0, jump = 0;
    int32_t amin = 4095, amax = 0;
    uint32_t t0;
    float dl, dr;
    int16_t vs = 0, n0 = 0, e;

    uart_str("\r\n=== STATIC DIAG (car must be still) ===\r\n");
    uart_str("  build: "); uart_str(BUILD_STAMP); uart_str("\r\n");
    uart_str("  cfg: mirror="); uart_int(g_mirror);
    uart_str(" odo="); uart_str(g_odo_src ? "RIGHT only" : "both");
    uart_str(" enc_sign="); uart_int(g_esl); uart_char('/'); uart_int(g_esr);
    uart_str(" motor_inv="); uart_int(g_inv_l); uart_char('/'); uart_int(g_inv_r);
    uart_str("\r\n  base="); uart_int(SPEED_BASE);
    uart_str(" turn_scale L/R x100="); uart_int((int32_t)(TURN_SCALE_LEFT * 100.0f));
    uart_char('/'); uart_int((int32_t)(TURN_SCALE_RIGHT * 100.0f));
    uart_str(" enc_per_cm_x10="); uart_int((int32_t)(ENC_PER_CM * 10.0f));
    uart_str("\r\n");
    uart_str("  gyro: en="); uart_int(GYRO_EN);
    uart_str(" online="); uart_int((int32_t)g_gyro_online);
    uart_str(" ok="); uart_int((int32_t)g_gyro_ok);
    uart_str(" who="); uart_int((int32_t)g_gyro_who);
    uart_str(" sign="); uart_int((int32_t)g_gyro_sign);
    uart_str(" bias_lsb="); uart_int(g_gyro_bias_lsb);
    uart_str(" cal_std_x100="); uart_int((int32_t)(g_gyro_cal_std * 100.0f));
    uart_str(" read_errs="); uart_int((int32_t)g_gyro_read_errs);
    uart_str(" (online=0 or ok=0 -> wheel-odometer turns)\r\n");

    /* 3) 电机不转 2s，编码器必须一个数都不跳 */
    odo_drain();
    t0 = millis();
    while ((uint32_t)(millis() - t0) < 2000u) {
        int32_t a, b;
        delay_ms(100);
        odom_take2(&dl, &dr);
        a = (int32_t)(dl * 10000.0f);      /* 0.01mm */
        b = (int32_t)(dr * 10000.0f);
        nl += a; nr += b;
        if (a < 0) a = -a;
        if (b < 0) b = -b;
        if (a > jump) jump = a;
        if (b > jump) jump = b;
    }
    uart_str("  enc static 2s (0.01mm): L="); uart_int(nl);
    uart_str(" R="); uart_int(nr);
    uart_str(" max/100ms="); uart_int(jump);
    uart_str("\r\n");
    if (nl != 0 || nr != 0) {
        uart_str("  !! encoder counts with motors stopped: wire noise / loose GND / no pull-up\r\n");
    }

    /* 4) 上电蓝底基准 */
    uart_str("  boot blue baseline:");
    for (i = 0; i < SENSOR_N; i++) {
        uart_char(' ');
        uart_int(g_blk[i]);
        if (g_blk[i] < 2500u || g_blk[i] > 3900u) bad++;
        if ((int32_t)g_blk[i] < amin) amin = (int32_t)g_blk[i];
        if ((int32_t)g_blk[i] > amax) amax = (int32_t)g_blk[i];
    }
    uart_str("\r\n  line_v="); uart_int((int32_t)g_line_v);
    uart_str(" ok_mask="); uart_int((int32_t)g_ok_mask);
    uart_str(" spread="); uart_int(amax - amin);
    uart_str("\r\n");
    if (bad) {
        uart_str("  !! baseline out of range: car sat on a line / white at power-on? recal with k\r\n");
    }

    /* 现在这一瞬间的读数：真在蓝底上，e 必须是 999 */
    e = sense_err(&vs, &n0);
    (void)e;                    /* diagnostic only printed over UART */
    uart_str("  now e="); uart_int(e == 999 ? 999 : (int32_t)e);
    uart_str(" n="); uart_int(n0);
    uart_str(" raw:");
    for (i = 0; i < SENSOR_N; i++) { uart_char(' '); uart_int(g_adc[i]); }
    uart_str("\r\n=== DIAG DONE ===\r\n");
}

/* ================= 编码器里程测试模式（上电自动进入） =================
 * 只读编码器、电机全程不动，每 200ms 打一行：
 *   t(0.1s)  dL/dR = 这 200ms 左右轮各走了多少 mm
 *   L/R      = 上电（或上次清零）以来左右轮累计 mm
 *   dLR      = 左右累计差（>0 = 左轮走多了）
 *   c        = 左右轮原始计数值（也就是里程表真正用的数）
 * 用途：
 *   1) 手推 100cm，看两边计数是否一致、推两次差值多少（重复性）；
 *   2) 通电不动，看 c 自己跳不跳（线上干扰会让距离虚长）；
 *   3) 反向推，看符号是否为负。
 * 按键：z = 清零重新计（做重复性测试用），x = 退出，回到正常 READY 菜单。
 */
#if ODO_TEST_BOOT
static void odo_test_mode(void)
{
    uint32_t t0 = millis();
    float cl = 0.0f, cr = 0.0f;        /* 累计 cm */
    int32_t cum_l = 0, cum_r = 0;      /* 累计原始计数 */
    float dl, dr;

    motor_stop();
    odo_drain();
    uart_str("\r\n=== ODO TEST MODE (motors are OFF) ===\r\n");
    uart_str("push the car by hand; z=zero  x=exit to normal menu\r\n");
    uart_str(" t(0.1s)  dL  dR |   L    R   dLR (mm) |   cL     cR (counts)\r\n");

    while (!g_abort) {
        int c;
        int32_t a, b;

        delay_ms(200);
        c = uart_try_get();
        if (c == 'x' || c == 'X') break;
        if (c == 'z' || c == 'Z') {
            cl = 0.0f; cr = 0.0f; cum_l = 0; cum_r = 0;
            odo_drain();
            t0 = millis();
            uart_str("  -- zeroed --\r\n");
            continue;
        }

        odom_take2(&dl, &dr);
        a = (int32_t)(dl * ENC_PER_CM_L + (dl >= 0.0f ? 0.5f : -0.5f));
        b = (int32_t)(dr * ENC_PER_CM_R + (dr >= 0.0f ? 0.5f : -0.5f));
        cl += dl; cr += dr;
        cum_l += a; cum_r += b;

        uart_char(' ');
        uart_int((int32_t)((uint32_t)(millis() - t0) / 100u));
        uart_str("  ");
        uart_int((int32_t)(dl * 10.0f));
        uart_char(' ');
        uart_int((int32_t)(dr * 10.0f));
        uart_str(" | ");
        uart_int((int32_t)(cl * 10.0f));
        uart_char(' ');
        uart_int((int32_t)(cr * 10.0f));
        uart_char(' ');
        uart_int((int32_t)((cl - cr) * 10.0f));
        uart_str(" | ");
        uart_int(cum_l);
        uart_char(' ');
        uart_int(cum_r);
        if (dl > 8.0f || dl < -8.0f || dr > 8.0f || dr < -8.0f) {
            uart_str("   <<< JUMP");      /* 单帧超 80mm：计数器跳变/丢帧 */
        }
        uart_str("\r\n");
    }

    uart_str("=== ODO TEST DONE: L="); uart_int((int32_t)(cl * 10.0f));
    uart_str("mm R="); uart_int((int32_t)(cr * 10.0f));
    uart_str("mm counts="); uart_int(cum_l); uart_char('/'); uart_int(cum_r);
    uart_str(" ===\r\n");
}
#endif /* ODO_TEST_BOOT */

/* ==================== 十六点五、停车原因（LED 闪码） ====================
 * 串口不方便看的时候，看板载 LED 闪几下就知道为什么停的：
 *   1 = 走距离时编码器 800ms 没动     2 = 走距离超时
 *   3 = 转弯/找线时编码器没动        4 = 转弯超时
 *   5 = 丢线后找线 12 轮失败          6 = 九宫格位姿丢失
 *   7 = 收到 'x' 人为中止             8 = 正常跑完
 *   9 = 陀螺末段补转未收敛或读数丢失，位姿不可信（需检查参数/接线）
 * 节奏：短闪 code 次（亮 120ms / 灭 220ms），然后停 1.4s，循环往复。 */
static void halt_blink(uint8_t code)
{
    uint8_t k;
    if (code == 0u) code = 9u;
    while (1) {
        motor_stop();
        for (k = 0u; k < code; k++) {
            led_set(1); delay_ms(120);
            led_set(0); delay_ms(220);
        }
        delay_ms(1400);
    }
}

/* ==================== 十七、主程序 ==================== */

/* 分段调试：开机等待窗口内发 s<段> / o<段> 覆盖顶部的 START_ELEM / ONLY_ELEM */
static int g_start_elem = START_ELEM;
static int g_only_elem  = ONLY_ELEM;

/* 详细路线/通道表：BOOT_VERBOSE=1 时开机打印，否则开机后按 l 打印 */
static void print_route_full(void)
{
    int i;
    int32_t total = 0;

    for (i = 0; i < LEG_N; i++) total += active_legs()[i].cm;
    (void)total;                /* route length is a UART-only report */
    uart_num("slow zones=", SLOW_N - 1);
    uart_str(" (elem from..to pwm)\r\n");
    for (i = 0; i < SLOW_N; i++) {
        if (SLOW_ZONES[i].elem == 0u) continue;
        uart_str("  elem ");  uart_int(SLOW_ZONES[i].elem);
        uart_str(" ");        uart_int((int32_t)(SLOW_ZONES[i].from * 10.0f));
        uart_str("..");       uart_int((int32_t)(SLOW_ZONES[i].to * 10.0f));
        uart_str("mm pwm ");  uart_int((int32_t)SLOW_ZONES[i].speed);
        uart_str("\r\n");
    }
    uart_num("route: legs=", LEG_N);
    uart_num("  table cm=", total);
    uart_str("  (ring/grid/fork by leg number)\r\n");
    for (i = 0; i < LEG_N; i++) {
        uart_str("  ");
        uart_int(i + 1);
        uart_str(". ");
        uart_str(leg_name((uint8_t)(i + 1)));
        uart_str("  cm=");
        uart_int(active_legs()[i].cm);
        uart_str(" turn=");
        uart_int(active_legs()[i].turn);
        uart_str("\r\n");
    }

    {
        int16_t vs0 = 0, n0 = 0;
        int16_t e0;
        uint8_t k2;
        e0 = sense_err(&vs0, &n0);        /* 内部做过 adc_scan，g_adc 是最新的 */
        (void)e0;                         /* e0 only feeds the serial report */
        uart_num("e=", (e0 == 999 ? 999 : (int32_t)e0));
        uart_num("  n=", n0);
        uart_str("   (e=999 means no line under sensors)\r\n");
        uart_str("adc ch0..ch7:");
        for (k2 = 0; k2 < SENSOR_N; k2++) { uart_char(' '); uart_int(g_adc[k2]); }
        uart_str("\r\nwhite 0..1000:");
        for (k2 = 0; k2 < SENSOR_N; k2++) { uart_char(' '); uart_int(whiteness(k2)); }
        uart_str("\r\n");
    }

    uart_str("keys: g=go z=enc-sign a/b=enc sign d=drive i=diag e/f=inv k=cal c=watch t=test m=mirror y=turn u=gyro-monitor l=log xx=abort\r\n");
    uart_num("turn mode: roll=", TURN_ROLL);
    uart_str("  (0 = stop and pivot, 1 = roll through)   trim=");
    uart_int(TURN_TRIM_NEXT);
    uart_str("\r\n");
    uart_str("LOG(cm/deg):");
    for (i = 0; i < LEG_N; i++) {
        uart_char(' ');
        uart_int(active_legs()[i].cm);
        uart_char('/');
        uart_int(active_legs()[i].turn);
    }
    uart_str("\r\n");
    uart_str("BOOT  UART 9600 8N1 (PA9 TX / PA10 RX)\r\n");
}

int main(void)
{
    int8_t rc = 1;
    int i_start, i_end, i;
#if UART_DEBUG_EN
    uint32_t t_start;
    uint32_t t_run_s = 0u;       /* 提速 1：实际跑车秒数，在补发日志之前冻结 */
    uint32_t t_boot;
#endif

    sys_tick_init();
#if UART_DEBUG_EN
    t_boot = millis();
#endif
    uart_init();
    led_init();
    motor_gpio_dir();
    cyc_init();          /* DWT 周期计数器，ADC 定长等待用 */
    pwm_init();
    enc_init();
    adc_init();
    cal_default();       /* 没标定时先按 蓝底 4095 / 白线 175 跑 */
    motor_stop();

    /* Fast boot: no power-on blink (saves 100ms); BUILD stamp is in the log. */
    boot_tx_begin();     /* 启动日志异步排队，不阻塞标定/规划 */
    boot_blue_start();   /* 灰度基准采样与陀螺静止标定共用同一个时间窗 */
    gyro_init();         /* MPU6050 自检 + 静止标定零偏；失败自动回退轮式，不阻塞跑车 */
    boot_blue_finish();  /* 若陀螺提前返回，补足剩余的灰度采样时间 */
    /* 九宫格规划只依赖编译期常量（入口/出口/目标格/格边长），开机就先算好，
       进格时直接执行，省掉现场那几十毫秒。计算期间串口静音，之后只打一行。 */
    {
        uint32_t tp = millis();
        (void)tp;               /* planner elapsed time only logged over UART */
        g_mute = 1u;
        build_ap();
        g_ap_ok = 1u;
        grid_plan_compute((uint8_t)node_id((uint8_t)G.row, (uint8_t)G.col), G.exit_node);
        g_plan_ok = 1u;
        g_mute = 0u;
        if (g_lsn == 0u) {
            uart_str("!! grid plan FAILED at boot (check Entry/Exit/cells)\r\n");
        } else {
            uart_str("grid plan ready: legs="); uart_int(g_plan_legs);
            uart_str(" turns=");                uart_int(g_plan_turns);
            uart_str(" t180=");                 uart_int(g_plan_t180);
            uart_str(" h0=");                   uart_int(g_plan_h0);
            uart_str(" in45=");                 uart_int(g_plan_in45);
            uart_str(" out45=");                uart_int(g_plan_out45);
            uart_str(" ms=");                   uart_int((int32_t)(millis() - tp));
            uart_str("\r\n");
        }
    }

#if ODO_TEST_BOOT
    g_boot_tx_on = 0u;
    boot_tx_flush();
    odo_test_mode();     /* 上电先进编码器里程测试，发 x 退出后继续正常流程 */
    boot_tx_begin();
#endif

    uart_str("\r\n\r\n");
    uart_str("=== analog2_route v2.0.0  gray only + odometer + grid planner ===\r\n");
    uart_str("mirror=");
    uart_int(g_mirror);
    uart_str("  (1 = all turns L/R flipped)\r\n");
    uart_num("speed base=", SPEED_BASE);
    uart_num("  min=", SPEED_MIN);
    uart_num("  decel(cm x10)=", (int32_t)(DECEL_CM * 10.0f));
    uart_str("\r\n");
    uart_str("ring aggressive PID: disabled (no ring segments); legacy kp_x10=");
    uart_int((int32_t)(RING_KP * 10.0f));
    uart_str(" kd_x10=");      uart_int((int32_t)(RING_KD * 10.0f));
    uart_str(" steer_max=");   uart_int(RING_STEER_MAX);
    uart_str(" wheel_min=");   uart_int(RING_WHEEL_MIN);
    uart_str(" boost=");       uart_int(RING_BOOST);
    uart_str(" speed=");       uart_int(RING_SPEED);
    uart_str(" tail_no_pid(cm)="); uart_int((int32_t)PID_TAIL_CM);
    uart_str("\r\n");
    uart_str("turn scale L/R x100="); uart_int((int32_t)(TURN_SCALE_LEFT * 100.0f));
    uart_char('/'); uart_int((int32_t)(TURN_SCALE_RIGHT * 100.0f));
    uart_str("  need90(mm L/R)=");
    uart_int((int32_t)(3.14159265f * WHEEL_BASE_CM * 90.0f / 360.0f * TURN_SCALE_LEFT * 10.0f));
    uart_char('/');
    uart_int((int32_t)(3.14159265f * WHEEL_BASE_CM * 90.0f / 360.0f * TURN_SCALE_RIGHT * 10.0f));
    uart_str("  (TURN_ROLL=");
    uart_int(TURN_ROLL);
    uart_str(")\r\n");
    uart_str("gyro: en="); uart_int(GYRO_EN);
    uart_str(" online="); uart_int((int32_t)g_gyro_online);
    uart_str(" ok="); uart_int((int32_t)g_gyro_ok);
    uart_str(" who="); uart_int((int32_t)g_gyro_who);
    uart_str(" sign="); uart_int((int32_t)g_gyro_sign);
    uart_str(" bias="); uart_int(g_gyro_bias_lsb);
    uart_str(" cal_std_x100="); uart_int((int32_t)(g_gyro_cal_std * 100.0f));
    uart_str("  (u=gyro monitor / recal; fallback=wheel)\r\n");
    uart_num("  scan_after_turn=", SCAN_AFTER_TURN);
    uart_str("/100  wheelbase(cm x10)=");
    uart_int((int32_t)(WHEEL_BASE_CM * 10.0f));
    uart_str("  enc/cm=");
    uart_int((int32_t)ENC_PER_CM);
    uart_str("\r\n");
    uart_num("grid: cell(cm x10)=", (int32_t)(G.cell_cm * 10.0f));
    uart_str(" entry=");
    uart_int(G.row); uart_char(','); uart_int(G.col);
    uart_str(" head=");
    uart_int(G.head);
    uart_str(" exit=");
    uart_int(G.exit_node);
    uart_str(" cells=");
    for (i = 0; i < (int)G.n; i++) { uart_int(G.cells[i]); uart_char(' '); }
    uart_str("\r\n");

    {   int32_t tc = 0;
        for (i = 0; i < LEG_N; i++) tc += active_legs()[i].cm;
        (void)tc;               /* boot banner statistic only */
        uart_num("route legs=", LEG_N);
        uart_num("  cm=", tc);
        uart_str("\r\n");
    }
    if (BOOT_VERBOSE) print_route_full();
    uart_str("BUILD "); uart_str(BUILD_STAMP); uart_str("\r\n");
    /* Keep g_boot_tx_on=1: banner, READY help and GO are all queued; UART TX runs
       in the background during calibration polls and the run. The countdown
       starts right now, not after serial output finishes. */

#if GYRO_MONITOR_BOOT && UART_DEBUG_EN
    g_boot_tx_on = 0u;
    boot_tx_flush();
    /* 上电完成蓝底基准、陀螺零偏标定并打印横幅后，自动进入陀螺监视模式。
       监视期间电机强制停转；发 x 退出后重新开始 READY 菜单倒计时。
       正常跑车/比赛时把 GYRO_MONITOR_BOOT 改成 0 即可跳过。 */
    uart_str("\r\n[AUTO] entering GYRO MONITOR at power-on; keep car still, x exits to READY\r\n");
    motor_stop();
    gyro_monitor();
    uart_str("  back to READY\r\n");
#endif

    /* 标定/规划完即检查 AUTO_START_MS（默认 0 = 立即开跑）。标定期间收到任意
       字节会锁存 g_boot_hold；READY 菜单期间收到键也会取消自动起跑，按 g 开跑。 */
    {
        uint32_t t0 = millis();
        int num = 0, has_num = 0;
        char mode = 0;
        uint32_t x_t = 0;
        uint8_t  x_cnt = 0;
        uint8_t  go = 0, hold = g_boot_hold, hold_once = 0;
#if UART_DEBUG_EN
        if (g_boot_hold) {
            /* 早到按键选择了交互菜单：只在这里等积压日志发完，恢复原来的阻塞式诊断输出 */
            g_boot_tx_on = 0u;
            boot_tx_flush();
        }
#endif
        uart_str(g_odo_src ? "odo: RIGHT wheel only (n = toggle)\r\n"
                              : "odo: both wheels (n = toggle)\r\n");
        uart_str("boot: s<seg>=start at, o<seg>=only that seg, g=go, l=list\r\n");
        uart_str("boot: start elem=");
        uart_int(g_start_elem);
        uart_str(g_only_elem ? " (only this seg)\r\n" : " (to the end)\r\n");
        uart_str("boot: waiting "); uart_int((int32_t)AUTO_START_MS);
        uart_str("ms for any key (any key cancels auto start)\r\n");

        while (!g_abort && !go) {
            int c = uart_try_get();
            if (c >= 0) {
#if UART_DEBUG_EN
                if (g_boot_tx_on) {
                    /* 仅交互菜单走这里：排空启动文本后恢复实时阻塞输出，
                       sensor_watch / gyro_monitor 等诊断不再受队列容量限制。 */
                    g_boot_tx_on = 0u;
                    boot_tx_flush();
                }
#endif
                if (c >= '0' && c <= '9') {
                    num = num * 10 + (c - '0');
                    if (num > 99) num = 99;
                    has_num = 1;
                } else if (c == 's' || c == 'S') {
                    mode = 's';
                } else if (c == 'o' || c == 'O') {
                    mode = 'o';
                } else if (c == 'l' || c == 'L') {
                    print_route_full();
                } else if (c == 'k' || c == 'K') {
                    motor_stop(); cal_do();
                    uart_str("  back to READY\r\n");
                } else if (c == 't' || c == 'T') {
                    motor_stop(); motor_test();
                    uart_str("  back to READY\r\n");
                } else if (c == 'c' || c == 'C') {
                    motor_stop(); sensor_watch();
                    uart_str("  back to READY\r\n");
                } else if (c == 'm' || c == 'M') {
                    g_mirror = (uint8_t)(g_mirror ? 0u : 1u);
                    uart_num("mirror -> ", g_mirror);
                    uart_str("\r\n");
                } else if (c == 'x' || c == 'X') {
                    uint32_t now = millis();
                    if (x_cnt && (uint32_t)(now - x_t) < 600u) g_abort = 1;
                    else { x_cnt = 1u; x_t = now; }
                } else if (c == 'n' || c == 'N') {
                    g_odo_src = (uint8_t)(g_odo_src ? 0u : 1u);
                    uart_str(g_odo_src ? "  odo source -> RIGHT wheel only\r\n" : "  odo source -> both wheels\r\n");
                } else if (c == 'y' || c == 'Y') {
                    int k;
                    motor_stop();
                    uart_str("  [y] TURN TEST 4 x 90deg (right). Mark the car first!\r\n");
                    for (k = 0; k < 4; k++) {
                        uart_num("  test ", k + 1);
                        uart_str("/4\r\n");
                        turn_deg(90.0f);
                        delay_ms(800);
                    }
                    uart_str("  back to READY\r\n");
                } else if (c == 'u' || c == 'U') {
                    motor_stop(); gyro_monitor();
                    uart_str("  back to READY\r\n");
                } else if (c == 'q' || c == 'Q') {
                    motor_stop();
                    uart_str("  [q] LEFT wheel only +400 for 700ms\r\n");
                    wheel_test(0, 400, 700);
                    uart_str("  back to READY\r\n");
                } else if (c == 'r' || c == 'R') {
                    motor_stop();
                    uart_str("  [r] RIGHT wheel only +400 for 700ms\r\n");
                    wheel_test(400, 0, 700);
                    uart_str("  back to READY\r\n");
                } else if (c == 'w' || c == 'W') {
                    motor_stop();
                    uart_str("  [w] BOTH wheels, 300 / 520 / 700 pwm, 600ms each\r\n");
                    wheel_test(300, 300, 600);
                    delay_ms(250);
                    wheel_test(520, 520, 600);
                    delay_ms(250);
                    wheel_test(700, 700, 600);
                    uart_str("  back to READY\r\n");
                } else if (c == 'd' || c == 'D') {
                    motor_stop(); drive_test();
                    uart_str("  back to READY\r\n");
                } else if (c == 'i' || c == 'I') {
                    motor_stop(); diag_static();
                    uart_str("  back to READY\r\n");
                } else if (c == 'a' || c == 'A') {
                    g_esl = (int8_t)(-g_esl); enc_state();
                    uart_str("  back to READY\r\n");
                } else if (c == 'b' || c == 'B') {
                    g_esr = (int8_t)(-g_esr); enc_state();
                    uart_str("  back to READY\r\n");
                } else if (c == 'e' || c == 'E') {
                    g_inv_l = (uint8_t)(g_inv_l ? 0u : 1u); enc_state();
                    uart_str("  back to READY\r\n");
                } else if (c == 'f' || c == 'F') {
                    g_inv_r = (uint8_t)(g_inv_r ? 0u : 1u); enc_state();
                    uart_str("  back to READY\r\n");
                } else if (c == 'z' || c == 'Z') {
                    float qa, qb;
                    motor_stop();
                    uart_str("  [z] sign check: both wheels +700 for 250ms (raise the car!)\r\n");
                    odo_drain();
                    motor_set(700, 700);
                    delay_ms(250);
                    motor_stop();
                    odom_take2(&qa, &qb);
                    uart_num("  raw L(mm)=", (int32_t)(qa * 10.0f));
                    uart_num(" R(mm)=", (int32_t)(qb * 10.0f));
                    uart_str("\r\n");
                    if (qa < 0.0f) { g_esl = (int8_t)(-g_esl); uart_str("  LEFT  sign flipped\r\n"); }
                    if (qb < 0.0f) { g_esr = (int8_t)(-g_esr); uart_str("  RIGHT sign flipped\r\n"); }
                    enc_state();
                    uart_str("  back to READY\r\n");
                } else if (c == 'g' || c == 'G') {
                    go = 1;
                }
                hold = 1;                   /* any key cancels the auto start */
            }
            if (g_abort || go) break;
            if (!hold && (uint32_t)(millis() - t0) >= AUTO_START_MS) break;
            if (hold && !hold_once) {
                hold_once = 1;
                uart_str("auto start cancelled, press g to run\r\n");
            }
            led_set(((millis() / 100u) & 1u) ? 0 : 1);
            delay_ms(5);
        }
        if (has_num) {
            if (num >= 1 && num <= LEG_N) {
                g_start_elem = num;
                g_only_elem  = (mode == 'o') ? 1 : 0;
            } else {
                uart_str("!! elem number out of range, keep start=1\r\n");
            }
        }
        led_set(0);
    }

    if (g_abort) {
        motor_stop();
        uart_str("aborted before start\r\n");
        while (1) { motor_stop(); delay_ms(500); }
    }

    uart_num("mirror=", g_mirror);
    uart_num("  start elem=", g_start_elem);
    if (g_only_elem) uart_str("  (this elem only)\r\n");
    else             uart_str("  (to the end)\r\n");
    uart_str("--- GO --- boot_ms=");
    uart_int((int32_t)(millis() - t_boot));
    uart_str("\r\n");
    runlog_begin();              /* compact pending boot TX; runtime log goes to RAM */
    /* Fast boot: no pre-run settle wait; run_cm starts the launch kick at once. */

    g_odo_total = 0.0f;
#if UART_DEBUG_EN
    t_start = millis();
#endif

    i_start = g_start_elem - 1;
    if (i_start < 0) i_start = 0;
    if (i_start > LEG_N - 1) i_start = LEG_N - 1;
    i_end = g_only_elem ? (i_start + 1) : LEG_N;

    for (i = i_start; i < i_end && rc > 0; i++) {
        const Leg *lg = &active_legs()[i];
        uint8_t seg = (uint8_t)(i + 1);
        float odo0 = odo_total_cm();
        float walked;

        /* 提速 1：纯占位空段（cm=0 且 turn=0，且不是九宫格/终点）直接跳过：
         * 不执行 run_cm(0)、不打印、不付段尾/段间等待。第 2、17 段即此类。 */
        if (lg->cm == 0u && lg->turn == 0 && seg != LEG_GRID && seg != LEG_END) continue;

        elem_print(seg);
        odo_drain();          /* 上一动作残留不计入本段 */

        if (seg == LEG_GRID) {
            rc = grid_run();                        /* 九宫格：planner 自己走完 */
        } else if (seg == LEG_END) {
            rc = 1;
        } else {
            rc = run_cm((float)lg->cm, (uint8_t)(seg == LEG_SPRINT ? 1u : 0u), seg);
        }

        if (rc > 0 && lg->turn != 0) {
            rc = turn_exec((float)lg->turn);
            /* 每次段末转向后先重新找线（线就在车头下时立即返回）。
             * 仅第 1 段和第 19 段的转弯额外套用九宫格的 grid_center_line()：
             * 原地小脉冲把线拉到传感器条正中；其余段保持原行为。 */
            if (rc > 0 && SCAN_AFTER_TURN) rc = scan_find_line("after turn");
            if (rc > 0 && SCAN_AFTER_TURN && (seg == 1u || seg == 19u)) {
                if (!grid_center_line()) { rc = 0; }   /* x 打断 */
            }
        }

        walked = odo_total_cm() - odo0;
        (void)walked;           /* per-element report is a no-op with UART off */
        uart_str("  ");
        uart_str(rc > 0 ? "ok" : (rc == 0 ? "ABORT" : "FAIL"));
        uart_str(", walked=");
        uart_int((int32_t)(walked * 10.0f));
        uart_str("mm, total=");
        uart_int((int32_t)(odo_total_cm() * 10.0f));
        uart_str("mm, t=");
        uart_int((int32_t)((millis() - t_start) / 1000u));
        uart_str("s\r\n");

        if (rc <= 0) break;
        if (seg == LEG_END) break;
        delay_ms(LEG_SETTLE_MS);
    }

    motor_stop();
#if UART_DEBUG_EN
    t_run_s = (millis() - t_start) / 1000u;   /* 提速 1：停车即冻结成绩，不含赛后补发日志时间 */
#endif
    runlog_dump();                            /* 把运行期缓冲的日志一次性补发，诊断不丢 */

    uart_str("\r\nSTOP code=");
    uart_int(rc > 0 ? 8 : (rc == 0 ? 7 : (int32_t)(g_stop_code ? g_stop_code : 9)));
    uart_str(" (1 stall-run 2 timeout-run 3 stall-turn 4 timeout-turn 5 align 6 grid 7 abort 8 done)\r\n");
    if (rc > 0)       uart_str("\r\n=== TRACK FINISHED ===\r\n");
    else if (rc == 0) uart_str("\r\n=== ABORTED by 'x' ===\r\n");
    else              uart_str("\r\n=== STOPPED (stall/timeout/grid fail) ===\r\n");

    uart_num("total=", (int32_t)odo_total_cm());
    uart_str("cm, time=");
    uart_int((int32_t)t_run_s);
    uart_str("s\r\n");
    uart_str("=== halted, power cycle to run again ===\r\n");

    if (rc > 0)       halt_blink(8u);    /* 正常跑完 */
    else if (rc == 0) halt_blink(7u);    /* 人为中止 */
    else              halt_blink(g_stop_code ? g_stop_code : 9u);
}
