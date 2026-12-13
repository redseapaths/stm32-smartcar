/* ============================================================
 *  analog2_route.c - 决赛纯灰度版：里程表 + 九宫格规划器 + 镜像接口
 *
 *  设计（2026-12-12 用户指令，基于 analog_route.c 重构）：
 *    1. 放弃旧决赛工程（D:\work\finals，CMake + 视觉），全部改用 Keil 工程
 *    2. 视觉放弃，只用八路灰度（CD4051 八选一 + ADC1_IN3 模拟量）
 *    3. 里程表按新赛道重写：起点框 -> 三叉(3选1) -> 允许离道区 -> 九宫格
 *       -> 双线并行+虚线 -> 环岛 x2 -> 冲刺直道 -> 终点
 *    4. 九宫格沿用旧 planner（4x4 节点 / 状态空间代价表 / 绕圈只转 3 次）
 *    5. 镜像接口：MIRROR_DEFAULT=1 时，里程表里所有转向左右翻转
 *    6. 基础速度 520
 *
 *  硬件（2026-12-12 决赛扩展板 JiaYou 接线，旧 analog_route.c 的引脚全部作废）：
 *    PA6  TIM3_CH1 PWM 右轮      PA7  TIM3_CH2 PWM 左轮
 *    PB6/PB5  左轮 AIN1/AIN2     PB7/PB8  右轮 BIN1/BIN2
 *    PA15/PB3 左编码器（TIM2 部分重映射，编码器模式 3，硬件四倍频）
 *    PB0/PB1  右编码器（EXTI0/EXTI1 双边沿，软件四倍频）
 *    PA4/PA5/PA8  CD4051 地址 AD0/AD1/AD2    PA3 = ADC1_IN3（灰度 OUT）
 *    PA9/PA10  USART1 8N1（波特率见 UART_BAUD）   PC13 LED（低电平亮）
 *    PA0 在这块板上硬连 3.3V，绝不能当输入或输出用
 *    PA13/PA14 只留 SWD（上电就关 JTAG，因为 PA15/PB3 是 JTDI/JTDO）
 *    TB6612 的 STBY 硬接 5V：急停只能 PWM=0 + 四个方向脚全低
 *
 *  串口命令：
 *    g    立刻开始
 *    c    观察模式（只看八路 ADC、白度与偏差）
 *    k    标定（3 秒内把车横着扫过白线）
 *    t    电机自检
 *    m    切换镜像（左/右赛道），上电倒计时内按
 *    x    急停（600ms 内连按两次，防噪声）
 *    p    暂停 / 继续
 *    s12  从第 12 个元素开始跑
 *    o12  只跑第 12 个元素
 *
 *  转向符号：+ 右转（顺时针），- 左转（逆时针）。
 *  里程表里写的角度都是"左赛道"的值；镜像只在 turn_exec() 一处翻号，
 *  其余代码（含九宫格 planner 的 90/45 度）不用改。
 * ============================================================ */

#include "stm32f10x.h"
#include <math.h>

static void delay_ms(uint32_t ms);
static void motor_set(int32_t right, int32_t left);
static void motor_stop(void);
static void odom_take2(float *lcm, float *rcm);

/* ==================== 一、可调参数 ==================== */

/* ---------- 镜像接口 ---------- */
/* 0 = 左赛道（默认），1 = 右赛道（所有转向左右翻转）。
 * 上电 1 秒倒计时内按 m 可临时切换，LED 双闪表示镜像打开。 */
#define MIRROR_DEFAULT   0

/* ---------- 底盘标定 ---------- */
#define ENC_PER_CM       1881.3f   /* 计数/厘米：2026-12-12 v28 实车标定（决赛扩展板，推车 100cm 反算） */
#define WHEEL_BASE_CM    12.8f    /* 左右轮中心距 */
#define TURN_SCALE       1.00f     /* 转角修正：v28 用纯几何 WHEEL_BASE*0.0174533/deg（PIVOT_GAIN 100），不再乘经验系数 */
#define RIGHT_INVERT     0        /* v28：决赛板右轮方向不取反 */
#define LEFT_INVERT      0        /* v28：决赛板左轮方向不取反 */
#define ENC_RIGHT_SIGN   (-1)   /* v28：enc_right_cm = -raw/ENC_PER_CM */

#define ENC_LEFT_SIGN    (-1)   /* v28：enc_left_cm = -raw/ENC_PER_CM（两个轮子都是负号） */

/* ---------- 速度（基础速度 520） ---------- */
#define SPEED_BASE       520       /* 直行基准 PWM */
#define SPEED_TURN       520       /* 原地转 */
#define SPEED_MIN        260       /* 快到位降速 */
#define WHEEL_MIN        150       /* 内侧轮最低速，别停死被拖（v28 直行 wmn=150） */
#define DECEL_CM         10.0f     /* 剩这么多厘米开始减速 */
#define SPEED_LAST       999       /* 冲刺段 PWM */

/* ---------- 不停车转弯（原固件方案，TURN_ROLL=1 才启用）----------
 * 到拐点不刹车，外轮快、内轮慢，一边走一边画弧，弧走完正好转够角度。
 * 代价：转弯中车在前进，所以要 TURN_ROLL_ADV 提前开转，走过的距离从下一元素里扣（g_trim_cm）。 */
#define TURN_ROLL        0         /* 0 = 停车原地转（v1.4.2 实车结论） 1 = 不停车边走边转 */
#define TURN_ROLL_R      11.9f     /* 弧线半径：v28 HALF 档内轮=外轮*3/10，反算 R=11.9cm（2026-12-08 实测） */
#define TURN_ROLL_PWM    358       /* 中心线速度：v28 外轮 550 / 内轮 165 反算（R=11.9 时 550/1.538） */
#define TURN_ROLL_ADV    10.0f     /* 提前量 cm */
#define TURN_SCALE_ROLL  1.00f     /* 弧线转弯的角度修正 */
#define TURN_TRIM_NEXT   1         /* 1 = 把转弯中已前进的距离从下一元素里扣掉 */

/* 转弯时已经走出去的“沿新方向”距离，由 turn_roll 填，下一元素开头消耗 */
static float g_trim_cm = 0.0f;

/* ---------- 循迹 PID ---------- */
/* e 用白度加权算，范围约 -35..+35（偏一路约 5，偏到边上 35） */
#define KP               5.5f
#define KI               0.0f
#define KD               7.0f
#define STEER_MAX        400
#define STEER_SIGN       (+1)

/* 环岛 / 三角形：沿用之前的环岛代码——不拆段、不靠里程拐弯，
 * 用一套激进的 PID 咬住白线走完固定长度（长度写 LEGS[] 里那一段的 cm）。 */
#define RING_KP          14.0f
#define RING_KD          16.0f
#define RING_STEER_MAX   620
#define RING_WHEEL_MIN   60
#define RING_BOOST       140
#define RING_SPEED       280

/* ---------- 八路灰度：CD4051 八选一 + ADC1_IN3 ---------- */
#define SENSOR_N         8
#define SENSOR_REVERSE   0         /* 1 = X1 装在车身右侧，误差翻号 */
#define MUX_AD0_PIN      4         /* PA4 = 4051 地址 AD0 */
#define MUX_AD1_PIN      5         /* PA5 = 4051 地址 AD1 */
#define MUX_AD2_PIN      8         /* PA8 = 4051 地址 AD2 */
#define ADC_CH           3         /* PA3 = ADC1_IN3（灰度 OUT） */
#define CAL_MIN_SPAN     300       /* 白线-蓝底 至少差这么多 ADC，否则这路算废 */
#define LINE_V           300       /* 白度 >= 300 才认为这一路压在线上 */
#define SCAN_ANY_V       120       /* 找线用更灵敏的门槛 */

/* ---------- 串口 ---------- */
/* 115200 = USB-TTL 直连（默认）；换决赛那块 9600 蓝牙就把它改成 9600u。
 * BRR 按 72MHz 自动算，不用再手填 0x271。 */
#define UART_BAUD        115200u
/* BRR = (fck/baud) 的 12.4 定点值（= USARTDIV*16）：115200 -> 625 = 0x271
 * 原来写 (72000000+8*baud)/(16*baud) 会丢掉小数位，只剩 39 = 0x27。 */
#define UART_BRR         ((uint16_t)((72000000u + (UART_BAUD >> 1)) / UART_BAUD))

/* ---------- 丢线 / 路口 ---------- */
#define LOST_MS          300u      /* 宽限丢线多久开始处理 */
#define JUNC_POP         7         /* 大于等于这么多路同时压线 = 横线/路口 */
#define JUNC_HOLD_MS     200u      /* 路口冻结 PID 的时长 */
#define LEG_EDGE_CM      20.0f     /* 元素首尾 20cm 内丢线不扫线 */
#define MID_LOST_MS      200u      /* 元素中段丢线多久算真丢 */

/* ---------- 转弯 ---------- */
#define TURN_TIMEOUT_MS  15000u
#define STALL_MS         800u
#define LEG_SETTLE_MS    50u
#define STOP_BRAKE_MS    50u
#define REPORT_MS        1000u
#define AUTO_START_MS    1000u

/* ---------- 找线 ---------- */
#define SCAN_DEG          30.0f
#define SCAN_BACK_TURN_DEG 90.0f
#define SCAN_PWM          300
#define SCAN_BACK_CM       5.0f
#define SCAN_BACK_PWM     300
#define SCAN_MAX_ROUNDS   12
#define SCAN_ROT_MS       4000u

/* ---------- 三叉（三角形岛，边长 50，夹角 60，入口偏 30） ---------- */
#define FORK_DEG          30       /* 选左右分支时转的角度（直行 = 不转） */

/* ---------- 三角形（正三角形岛，边长 50cm） ----------
 * 环岛长度 = LEGS[] 里 LEG_RING1 / LEG_RING2 那两段的 cm（3x50 + 顶点过渡，先给 160 待标定）。
 * 转向全部由进圈/出圈两个元素自己的 turn 字段或现场 turn 决定。 */
/* ---------- 九宫格（沿用旧 planner） ---------- */
#define GRID_CELL_CM     40.0f     /* 格边长：v28 强制 40（g_p.cell_cm=40），与 CAD 菱形 120/3 一致 */
#define GRID_EDGE_FRAC   0.98f     /* 一条格边只走到 98%，留 2% 给转弯 */
#define GRID_TURN_DEG    90.0f
#define GRID_DECEL_CM    8.0f
#define SWC_N            128u      /* sim_walk 缓存槽（省 RAM） */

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

static void uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    GPIOA->CRH = (GPIOA->CRH & ~(0xFu << 4)) | (0xBu << 4);   /* PA9  复用推挽 */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFu << 8)) | (0x8u << 8);   /* PA10 输入，ODR 定上下拉 */
    GPIOA->BSRR = (1u << 10);                                 /* 上拉 */
    USART1->BRR = UART_BRR;                                      /* 72MHz / 115200 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void uart_char(char c)
{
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

static int uart_try_get(void)
{
    if (USART1->SR & USART_SR_RXNE) return (int)(USART1->DR & 0xFFu);
    if (USART1->SR & USART_SR_ORE) (void)USART1->DR;
    return -1;
}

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
 * 这块板的 STBY 硬接 5V，软件断不掉电机：
 * 急停 = PWM 清零 + 四个方向脚全低（电机两端短接 = 刹车）。 */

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

#if RIGHT_INVERT
    right = -right;
#endif
#if LEFT_INVERT
    left = -left;
#endif

    if (left >= 0)  { GPIOB->BSRR = (1u << 6); GPIOB->BRR  = (1u << 5); }
    else            { GPIOB->BRR  = (1u << 6); GPIOB->BSRR = (1u << 5); }
    if (right >= 0) { GPIOB->BSRR = (1u << 7); GPIOB->BRR  = (1u << 8); }
    else            { GPIOB->BRR  = (1u << 7); GPIOB->BSRR = (1u << 8); }

    TIM3->CCR1 = (uint16_t)(right < 0 ? -right : right);
    TIM3->CCR2 = (uint16_t)(left  < 0 ? -left  : left);
}

static void motor_stop(void)
{
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
    GPIOB->BRR = (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8);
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
    {
        int32_t cl = (int32_t)(int16_t)TIM2->CNT;   /* 每帧清零，16 位回绕安全 */
        int32_t cr = enc_r;                          /* 32 位累加器，不能截断 */
        TIM2->CNT = 0;
        enc_r = 0;
        *lcm = (float)(cl * ENC_LEFT_SIGN)  / ENC_PER_CM;
        *rcm = (float)(cr * ENC_RIGHT_SIGN) / ENC_PER_CM;
    }
    NVIC_EnableIRQ(EXTI1_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* ---- 里程表（按之前的格式）----
 * odom_take2() 每次取一帧左右轮增量（cm，带符号）并清零，
 * 调用者自己累加本段 done（跟老固件 drive_pid 一样）。
 * g_odo_total 只是另外留的"总里程"打印值。 */
static float g_odo_total = 0.0f;

/* 丢掉计数（找线/转完之后调用），不计入里程 */
static void odo_drain(void)
{
    NVIC_DisableIRQ(EXTI0_IRQn);
    NVIC_DisableIRQ(EXTI1_IRQn);
    TIM2->CNT = 0;
    enc_r = 0;
    NVIC_EnableIRQ(EXTI1_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* 取一帧增量并计入总里程；本段距离请自己累加 */
static void odo_step(float *dl, float *dr)
{
    odom_take2(dl, dr);
    g_odo_total += ((*dl) + (*dr)) * 0.5f;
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

    adc_scan();

    for (i = 0; i < SENSOR_N; i++) {
        int32_t v = 0;
        if (g_ok_mask & (uint8_t)(1u << i)) v = whiteness((uint8_t)i);
        vv[i] = v;
        on[i] = (v >= LINE_V) ? 1u : 0u;
        if (on[i]) n++;
        vsum += v;
    }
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
    {
        static const char hx[] = "0123456789ABCDEF";
        uart_char(hx[(g_ok_mask >> 4) & 0xF]);
        uart_char(hx[g_ok_mask & 0xF]);
    }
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

/* ==================== 九、镜像接口 ==================== */

/* 镜像接口：唯一开关 g_mirror（运行时按 m 切换）。
 * 语义：g_mirror=1 表示整条赛道按镜像铺设——路线表、九宫格入口/出口/
 * 目标格、45 度进出角全部仍按“正手”坐标系填写，不需要改任何数字；
 * 代码只在唯一出口 turn_exec() 里把每个转向角取反（左右翻转），
 * 环岛绕向、三叉分支、九宫格每步转向因此自动一起翻转。
 * 因此 planner 永远在正手坐标系里算，不做节点/格子坐标镜像。 */
static uint8_t g_mirror = MIRROR_DEFAULT;

static float mir_deg(float d) { return g_mirror ? -d : d; }

/* 九宫格节点 / 格号的镜像映射：列号 c -> 3-c（节点 0..15，格 1..9）。
 * 只是把输入参数换到镜像坐标，planner 本身和转向符号都不用动。 */
/* ==================== 十、转弯（纯里程表） ==================== */

static int8_t  g_turn_cut  = 0;   /* 1 = 这次转弯被超时截断，九宫格位姿不可信 */
static uint8_t g_grid_fail = 0;   /* 1 = 九宫格出错，整段放弃 */
static uint8_t g_stop_code = 0;   /* 停车原因码：见 halt_blink()，LED 闪几下就是几 */
static int8_t  g_last_turn_dir = 0;  /* +1 右 / -1 左，丢线时先朝这边摸 */
static int8_t  g_last_pid_dir  = 0;  /* 最后一次 PID 修正方向 */

/* deg > 0 右转，deg < 0 左转。两轮反向原地转。 */
static int8_t turn_deg(float deg)
{
    float need, got;
    uint32_t t0, t_stall;
    float stall_ref;
    int32_t dir;

    if (deg == 0.0f) return 1;

    need = 3.14159265f * WHEEL_BASE_CM * (deg > 0 ? deg : -deg) / 360.0f;
    need *= TURN_SCALE;

    got = 0.0f;
    t0 = millis();
    t_stall = millis();
    stall_ref = 0.0f;
    dir = (deg > 0) ? 1 : -1;

    odo_drain();          /* 丢掉停下来的滑行计数 */

    uart_str("  turn ");
    uart_int((int32_t)deg);
    uart_str(" deg, need=");
    uart_int((int32_t)(need * 10.0f));
    uart_str("mm/wheel\r\n");

    while (got < need) {
        float dl, dr, d;
        int32_t sp;

        if (poll_cmd()) { motor_stop(); return 0; }
        wait_if_paused();
        if (poll_cmd()) { motor_stop(); return 0; }   /* 'x' while paused */
        t0      += g_pause_ms;                        /* do not turn a pause into a stall */
        t_stall += g_pause_ms;

        odom_take2(&dl, &dr);

        /* 只有两轮位移差才是转角，直行滑行差≈0 不计入 */
        d = (dir > 0) ? (dl - dr) : (dr - dl);
        if (d > 0.0f) got += d * 0.5f;

        sp = speed_for(need - got, SPEED_TURN);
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

    motor_stop();
    delay_ms(STOP_BRAKE_MS);
    uart_str("  turn done, walked=");
    uart_int((int32_t)(got * 10.0f));
    uart_str("mm\r\n");
    g_last_turn_dir = (int8_t)dir;
    g_turn_cut = 0;
    return 1;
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
        d = (dir > 0) ? (dl - dr) : (dr - dl);
        if (d > 0.0f) got += d * 0.5f;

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
    delay_ms(STOP_BRAKE_MS);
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

/* 原地转 deg；转到、或途中任一路压线就停。1=见到线 0=没见到 -1=按了 x */
static int scan_rot(float deg, int32_t dir)
{
    float need = 3.14159265f * WHEEL_BASE_CM * (deg > 0 ? deg : -deg) / 360.0f * TURN_SCALE;
    float got = 0.0f;
    uint32_t t0 = millis();
    int32_t sp;

    odo_drain();   /* 先丢掉残留 */

    while (got < need) {
        float dl, dr, d;
        if (poll_cmd()) { motor_stop(); return -1; }

        odom_take2(&dl, &dr);
        d = (dir > 0) ? (dl - dr) : (dr - dl);
        if (d > 0.0f) got += d * 0.5f;

        if (scan_any_line()) { motor_stop(); return 1; }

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
    return scan_any_line() ? 1 : 0;
}

/* 后退 cm，扫到线就停。1=见到线 0=退够了 -1=按了 x */
static int scan_back(float cm)
{
    float got = 0.0f;
    uint32_t t0 = millis();

    odo_drain();

    while (got < cm) {
        float dl, dr, d;
        if (poll_cmd()) { motor_stop(); return -1; }

        odom_take2(&dl, &dr);
        d = (dl + dr) * 0.5f;
        if (d < 0.0f) got += -d;

        if (scan_any_line()) { motor_stop(); return 1; }

        motor_set(-SCAN_BACK_PWM, -SCAN_BACK_PWM);

        if ((uint32_t)(millis() - t0) > 8000u) break;
        delay_ms(4);
    }
    motor_stop();
    delay_ms(120);
    return scan_any_line() ? 1 : 0;
}

/* 主入口：已在线直接放行；否则原地左右扫，扫不到后退 5cm 再扫 */
static int8_t scan_find_line_ex(const char *why, int8_t first_dir)
{
    int32_t r;
    int8_t f;
    int8_t d1 = (first_dir != 0) ? first_dir : +1;

    if (scan_any_line()) {
        uart_str("  [align] "); uart_str(why); uart_str(": on line, go\r\n");
        return 1;
    }

    uart_str("  [align] "); uart_str(why); uart_str(": LOST -> scan in place\r\n");

    if (first_dir != 0) {
        uart_num("    first sweep dir=", d1);
        uart_str(" (opposite of last pid fix)\r\n");
    }

    if (first_dir == 0 && g_last_turn_dir != 0) {
        uart_num("    last turn dir=", g_last_turn_dir);
        uart_str(", try +30deg same way\r\n");

        f = (int8_t)scan_rot(SCAN_DEG, g_last_turn_dir);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;

        uart_str("    still lost, another +30deg same way\r\n");
        f = (int8_t)scan_rot(SCAN_DEG, g_last_turn_dir);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;

        uart_num("    no line, turn opposite ", (int32_t)SCAN_BACK_TURN_DEG);
        uart_str("deg, then sweep\r\n");
        f = (int8_t)scan_rot(SCAN_BACK_TURN_DEG, -g_last_turn_dir);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;
    }

    for (r = 1; r <= SCAN_MAX_ROUNDS; r++) {
        uart_num("    scan round=", r);
        uart_str("\r\n");

        f = (int8_t)scan_rot(SCAN_DEG, d1);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;

        f = (int8_t)scan_rot(SCAN_DEG * 2.0f, -d1);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;

        f = (int8_t)scan_rot(SCAN_DEG, d1);
        if (f < 0) { odo_drain(); return 0; }
        if (f == 1) goto found;

        uart_str("    no line in +-30deg, back ");
        uart_int((int32_t)(SCAN_BACK_CM * 10.0f));
        uart_str("mm then scan again\r\n");

        f = (int8_t)scan_back(SCAN_BACK_CM);
        if (f < 0) { odo_drain(); return 0; }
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
    uart_str("  [align] line found, continue\r\n");
    motor_stop();
    delay_ms(10);
    odo_drain();       /* 找线走的距离不计入里程表 */
    return 1;
}

static int8_t scan_find_line(const char *why) { return scan_find_line_ex(why, 0); }

/* ==================== 十二、走距离（里程表引擎） ==================== */

/* 三种走法：
 *   RM_FOLLOW  正常循迹，丢线按"段首/段中/段尾"三种处理（含原地找线）
 *   RM_BLIND   允许离道区：不循迹，纯里程走直
 *   RM_GRID    九宫格格边：循迹，丢线保持直行、绝不扫线
 *   RM_DUAL    双线/虚线：循迹，丢线保持直行（虚线会让传感器周期性全蓝）
 *   RM_RING    环岛/三角形：激进 PID 咬线跑完固定长度（延用旧环岛代码）
 *   RM_SPRINT  冲刺：全速
 * 返回 1=走完 0=被 x 打断 -1=堵转/超时/找线失败 */
#define RM_FOLLOW  0u
#define RM_BLIND   1u
#define RM_GRID    2u
#define RM_DUAL    3u
#define RM_RING    4u
#define RM_SPRINT  5u

/* 岔路等位置：这些里程区间里 PID 关掉，纯靠里程走直。
 * leg 就是元素序号（1 起），from/to 是元素内已经走过的厘米数。 */
typedef struct { uint8_t elem; float from; float to; } NoPidZone;
static const NoPidZone NOPID_ZONES[] = {
    {  1,   0.0,  35.0 },   /* 起点框出口：靠里程直走，别被框线带偏 */
    {  5,   0.0,  20.0 },   /* 进九宫格前对齐 */
};
#define NOPID_N ((int)(sizeof(NOPID_ZONES) / sizeof(NOPID_ZONES[0])))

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

static int8_t run_cm(float target_cm, uint8_t mode, int elem_no)
{
    float done = 0.0f;
    uint32_t t0 = millis(), t_stall = millis(), t_report = millis();
    uint32_t t_lost = 0, t_junc = 0;
    uint32_t leg_to = 10000u + (uint32_t)(target_cm * 150.0f);
    float stall_ref = 0.0f;
    float e_prev = 0.0f, e_int = 0.0f;
    int32_t last_pid = 0;
    uint8_t e_first = 1;
    uint8_t no_pid_last = 0;
    float acc_l = 0.0f, acc_r = 0.0f;
    int32_t last_pl = 0, last_pr = 0;
    uint8_t wd_l = 0, wd_r = 0;
    int16_t last_e = 0;
    uint8_t seen_line = 0;

    uint8_t  use_pid = (uint8_t)(mode != RM_BLIND);
    uint8_t  quiet_lost = (uint8_t)(mode == RM_GRID || mode == RM_DUAL || mode == RM_BLIND);
    uint8_t  is_ring = (uint8_t)(mode == RM_RING);
    float    kp  = is_ring ? RING_KP : KP;
    float    kd  = is_ring ? RING_KD : KD;
    float    smx = is_ring ? (float)RING_STEER_MAX : (float)STEER_MAX;
    int32_t  spd = is_ring ? RING_SPEED : SPEED_BASE;
    int32_t  wmn = is_ring ? RING_WHEEL_MIN : WHEEL_MIN;
    float    decel = (mode == RM_GRID) ? GRID_DECEL_CM : DECEL_CM;

    odo_drain();          /* 上一动作残留不计入本元素 */
    if (mode != RM_GRID && g_trim_cm > 0.0f) {
        target_cm -= g_trim_cm;
        if (target_cm < 1.0f) target_cm = 1.0f;
        uart_str("  [trim] ");
        uart_int((int32_t)(g_trim_cm * 10.0f));
        uart_str("mm already walked by the roll-turn, target shortened\r\n");
        g_trim_cm = 0.0f;
    }

    if (is_ring) {
        uart_str("  [RING] aggressive PID kp=");
        uart_int((int32_t)(kp * 20.0f));
        uart_str(" kd=");
        uart_int((int32_t)(kd * 20.0f));
        uart_str(" speed=");
        uart_int(spd);
        uart_str("\r\n");
    }
    if (mode == RM_BLIND) uart_str("  [BLIND] odometry only, no PID\r\n");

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
        done += (dl + dr) * 0.5f;
        acc_l += dl; acc_r += dr;

        e = sense_err(&vs, &non);

        if (!use_pid) {
            e = 999;
        } else if (e == 999) {
            if (t_lost == 0) t_lost = millis();
            if (quiet_lost) {
                e = 0;          /* 格边 / 双线 / 虚线：直着走，别扫线 */
                e_first = 1;
            } else {
                float remain = target_cm - done;
                uint8_t mid = (uint8_t)((done  > LEG_EDGE_CM * 0.5f &&
                                         remain > LEG_EDGE_CM * 0.5f) ? 1 : 0);
                uint32_t trig = mid ? MID_LOST_MS : LOST_MS;

                if ((uint32_t)(millis() - t_lost) > trig) {
                    if (mid) {
                        int8_t af;
                        int8_t first = (int8_t)(-g_last_pid_dir);
                        motor_stop();
                        uart_str("  [align] mid lost @");
                        uart_int((int32_t)(done * 10.0f));
                        uart_str("mm\r\n");
                        af = scan_find_line_ex("mid lost", first);
                        if (af == 0) { motor_stop(); return 0; }
                        if (af < 0)  { motor_stop(); return -1; }
                        acc_l = 0.0f; acc_r = 0.0f;
                        wd_l = 0; wd_r = 0;
                        t_lost = 0; t_stall = millis(); stall_ref = done;
                        e_first = 1;
                        e = 0;
                    } else if (done <= LEG_EDGE_CM && !seen_line) {
                        int8_t af;
                        motor_stop();
                        af = scan_find_line("head lost");
                        if (af == 0) { motor_stop(); return 0; }
                        if (af < 0)  { motor_stop(); return -1; }
                        acc_l = 0.0f; acc_r = 0.0f;
                        wd_l = 0; wd_r = 0;
                        t_lost = 0; t_stall = millis(); stall_ref = done;
                        e_first = 1;
                        e = 0;
                    } else {
                        e = 0;      /* 元素首尾 20cm 内：保持直行 */
                        e_first = 1;
                    }
                } else {
                    e = last_e;     /* 还没判死，先按上次方向修 */
                }
            }
        } else {
            t_lost = 0;
            last_e = e;
            seen_line = 1;
        }

        /* 横向宽白（路口/横线）：暂停修正，免得被带偏 */
        if (non >= JUNC_POP) t_junc = millis();
        frozen = (uint8_t)((t_junc && (uint32_t)(millis() - t_junc) < JUNC_HOLD_MS) ? 1 : 0);

        if (e != 999 && !frozen) {
            float de;
            if (e_first) { e_prev = (float)e; e_first = 0; }
            de = (float)e - e_prev;
            e_int += (float)e;
            pid = kp * (float)e + KI * e_int + kd * de;
            if (is_ring) {
                if (e >= 25)      pid += (float)RING_BOOST;
                else if (e <= -25) pid -= (float)RING_BOOST;
            }
            if (pid >  smx) pid =  smx;
            if (pid < -smx) pid = -smx;
            e_prev = (float)e;
        } else {
            e_first = 1;
        }

        no_pid = (uint8_t)(use_pid ? in_nopid(elem_no, done) : 0u);
        if (no_pid != no_pid_last) {
            no_pid_last = no_pid;
            if (no_pid) uart_str("  [no-pid ON] straight by odometry\r\n");
            else        uart_str("  [no-pid OFF] pid back on\r\n");
        }
        if (no_pid) { pid = 0.0f; e_first = 1; }

        last_e = e;
        last_pid = (int32_t)pid;

        /* 速度 + 差速 */
        if (mode == RM_SPRINT) sp = SPEED_LAST;
        else if (target_cm - done < decel) sp = speed_for(target_cm - done, spd);
        else sp = spd;

        steer = (int32_t)(pid * STEER_SIGN);
        if (steer > 10)       g_last_pid_dir = 1;
        else if (steer < -10) g_last_pid_dir = -1;
        pr = sp - steer;      /* e>0：线在右 → 右轮慢 → 车往右拐 */
        pl = sp + steer;

        if (pr < wmn) { pr = wmn; pl = 2 * sp - pr; }
        if (pl < wmn) { pl = wmn; pr = 2 * sp - pl; }
        if (pr > 999) pr = 999;
        if (pl > 999) pl = 999;
        if (pr < 0) pr = 0;
        if (pl < 0) pl = 0;

        motor_set(pr, pl);
        last_pr = pr; last_pl = pl;

        if (done - stall_ref > 0.2f) {
            stall_ref = done;
            t_stall = millis();
        } else if ((uint32_t)(millis() - t_stall) > STALL_MS) {
            motor_stop();
            g_stop_code = 1u;
            uart_str("  ** STALL: encoder not moving **\r\n");
            return -1;
        }
        if ((uint32_t)(millis() - t0) > leg_to) {
            motor_stop();
            g_stop_code = 2u;
            uart_str("  ** TIMEOUT: run took too long **\r\n");
            return -1;
        }

        if ((uint32_t)(millis() - t_report) >= REPORT_MS) {
            t_report = millis();
            uart_str("    ");
            uart_num("d=", (int32_t)(done * 10.0f));
            uart_str("/");
            uart_int((int32_t)(target_cm * 10.0f));
            uart_num("mm sp=", sp);
            uart_num(" e=", (e == 999 ? 999 : (int32_t)e));
            uart_num(" pid=", last_pid);
            uart_num(" v=", vs);
            uart_str(" n=");
            uart_int(non);
            uart_str("\r\n");
            uart_str("      L pwm=");
            uart_int(last_pl);
            uart_str(" dL=");
            uart_int((int32_t)(acc_l * 10.0f));
            uart_str("mm  R pwm=");
            uart_int(last_pr);
            uart_str(" dR=");
            uart_int((int32_t)(acc_r * 10.0f));
            uart_str("mm\r\n");

            if (last_pl >= 200 && acc_l < 0.15f) wd_l++; else wd_l = 0;
            if (last_pr >= 200 && acc_r < 0.15f) wd_r++; else wd_r = 0;
            if (wd_l >= 2) {
                uart_str("      !! LEFT wheel: pwm>0 but no encoder motion\r\n");
                wd_l = 0;
            }
            if (wd_r >= 2) {
                uart_str("      !! RIGHT wheel: pwm>0 but no encoder motion\r\n");
                wd_r = 0;
            }
            acc_l = 0.0f; acc_r = 0.0f;
        }

        led_set(1);
        delay_ms(2);
        led_set(0);
    }

    motor_stop();
    delay_ms(STOP_BRAKE_MS);
    return 1;
}

/* ==================== 十三、九宫格（沿用旧 planner） ====================
 * 模型：4x4 节点阵（0..3 行列），节点之间的边 = 1 格；格 1..9 由节点围成。
 * 状态 = (节点 0..15, 朝向 0N1E2S3W) 共 64 个，代价打包 uint16 = legs*64+turns。
 * 绕格一圈 = 4 条边 + 3 次 90 度（转 3 次回原点，出圈朝向偏 90 度）。
 * 规划三级排序：格边最少 -> 转弯最少 -> 180 度最少。 */

static uint8_t g_row = 3u, g_col = 0u, g_head = 0u;

static uint8_t node_id(uint8_t r, uint8_t c) { return (uint8_t)((r << 2) | c); }

/* 九宫格参数（默认值按现场：入口 (3,0) 朝北，目标 5/7/9，出口 3） */
typedef struct {
    uint8_t n;              /* 目标格个数 1..3 */
    uint8_t cells[3];       /* 目标格 1..9（左上起行优先） */
    uint8_t row, col;       /* 入口节点 */
    uint8_t head;           /* 进格后的朝向 */
    uint8_t exit_node;      /* 出口节点 */
    uint8_t in45;           /* 0=auto 1=右偏 2=左偏 */
    uint8_t out45;
    float   cell_cm;
} GridCfg;

static GridCfg G = { 3u, { 5u, 7u, 9u }, 3u, 0u, 0u, 3u, 0u, 0u, GRID_CELL_CM };

static uint8_t corner_of(uint8_t cell, uint8_t idx)
{
    uint8_t r = (uint8_t)((cell - 1u) / 3u);
    uint8_t c = (uint8_t)((cell - 1u) % 3u);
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
    int8_t rv = run_cm(cell * GRID_EDGE_FRAC, RM_GRID, -1);
    if (rv == 0) { g_abort = 1; return 0u; }
    if (rv < 0)  { g_grid_fail = 1u; return 0u; }
    return 1u;
}

/* 转到 want 朝向（模型空间）；转角经 turn_exec 自动带镜像 */
static void grid_face(uint8_t want)
{
    int8_t d = (int8_t)((want + 4u - g_head) % 4u);
    if (d == 1)      { turn_exec( GRID_TURN_DEG); }
    else if (d == 3) { turn_exec(-GRID_TURN_DEG); }
    else if (d == 2) {
        turn_exec( GRID_TURN_DEG);
        if (g_turn_cut) { g_grid_fail = 1u; return; }
        turn_exec( GRID_TURN_DEG);
    }
    if (g_turn_cut) { g_grid_fail = 1u; return; }
    g_head = want;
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

    grid_face(dir);
    if (g_grid_fail) { return 1u; }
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
    uint8_t st = cw ? CWH[corner_idx] : CCWH[corner_idx];
    uint8_t i;
    grid_face(st);
    for (i = 0u; i < 4u; i++) {
        if (g_grid_fail) { return; }
        if (!grid_edge(G.cell_cm)) { return; }
        if (i < 3u) {
            turn_exec(cw ? GRID_TURN_DEG : -GRID_TURN_DEG);
            if (g_turn_cut) { g_grid_fail = 1u; return; }
        }
    }
    g_head = cw ? (uint8_t)((st + 3u) & 3u) : (uint8_t)((st + 1u) & 3u);
}

/* ---- 规划：全排列 x 每格(4 角 x 2 绕向) x 入口朝向 ---- */

typedef struct { uint8_t corner; uint8_t head; uint8_t cw; } LoopStep;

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
    uint8_t best_cn[3], best_hd[3], best_cw[3], best_cell[3];
    uint8_t best_h0 = 0u, best_hex = 0u;
    uint16_t bestL = 0xFFFFu, bestT = 0xFFFFu, best180 = 0xFFFFu;
    uint16_t ties = 0u;
    uint16_t code_max;
    uint32_t t0 = millis();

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
                best_cw[i]   = cwv[i];
                best_hd[i]   = cwv[i] ? CWH[cq[i]] : CCWH[cq[i]];
            }
        }
    }

    if (ties == 0u) { uart_str("plan: NONE\r\n"); return; }

    g_lsn = n;
    for (i = 0u; i < n; i++) {
        g_ls[i].corner = best_cn[i];
        g_ls[i].head   = best_hd[i];
        g_ls[i].cw     = best_cw[i];
    }
    g_plan_h0    = best_h0;
    g_plan_hex   = best_hex;
    g_plan_legs  = bestL;
    g_plan_turns = bestT;
    g_plan_t180  = best180;

    /* 入口 / 出口 45 度左右：由进格朝向、出格朝向反推 */
    g_plan_in45  = (din  >= 0) ? side45(din,  (int16_t)(best_h0 * 90)) : G.in45;
    g_plan_out45 = (dout >= 0) ? side45((int16_t)(best_hex * 90), dout) : G.out45;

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

static void grid_execute(void)
{
    uint8_t i;
    for (i = 0u; i < g_lsn; i++) {
        if (g_grid_fail) { return; }
        if (!goto_state(g_ls[i].corner, g_ls[i].head)) { g_grid_fail = 1u; return; }
        uart_str("  loop corner="); uart_int(g_ls[i].corner);
        uart_str(" head=");  uart_int(g_ls[i].head);
        uart_str(" cw=");    uart_int(g_ls[i].cw);
        uart_str("\r\n");
        circle_dir(g_ls[i].corner, g_ls[i].cw);
    }
    if (g_grid_fail) { return; }
    if (!goto_state(G.exit_node, g_plan_hex)) {    /* 按规划朝到位，out45 才一致 */
        g_grid_fail = 1u; uart_str("  exit fail\r\n"); return;
    }
    if (g_plan_out45 != 0u) {
        turn_exec((g_plan_out45 == 2u) ? -45.0f : 45.0f);
        if (g_turn_cut) { g_grid_fail = 1u; return; }
        uart_str("  out45\r\n");
    }
}

/* 九宫格整段：进格前直走 eft、偏 45 度进格、绕三个目标格、按规划朝向出格 */
static int8_t grid_run(void)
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

    grid_plan_compute(en, exn);
    if (g_lsn == 0u) { uart_str("grid: no plan\r\n"); return -1; }

    uart_str("grid go: legs=");  uart_int(g_plan_legs);
    uart_str(" turns=");         uart_int(g_plan_turns);
    uart_str(" t180=");          uart_int(g_plan_t180);
    uart_str("\r\n");

    {   /* entry geometry self-check (print only): the car must arrive on the diagonal */
        int16_t dg = diag_out(en, 1u);
        uart_str("grid: entry diag=");
        uart_int((int32_t)(dg < 0 ? -1 : (dg / 90)));
        uart_str(" (x90deg) plan h0="); uart_int(g_plan_h0);
        uart_str(" in45=");        uart_int(g_plan_in45);
        uart_str(" cfg head=");     uart_int(G.head);
        uart_str("\r\n");
    }

    if (G.in45 == 0u && g_plan_in45 != 0u) {
        turn_exec((g_plan_in45 == 2u) ? -45.0f : 45.0f);
        if (g_turn_cut) { g_grid_fail = 1u; return -1; }
    }
    g_head = g_plan_h0;

    grid_execute();
    if (g_abort)     { uart_str("grid: aborted by x\r\n"); return 0; }
    if (g_grid_fail) { g_stop_code = 6u; uart_str("grid: FAIL, pose lost -> stop\r\n"); return -1; }

    uart_str("grid: exit node=");
    uart_int(g_row); uart_char(','); uart_int(g_col);
    uart_str(" head="); uart_int(g_head);
    uart_str("\r\n");
    return 1;
}

/* ==================== 十四、环岛 / 三叉 ==================== */

/* 环岛 / 三角形：不拆边、不靠里程拐弯，用激进 PID 咬住白线走完 LEGS[] 里给的 cm，
 * 走完再用 scan_find_line() 确认回到线上。与旧固件 RING_LEG 那段逻辑相同。 */
/* 三叉：三角形岛 3 选 1。branch 0=直行 1=右分支 2=左分支 */
static int8_t fork_run(uint8_t branch)
{
    int8_t rv = 1;
    uart_str("  fork branch=");
    uart_int(branch);
    uart_str("\r\n");

    if (branch == 1u)      rv = turn_exec( (float)FORK_DEG);
    else if (branch == 2u) rv = turn_exec(-(float)FORK_DEG);
    if (rv <= 0) return rv;
    if (branch == 0u) return 1;
    return scan_find_line("after fork");
}

/* ==================== 十五、里程表（路线） ====================
 * 写法跟旧固件 analog_route.c 的 LEGS[] 一样：一张 { cm, turn } 表，
 * 一行一段。cm = 这一段要走多少厘米，turn = 段末转角（+ 右 / - 左 / 0 不转）。
 *
 * 新赛道元素顺序：
 *   起点框 -> 三叉(3选1) -> 允许离道区 -> 九宫格 -> 双线并行+虚线
 *   -> 环岛 x2 -> 冲刺直道 -> 终点
 *
 * 表里只放长度和转角；特殊段（三叉 / 九宫格 / 环岛 / 冲刺 / 离道 / 双线）
 * 用下面的段号宏 + ZONES 表标出来，跑法在 main 里按段号分发 —— 这就是旧固件
 * RING_LEG / NOPID_ZONES / NO_SCAN_ZONES 的做法，表本身保持干净。
 *
 * 所有距离都是待现场校准的初值：跑一趟看串口打的实际 cm，把表里的数字
 * 改成实测值，不要改代码逻辑。 */

/* 三叉走哪个分支（逻辑方向：1=右 2=左 0=直行）。镜像是作用在角度上的，
 * 镜像赛道下同一个逻辑分支会自动跑成物理上相反的那个口。 */
#define FORK_BRANCH  1u

/* 特殊段号（改路线时只改这里 + 下面的 LEGS 表） */
#define LEG_FORK     4
#define LEG_GRID     6
#define LEG_RING1   12
#define LEG_RING2   14
#define LEG_SPRINT  16
#define LEG_END     17

typedef struct {
    uint16_t cm;      /* 这一段要走多少厘米 */
    int16_t  turn;    /* 段末转角，+ 右 / - 左 / 0 不转 */
} Leg;

/* 按 2026-12-12 决赛赛道总图（CAD 1:1，标定 S = 1.83 px/cm）重算：
 *   起点框 30x50 -> 出框向北 50 -> 45 度倒角 15.5 -> 向东 226 到三叉
 *   -> 三叉 3 选 1（偏 30 度）-> 主直道 / 允许离道区 150x30
 *   -> 九宫格（菱形边 120 = 3 格 x 40）-> 出口缺口 30 宽 x 80 高
 *   -> 直角楼梯 62 / 140 -> 双线并行 + 虚线（竖线 140 高，宽 75）
 *   -> 三角形环岛 x2（边长 50，车在角上转 60 或 72 度，用激进 PID 咬线走）
 *   -> 冲刺 / 回程直道 707（横穿全场底部，向西）-> 终点（回到起点框）
 * 数字都是 CAD 实测，长段误差约 +-3%；现场跑一趟按串口打的实际 cm 微调。
 * 只改这张表的数字，不要改下面的逻辑。 */
static const Leg LEGS[] = {
/*  段   cm   turn */
    {  50,   +45 },   /*  1 起点框出来向北 50（图上标 50.00） */
    {  15,   +45 },   /*  2 45 度倒角 15.5，再转回向东 */
    { 226,     0 },   /*  3 向东 226 到三叉口 */
    {   0,     0 },   /*  4 三叉 3 选 1（分支 FORK_BRANCH，转角 FORK_DEG） */
    { 150,     0 },   /*  5 主直道 150x30（允许离道区） */
    {   0,     0 },   /*  6 九宫格（planner 自己走：45 度进格 + 绕 3 格 + 出格） */
    {  30,   +90 },   /*  7 出格缺口 30 宽（向东） */
    {  80,   -90 },   /*  8 缺口 80 高（向南） */
    {  62,   -90 },   /*  9 向东 62 接双线 */
    { 140,   +90 },   /* 10 双线并行 + 虚线干扰（竖线 140 高） */
    {  75,     0 },   /* 11 向东 75 进环岛 */
    { 260,     0 },   /* 12 三角形环岛 1（激进 PID 咬线，周长现场定） */
    {  10,     0 },   /* 13 环岛 1 -> 环岛 2 的连接 */
    { 260,     0 },   /* 14 三角形环岛 2 */
    {  15,   +90 },   /* 15 下到底部回程直道 */
    { 707,     0 },   /* 16 冲刺直道 707（向西横穿全场） */
    {   0,     0 },   /* 17 终点 */
};

#define LEG_N ((int)(sizeof(LEGS) / sizeof(LEGS[0])))

/* 特殊跑法区：跟旧固件 NOPID_ZONES 同一种写法，按段号认 */
typedef struct {
    uint8_t seg;
    uint8_t mode;      /* RM_BLIND / RM_DUAL */
} Zone;

static const Zone ZONES[] = {
    { 10, RM_DUAL },   /* 双线并行 + 虚线干扰：掉线只保持直行，别被虚线带跑 */
};
#define ZONE_N ((int)(sizeof(ZONES) / sizeof(ZONES[0])))

static uint8_t zone_mode(uint8_t seg)
{
    int i;
    for (i = 0; i < ZONE_N; i++) if (ZONES[i].seg == seg) return ZONES[i].mode;
    return RM_FOLLOW;
}

static const char *leg_name(uint8_t seg)
{
    switch (seg) {
    case LEG_FORK:   return "3-way fork (take branch)";
    case LEG_GRID:   return "9-grid planner";
    case LEG_RING1:  return "ring island 1 (aggressive PID)";
    case LEG_RING2:  return "ring island 2 (aggressive PID)";
    case LEG_SPRINT: return "sprint straight 707 (west)";
    case LEG_END:    return "FINISH";
    default:         return "follow line";
    }
}

static void elem_print(int seg)
{
    uart_str("[");
    uart_int(seg);
    uart_str("/");
    uart_int(LEG_N);
    uart_str("] ");
    uart_str(leg_name((uint8_t)seg));
    uart_str("  cm=");
    uart_int(LEGS[seg - 1].cm);
    if (LEGS[seg - 1].turn) {
        uart_str(" turn=");
        uart_int(LEGS[seg - 1].turn);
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


/* ==================== 十六点五、停车原因（LED 闪码） ====================
 * 串口不方便看的时候，看板载 LED 闪几下就知道为什么停的：
 *   1 = 走距离时编码器 800ms 没动     2 = 走距离超时
 *   3 = 转弯时编码器没动             4 = 转弯超时
 *   5 = 丢线后找线 12 轮失败          6 = 九宫格位姿丢失
 *   7 = 收到 'x' 人为中止             8 = 正常跑完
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

/* 分段调试：也可以上电 1 秒内用串口发 s12 / o12 */
#define START_ELEM_DEFAULT  1
#define ONLY_ELEM_DEFAULT   0

static int g_start_elem = START_ELEM_DEFAULT;
static int g_only_elem  = ONLY_ELEM_DEFAULT;

int main(void)
{
    int8_t rc = 1;
    int i_start, i_end, i;
    uint32_t t_start;
    int32_t total_cm = 0;

    sys_tick_init();
    uart_init();
    led_init();
    motor_gpio_dir();
    cyc_init();          /* DWT 周期计数器，ADC 定长等待用 */
    pwm_init();
    enc_init();
    adc_init();
    cal_default();       /* 没标定时先按 蓝底 4095 / 白线 175 跑 */
    motor_stop();

    /* 上电闪灯报版本：2 短闪 = v2.x */
    for (int k = 0; k < 2; k++) { led_set(1); delay_ms(90); led_set(0); delay_ms(110); }

    uart_str("\r\n\r\n");
    uart_str("=== analog2_route v2.0.0  gray only + odometer + grid planner ===\r\n");
    uart_str("mirror=");
    uart_int(g_mirror);
    uart_str("  (1 = all turns L/R flipped)\r\n");
    uart_num("speed base=", SPEED_BASE);
    uart_num("  min=", SPEED_MIN);
    uart_num("  decel(cm x10)=", (int32_t)(DECEL_CM * 10.0f));
    uart_str("\r\n");
    uart_num("turn scale=", (int32_t)(TURN_SCALE * 100.0f));
    uart_str("/100  wheelbase(cm x10)=");
    uart_int((int32_t)(WHEEL_BASE_CM * 10.0f));
    uart_str("  enc/cm=");
    uart_int((int32_t)ENC_PER_CM);
    uart_str("\r\n");
    uart_num("fork turn=", FORK_DEG);
    uart_str("deg  ring: aggressive PID, speed=");
    uart_int(RING_SPEED);
    uart_str(" kp=");
    uart_int((int32_t)(RING_KP * 20.0f));
    uart_str(" kd=");
    uart_int((int32_t)(RING_KD * 20.0f));
    uart_str("\r\n");
    uart_num("turn mode: roll=", TURN_ROLL);
    uart_str("  (0 = stop and pivot, 1 = roll through)   trim=");
    uart_int(TURN_TRIM_NEXT);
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

    uart_str("LOG(cm/deg):");
    for (i = 0; i < LEG_N; i++) {
        uart_char(' ');
        uart_int(LEGS[i].cm);
        uart_char('/');
        uart_int(LEGS[i].turn);
    }
    uart_str("\r\n");
    for (i = 0; i < LEG_N; i++) total_cm += LEGS[i].cm;
    uart_num("route: legs=", LEG_N);
    uart_num("  table cm=", total_cm);
    uart_str("  (ring/grid/fork by leg number)\r\n");
    for (i = 0; i < LEG_N; i++) {
        uart_str("  ");
        uart_int(i + 1);
        uart_str(". ");
        uart_str(leg_name((uint8_t)(i + 1)));
        uart_str("  cm=");
        uart_int(LEGS[i].cm);
        uart_str(" turn=");
        uart_int(LEGS[i].turn);
        uart_str("\r\n");
    }

    {
        int16_t vs0 = 0, n0 = 0;
        int16_t e0;
        uint8_t k2;
        e0 = sense_err(&vs0, &n0);        /* 内部做过 adc_scan，g_adc 是最新的 */
        uart_num("e=", (e0 == 999 ? 999 : (int32_t)e0));
        uart_num("  n=", n0);
        uart_str("   (e=999 means no line under sensors)\r\n");
        uart_str("adc ch0..ch7:");
        for (k2 = 0; k2 < SENSOR_N; k2++) { uart_char(' '); uart_int(g_adc[k2]); }
        uart_str("\r\nwhite 0..1000:");
        for (k2 = 0; k2 < SENSOR_N; k2++) { uart_char(' '); uart_int(whiteness(k2)); }
        uart_str("\r\n");
    }

    uart_str("AUTO START in 1s.\r\n");
    uart_str("  k=calibrate  c=watch  t=motor test  m=mirror  x=stop  s12/o12=start elem\r\n");

    /* 上电 1 秒倒计时：不按键就自动开跑 */
    {
        uint32_t t0 = millis(), wait = AUTO_START_MS;
        int num = 0, has_num = 0;
        char mode = 0;
        uint32_t x_t = 0;
        uint8_t  x_cnt = 0;
        while ((uint32_t)(millis() - t0) < wait && !g_abort) {
            int c = uart_try_get();
            if (c >= 0) {
                t0 = millis(); wait = 1500u;
                if (c >= '0' && c <= '9') {
                    num = num * 10 + (c - '0');
                    if (num > 99) num = 99;
                    has_num = 1;
                } else if (c == 's' || c == 'S') {
                    mode = 's';
                } else if (c == 'o' || c == 'O') {
                    mode = 'o';
                } else if (c == 'k' || c == 'K') {
                    motor_stop();
                    cal_do();
                    break;
                } else if (c == 't' || c == 'T') {
                    motor_stop(); motor_test();
                    uart_str("power cycle to run normally\r\n");
                    g_abort = 1; break;
                } else if (c == 'c' || c == 'C') {
                    motor_stop(); sensor_watch();
                } else if (c == 'm' || c == 'M') {
                    g_mirror = (uint8_t)(g_mirror ? 0u : 1u);
                    uart_num("mirror -> ", g_mirror);
                    uart_str("\r\n");
                } else if (c == 'x' || c == 'X') {
                    uint32_t now = millis();
                    if (x_cnt && (uint32_t)(now - x_t) < 600u) { g_abort = 1; break; }
                    x_cnt = 1u; x_t = now;
                } else if (c == 'g' || c == 'G') {
                    break;                     /* start right now */
                }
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
    uart_str("--- GO ---\r\n");
    delay_ms(LEG_SETTLE_MS);

    g_odo_total = 0.0f;
    t_start = millis();

    i_start = g_start_elem - 1;
    if (i_start < 0) i_start = 0;
    if (i_start > LEG_N - 1) i_start = LEG_N - 1;
    i_end = g_only_elem ? (i_start + 1) : LEG_N;

    for (i = i_start; i < i_end && rc > 0; i++) {
        const Leg *lg = &LEGS[i];
        uint8_t seg = (uint8_t)(i + 1);
        float odo0 = odo_total_cm();
        float walked;

        elem_print(seg);
        odo_drain();          /* 上一动作残留不计入本段 */

        if (seg == LEG_GRID) {
            rc = grid_run();                        /* 九宫格：planner 自己走完 */
        } else if (seg == LEG_FORK) {
            rc = fork_run(FORK_BRANCH);             /* 三叉：分支转角 + 找线 */
        } else if (seg == LEG_END) {
            rc = 1;
        } else if (seg == LEG_RING1 || seg == LEG_RING2) {
            rc = run_cm((float)lg->cm, RM_RING, seg);   /* 延用旧环岛代码 */
            if (rc > 0) { if (scan_find_line("after ring") == 0) rc = 0; }
        } else if (seg == LEG_SPRINT) {
            rc = run_cm((float)lg->cm, RM_SPRINT, seg);
        } else {
            rc = run_cm((float)lg->cm, zone_mode(seg), seg);   /* FOLLOW / BLIND / DUAL */
        }

        if (rc > 0 && lg->turn != 0) rc = turn_exec((float)lg->turn);

        walked = odo_total_cm() - odo0;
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

    uart_str("\r\nSTOP code=");
    uart_int(rc > 0 ? 8 : (rc == 0 ? 7 : (int32_t)(g_stop_code ? g_stop_code : 9)));
    uart_str(" (1 stall-run 2 timeout-run 3 stall-turn 4 timeout-turn 5 align 6 grid 7 abort 8 done)\r\n");
    if (rc > 0)       uart_str("\r\n=== TRACK FINISHED ===\r\n");
    else if (rc == 0) uart_str("\r\n=== ABORTED by 'x' ===\r\n");
    else              uart_str("\r\n=== STOPPED (stall/timeout/grid fail) ===\r\n");

    uart_num("total=", (int32_t)odo_total_cm());
    uart_str("cm, time=");
    uart_int((int32_t)((millis() - t_start) / 1000u));
    uart_str("s\r\n");
    uart_str("=== halted, power cycle to run again ===\r\n");

    if (rc > 0)       halt_blink(8u);    /* 正常跑完 */
    else if (rc == 0) halt_blink(7u);    /* 人为中止 */
    else              halt_blink(g_stop_code ? g_stop_code : 9u);
}
