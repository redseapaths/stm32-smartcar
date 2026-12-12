/*
 * STM32F103C8T6 智能�?· 决赛第一版固�?(final_v1)
 *
 * 目标：把"能单独上赛道验证的三件事"先做扎实 —�?直线循迹 / 差速转弯闭�?/ 8 路灰度标�? * 元素识别(三叉/双线/环岛/九宫�?终点)留给第二版，本版只做基础运动层�? *
 * 硬件（实测锁定）�? *   左编码器  PA15(A) / PB3(B)      TIM2 部分重映射，编码器模�?3
 *   右编码器  PB0(A)  / PB1(B)      EXTI0/EXTI1 软件 4 倍频
 *   左轮 PWM  PA7  TIM3_CH2         右轮 PWM PA6 TIM3_CH1
 *   左方�?   PB6(AIN1) / PB5(AIN2) 右方�?PB7(BIN1) / PB8(BIN2)
 *   灰度地址  PA4/PA5/PA8 (CD4051)  ADC PA3 = ADC1_IN3
 *   蓝牙      PA9(TX)/PA10(RX) USART1 9600
 *   视觉      PB10(TX)/PB11(RX) USART3 115200
 */

#include <stdint.h>

#include "stm32f1xx.h"

/* ======================= 配置�?======================= */
#define DSH_HSE_HZ        8000000u
#define DSH_PLL_MUL       9u
#define DSH_HSI_MUL       16u
#define DSH_APB1_DIV      2u
#define DSH_FLASH_LATENCY 2u

#define WHEEL_BASE_CM     12.8f
#define ENC_PER_CM        1881.3f
#define TURN_CNT_PER_DEG  ((WHEEL_BASE_CM) * 0.0174532925f * (float)ENC_PER_CM)  /* 与 PIVOT 同口径 */

#define SPEED_CRUISE      999
#define SPEED_SLOW        520
#define SPEED_CREEP       300

/* =====================================================================
 *  第一段路线（九宫格前）—— 需要改的参数全在这里
 *  改完重新编译烧录即可；速度也可以临时用蓝牙改：p cr 800 / p sl 600
 * ---------------------------------------------------------------------
 *  默认走法： 视觉循迹 90 cm  →  盲走 70 cm  →  交回普通循迹
 * ===================================================================== */

#define SEG_FOLLOW 0u      /* 视觉循迹 */
#define SEG_BLIND  1u      /* 盲走：完全不用视觉，只看编码器 */
#define SEG_TURN   2u      /* 原地定角转弯 */

#define SEG1_CRUISE   999  /* 直线速度 0~999（先按最高试，不行再降） */
#define SEG1_SLOW     700  /* 拐角/斜线时的速度 */
#define SEG1_MAX        4u /* 表容量，不用改 */
#define TURN_SOFT       1u /* 1 = turn without stopping (HALF); 0 = stop first */
#define START_MS      100u  /* launch burst: 700 PWM for 0.1 s (~6 cm) */
#define START_SPEED   700
#define SEG1_N          2u /* 实际用几步 */
#define GRID_AT_CM      0u /* 段1->段2 里程：起点到九宫格入口(cm)，现场用 a<cm> 改 */

/*  第 0 步：循迹 90 cm（KIND 只能是 SEG_FOLLOW / SEG_BLIND / SEG_TURN） */
#define SEG1_0_KIND  SEG_FOLLOW
#define SEG1_0_CM    50
/*  第 1 步：盲走 70 cm */
#define SEG1_1_KIND  SEG_BLIND
#define SEG1_1_CM    60
/*  想加第 2 步就把 SEG1_N 改成 3，然后填下面两行 */
#define SEG1_2_KIND  SEG_FOLLOW
#define SEG1_2_CM    0

#define PWM_MAX           1000

#define KP_DEFAULT        5.5f
#define KD_DEFAULT        7.0f

#define TURN_MODE_STOP    0
#define TURN_MODE_HALF    1
#define TURN_MODE_REV     2

/* 电机方向宏：某一侧反了就把对�?INVERT �?1 */
#define LEFT_INVERT       0
#define RIGHT_INVERT      0

/* ======================= 全局�?======================= */
volatile uint32_t g_ms = 0;
volatile int32_t  g_enc_left = 0;      /* 左编码器原始计数 */
volatile int32_t  g_enc_right = 0;     /* 右编码器 4 倍频计数 */
volatile uint8_t  g_enc_right_state = 0;
volatile uint32_t g_vis_frames = 0;
volatile uint32_t g_vis_bads = 0;
volatile int16_t  g_vis_e = 0;
volatile uint8_t  g_vis_ev = 0;
volatile uint32_t g_vis_ms = 0;
volatile uint8_t  g_vis_seq = 0;
volatile uint8_t  g_vis_conf = 0;
volatile uint8_t  g_vis_ang = 0;    /* 拐点角度 */
volatile uint8_t  g_vis_dir = 0;
volatile uint32_t g_enc_bads = 0;   /* 1=右 0=左 */

static float g_kp = KP_DEFAULT;
static float g_kd = KD_DEFAULT;
static uint16_t g_base_speed = SPEED_SLOW;

static uint16_t g_gray_min[8];
static uint16_t g_gray_max[8];
static uint8_t  g_gray_pol = 0u;   /* 0: line = LOW raw (measured on this module); 1: inverted */
static uint8_t  g_gray_seeded = 0u;
volatile uint16_t g_gray_raw[8];   /* latest raw (idle scan for on-bench debug) */
static int16_t  g_e = 0;               /* 最近一次横向偏差（mm，右正） */
static uint8_t  g_lost = 0;

/* ======================= 时钟 ======================= */
static void clock_init(void)
{
    uint32_t cfgr;
    uint32_t spin;
    int use_hse;

    FLASH->ACR = FLASH_ACR_PRFTBE | (DSH_FLASH_LATENCY << FLASH_ACR_LATENCY_Pos);

    cfgr = RCC->CFGR;
    cfgr = (cfgr & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
    RCC->CFGR = cfgr;
    spin = 0u;
    while (((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_HSI) && (spin < 100000u)) { spin++; }

    RCC->CR |= RCC_CR_HSEON;
    spin = 0u;
    while (((RCC->CR & RCC_CR_HSERDY) == 0u) && (spin < 100000u)) { spin++; }
    use_hse = ((RCC->CR & RCC_CR_HSERDY) != 0u) ? 1 : 0;

    RCC->CR &= ~RCC_CR_PLLON;
    spin = 0u;
    while (((RCC->CR & RCC_CR_PLLRDY) != 0u) && (spin < 100000u)) { spin++; }

    cfgr &= ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk |
              RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMULL_Msk);
    cfgr |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE2_DIV1;
    cfgr |= (DSH_APB1_DIV == 2u) ? RCC_CFGR_PPRE1_DIV2 : RCC_CFGR_PPRE1_DIV1;
    if (use_hse != 0) {
        cfgr |= RCC_CFGR_PLLSRC;
        cfgr |= ((uint32_t)(DSH_PLL_MUL - 2u) << RCC_CFGR_PLLMULL_Pos);
    } else {
        cfgr |= ((uint32_t)(DSH_HSI_MUL - 2u) << RCC_CFGR_PLLMULL_Pos);
    }
    RCC->CFGR = cfgr;

    RCC->CR |= RCC_CR_PLLON;
    spin = 0u;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0u) && (spin < 100000u)) { spin++; }
    cfgr = RCC->CFGR;
    cfgr = (cfgr & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    RCC->CFGR = cfgr;
    spin = 0u;
    while (((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) && (spin < 100000u)) { spin++; }

    SystemCoreClockUpdate();
}

static void delay_ms(uint32_t ms)
{
    /* 不再借用 SysTick：早先版本会关掉 SysTick 再等 COUNTFLAG，
       一旦被打断（掉电/复位/嵌套）就再也恢复不了，表现为 g_ms 冻结。
       改成纯忙等：@72 MHz 每次迭代约 4 周期，18000 次 ≈ 1 ms。 */
    while (ms-- > 0u) {
        for (volatile uint32_t i = 0u; i < 18000u; i++) { }
    }
}

/* 1 ms 时基 */
static void tick_init(void)
{
    SysTick->CTRL = 0u;
    SysTick->LOAD = (uint32_t)(SystemCoreClock / 1000u) - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void) { g_ms++; }

/* ======================= 串口 ======================= */
/* USART1: APB2=72MHz, 9600  -> BRR = 72000000/(16*9600) = 468.75 -> 468<<4|12 */
#define BRR_USART1_9600   0x1D4Cu
/* USART3: APB1=36MHz, 115200 -> 36e6/(16*115200)=19.53 -> 19<<4|8 */
#define BRR_USART3_115200 0x138u

static void uart1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;

    /* PA9 = AF 推挽 50MHz */
    GPIOA->CRH &= ~(GPIO_CRH_MODE9 | GPIO_CRH_CNF9);
    GPIOA->CRH |= GPIO_CRH_MODE9_0 | GPIO_CRH_MODE9_1 | GPIO_CRH_CNF9_1;
    /* PA10 = 浮空输入 */
    GPIOA->CRH &= ~(GPIO_CRH_MODE10 | GPIO_CRH_CNF10);
    GPIOA->CRH |= GPIO_CRH_CNF10_0;

    USART1->BRR = BRR_USART1_9600;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_EnableIRQ(USART1_IRQn);
}

/* ===== 视觉帧解析：硬件 USART3 与软�?RX 共用 ===== */
static void vis_feed(uint8_t b)
{
    static uint8_t st = 0u;
    static uint8_t buf[8];
    static uint8_t n = 0u;

    switch (st) {
    case 0: if (b == 0xAAu) { st = 1u; } break;
    case 1: st = (b == 0x55u) ? 2u : 0u; n = 0u; break;
    case 2:
        buf[n++] = b;
        if (n >= 8u) {
            uint8_t x = (uint8_t)(0xAAu ^ 0x55u); uint8_t i;
            uint8_t oldok = 0u;
            /* 旧 8 字节帧兼容：e(2) conf ev seq xor，后跟下一帧 AA 55 */
            if (buf[6] == 0xAAu && buf[7] == 0x55u) {
                uint8_t y = (uint8_t)(0xAAu ^ 0x55u);
                for (i = 0; i < 5u; i++) { y ^= buf[i]; }
                oldok = 2u;                       /* 命中旧帧头：不再尝试新帧解析 */
                if (y == buf[5]) {
                    g_vis_e = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
                    g_vis_conf = buf[2]; g_vis_ev = buf[3];
                    g_vis_ang = 0u; g_vis_dir = 0u;
                    g_vis_seq = buf[4]; g_vis_ms = g_ms; g_vis_frames++;
                    oldok = 1u;
                }
            }
            if (oldok == 0u) {
                for (i = 0; i < 7u; i++) { x ^= buf[i]; }
                if (x == buf[7]) {
                    g_vis_e = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
                    g_vis_conf = buf[2]; g_vis_ev = buf[3];
                    g_vis_ang = buf[4]; g_vis_dir = buf[5];
                    g_vis_seq = buf[6]; g_vis_ms = g_ms; g_vis_frames++;
                } else { g_vis_bads++; }
            }
            st = 0u; n = 0u;
        }
        break;
    default: st = 0u; break;
    }
}

/* ===== ????:??? USART3(PB11,115200 8N1)===== */
/* 2026-12-10:?? PB10 ??????(???????,????? 2 ms/?)?
 * ?? TX ? PB11(USART3_RX),?? USART3 ????,? vis_feed()? */
static void vis_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ????????????????(1 ms = 72000 ??) */
static void vis_pump(uint32_t cycles)
{
    delay_ms(cycles / 72000u);
}
static void odom_update(void);   static void uart3_init(void)
{
    /* ?? USART3 RX = PB11(????),115200 8N1;PB10 ???? */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    /* PB11 = ????(CNF=10 ????;CNF=11 ?????,???????,??? USART3 RX) */
    GPIOB->CRH &= ~(GPIO_CRH_MODE11 | GPIO_CRH_CNF11);
    GPIOB->CRH |= GPIO_CRH_CNF11_1;
    GPIOB->BSRR = GPIO_BSRR_BS11;

    USART3->BRR = BRR_USART3_115200;
    USART3->CR1 = USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_EnableIRQ(USART3_IRQn);

    vis_dwt_init();
}
static void u1_putc(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0u) { }
    USART1->DR = (uint8_t)c;
}

static void u1_puts(const char *s)
{
    while (*s != '\0') { u1_putc(*s++); }
}

static void u1_putu(uint32_t v)
{
    char buf[12];
    int i = 0;
    if (v == 0u) { u1_putc('0'); return; }
    while (v > 0u && i < 12) { buf[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i > 0) { u1_putc(buf[--i]); }
}

static void u1_puti(int32_t v)
{
    if (v < 0) { u1_putc('-'); u1_putu((uint32_t)(-v)); }
    else { u1_putu((uint32_t)v); }
}

/* ======================= 电机 ======================= */
#define AIN1_BIT 6u
#define AIN2_BIT 5u
#define BIN1_BIT 7u
#define BIN2_BIT 8u

static void motor_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    /* PB5/PB6/PB7 推挽输出 50MHz（CRL�?*/
    GPIOB->CRL &= ~(GPIO_CRL_MODE5 | GPIO_CRL_CNF5 | GPIO_CRL_MODE6 | GPIO_CRL_CNF6 |
                    GPIO_CRL_MODE7 | GPIO_CRL_CNF7);
    GPIOB->CRL |= (GPIO_CRL_MODE5 | GPIO_CRL_MODE6 | GPIO_CRL_MODE7);
    /* PB8 推挽输出 50MHz（CRH�?*/
    GPIOB->CRH &= ~(GPIO_CRH_MODE8 | GPIO_CRH_CNF8);
    GPIOB->CRH |= GPIO_CRH_MODE8;

    /* PA6/PA7 = AF 推挽 */
    GPIOA->CRL &= ~(GPIO_CRL_MODE6 | GPIO_CRL_CNF6 | GPIO_CRL_MODE7 | GPIO_CRL_CNF7);
    GPIOA->CRL |= (GPIO_CRL_MODE6 | GPIO_CRL_MODE7 | GPIO_CRL_CNF6_1 | GPIO_CRL_CNF7_1);

    /* TIM3: 1 kHz PWM */
    TIM3->PSC = 71u;
    TIM3->ARR = 999u;
    TIM3->CCR1 = 0u;
    TIM3->CCR2 = 0u;
    TIM3->CCMR1 = (6u << 4) | (6u << 12);   /* CH1/CH2 PWM1 */
    TIM3->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->CR1  |= TIM_CR1_ARPE;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1  |= TIM_CR1_CEN;

    /* 方向脚全部拉�?= 短路刹车 */
    GPIOB->BRR = (1u << AIN1_BIT) | (1u << AIN2_BIT) | (1u << BIN1_BIT) | (1u << BIN2_BIT);
}

/* 单侧短接制动：IN1=IN2=1 -> 绕组短路，立即制动 */
static void motor_brake_side(int right)
{
    if (right) {
        TIM3->CCR1 = 0u;
        GPIOB->BSRR = (1u << BIN1_BIT) | (1u << BIN2_BIT);
    } else {
        TIM3->CCR2 = 0u;
        GPIOB->BSRR = (1u << AIN1_BIT) | (1u << AIN2_BIT);
    }
}

static void motor_brake(void)
{
    /* TB6612: IN1=IN2=1 才是 short brake；IN1=IN2=0 是滑行 */
    TIM3->CCR1 = 0u;
    TIM3->CCR2 = 0u;
    GPIOB->BSRR = (1u << AIN1_BIT) | (1u << AIN2_BIT) | (1u << BIN1_BIT) | (1u << BIN2_BIT);
}

/* 带差速的驱动：base 自适应降到 999-|steer|，保证外轮不饱和、差速不被腰斩 */
static void motor_drive(int32_t base, int32_t steer);

/* 左右轮速度�?1000..1000，正 = 前进 */
static void motor_set(int32_t left, int32_t right)
{
    if (left >  1000) { left =  1000; }
    if (left < -1000) { left = -1000; }
    if (right >  1000) { right =  1000; }
    if (right < -1000) { right = -1000; }

#if LEFT_INVERT
    left = -left;
#endif
#if RIGHT_INVERT
    right = -right;
#endif

    /* 左轮（A 路） */
    if (left >= 0) {
        GPIOB->BSRR = (1u << AIN1_BIT);
        GPIOB->BRR  = (1u << AIN2_BIT);
        TIM3->CCR2 = (uint16_t)(left);
    } else {
        GPIOB->BSRR = (1u << AIN2_BIT);
        GPIOB->BRR  = (1u << AIN1_BIT);
        TIM3->CCR2 = (uint16_t)(-left);
    }

    /* 右轮（B 路） */
    if (right >= 0) {
        GPIOB->BSRR = (1u << BIN1_BIT);
        GPIOB->BRR  = (1u << BIN2_BIT);
        TIM3->CCR1 = (uint16_t)(right);
    } else {
        GPIOB->BSRR = (1u << BIN2_BIT);
        GPIOB->BRR  = (1u << BIN1_BIT);
        TIM3->CCR1 = (uint16_t)(-right);
    }
}

/* 差速驱动：外轮上限 999，必要时自动降 base，差速量保持 2*steer */
static void motor_drive(int32_t base, int32_t steer)
{
    int32_t a;
    if (steer >  999) { steer =  999; }
    if (steer < -999) { steer = -999; }
    a = (steer < 0) ? -steer : steer;
    if (base > 999 - a) { base = 999 - a; }
    if (base < 0) { base = 0; }
    motor_set(base + steer, base - steer);
}

/* ======================= 编码�?======================= */
static void enc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* 释放 PA15/PB3：SWJ_CFG=010（关 JTAG �?SWD），TIM2_REMAP=01 */
    AFIO->MAPR = (AFIO->MAPR & ~((7u << 24) | (3u << 8))) | (2u << 24) | (1u << 8);

    /* PA15 / PB3 / PB0 / PB1 = 浮空输入 */
    GPIOA->CRH &= ~(GPIO_CRH_MODE15 | GPIO_CRH_CNF15);
    GPIOA->CRH |= GPIO_CRH_CNF15_0;
    GPIOB->CRL &= ~(GPIO_CRL_MODE3 | GPIO_CRL_CNF3 | GPIO_CRL_MODE0 | GPIO_CRL_CNF0 |
                    GPIO_CRL_MODE1 | GPIO_CRL_CNF1);
    GPIOB->CRL |= (GPIO_CRL_CNF3_0 | GPIO_CRL_CNF0_0 | GPIO_CRL_CNF1_0);

    /* TIM2 编码器模�?3（CH1/CH2 都数�?*/
    TIM2->PSC = 0u;
    TIM2->ARR = 0xFFFFu;
    TIM2->CCMR1 = (1u << 0) | (1u << 8);
    TIM2->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM2->SMCR  = (3u << 0);
    TIM2->EGR   = TIM_EGR_UG;
    TIM2->CNT   = 0u;
    TIM2->CR1  |= TIM_CR1_CEN;

    /* 右编码器 EXTI0/EXTI1 */
    AFIO->EXTICR[0] = (AFIO->EXTICR[0] & ~0x00FFu) | 0x0011u;
    EXTI->IMR  |= 0x0003u;
    EXTI->RTSR |= 0x0003u;
    EXTI->FTSR |= 0x0003u;
    g_enc_right_state = (uint8_t)(((GPIOB->IDR & 1u) << 1) | ((GPIOB->IDR >> 1) & 1u));
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

static const int8_t quad_tab[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static void enc_right_step(void)
{
    uint8_t a = (uint8_t)((GPIOB->IDR >> 0) & 1u);
    uint8_t b = (uint8_t)((GPIOB->IDR >> 1) & 1u);
    uint8_t s = (uint8_t)((b << 1) | a);
    int8_t d = quad_tab[(g_enc_right_state << 2) | s];
    if (d == 0 && s != g_enc_right_state) { g_enc_bads++; }
    g_enc_right += d;
    g_enc_right_state = s;
}

void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & 0x0001u) != 0u) { EXTI->PR = 0x0001u; enc_right_step(); }
}

void EXTI1_IRQHandler(void)
{
    if ((EXTI->PR & 0x0002u) != 0u) { EXTI->PR = 0x0002u; enc_right_step(); }
}

static int32_t enc_left_raw(void)
{
    /* TIM2->CNT 只有 16 位：24.3 cm 就回绕一次，转弯里一次就吃过这个亏（转角 103°）�?       这里用「短差值累加」扩�?32 位，调用间隔远小于一次回绕（1 ms 级）即安全�?*/
    static uint16_t last = 0u;
    static int32_t  acc  = 0;
    static uint8_t  started = 0u;
    uint16_t c = (uint16_t)TIM2->CNT;

    if (!started) { last = c; started = 1u; return 0; }
    acc += (int32_t)(int16_t)(c - last);
    last = c;
    return acc;
}

/* 左右行程（有符号，cm，前进为正） */
static float enc_left_cm(void)  { return -(float)enc_left_raw()  / ENC_PER_CM; }
static float enc_right_cm(void) { return -(float)g_enc_right     / ENC_PER_CM; }

/* ======= 绕内轮原地转：外轮恒速 + 内轮短接制动，按外轮弧长到位 ======= */
#define PIVOT_SPEED     999
#define PIVOT_GAIN_PCT  100
#define PIVOT_CNT_PER_DEG  ((WHEEL_BASE_CM) * 0.0174532925f * (float)ENC_PER_CM)

static uint8_t pivot_turn(int right, int16_t deg)
{
    float target, travel, l0s, r0s;
    uint32_t t0;
    int32_t outer;
    uint8_t ok = 0u;

    if (deg < 0) { deg = -deg; }
    if (deg > 180) { deg = 180; }
    target = (float)deg * PIVOT_CNT_PER_DEG * ((float)PIVOT_GAIN_PCT / 100.0f);
    if (target < 1.0f) { return 1u; }

    outer = (int32_t)PIVOT_SPEED;
    l0s = enc_left_cm(); r0s = enc_right_cm(); t0 = g_ms;

    for (;;) {
        if (right) {
            motor_set(outer, 0);
            motor_brake_side(1);
            travel = (l0s - enc_left_cm()) * (float)ENC_PER_CM;   /* 前进=正 */
        } else {
            motor_set(0, outer);
            motor_brake_side(0);
            travel = (r0s - enc_right_cm()) * (float)ENC_PER_CM;
        }
        odom_update();
        vis_pump(72000u);
        if (travel >= target) { ok = 1u; break; }
        if ((uint32_t)(g_ms - t0) > 2000u) { break; }
        delay_ms(1u);
    }
    motor_brake();
    delay_ms(30u);
    return ok;
}

/* ======================= 灰度 ======================= */
void delay_us_short(void);

static void gray_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_ADC1EN;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;

    /* PA4/PA5（CRL）、PA8（CRH）推挽输�?*/
    GPIOA->CRL &= ~(GPIO_CRL_MODE4 | GPIO_CRL_CNF4 | GPIO_CRL_MODE5 | GPIO_CRL_CNF5);
    GPIOA->CRL |= (GPIO_CRL_MODE4 | GPIO_CRL_MODE4_0 | GPIO_CRL_MODE5 | GPIO_CRL_MODE5_0);
    GPIOA->CRH &= ~(GPIO_CRH_MODE8 | GPIO_CRH_CNF8);
    GPIOA->CRH |= (GPIO_CRH_MODE8 | GPIO_CRH_MODE8_0);
    /* PA3 模拟输入 */
    GPIOA->CRL &= ~(GPIO_CRL_MODE3 | GPIO_CRL_CNF3);

    ADC1->SMPR2 = (7u << 9);          /* 通道 3 最长采�?*/
    ADC1->CR2 = ADC_CR2_ADON | (7u << 17) | ADC_CR2_EXTTRIG;
    delay_ms(10);
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_RSTCAL;
    delay_ms(5);
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_CAL;
    delay_ms(5);
    /* calibration clears EXTSEL/EXTTRIG: restore trigger and channel */
    ADC1->CR2 = ADC_CR2_ADON | (7u << 17) | ADC_CR2_EXTTRIG;
    ADC1->SQR1 = 0u;
    ADC1->SQR3 = 3u;                 /* channel 3 = PA3 */
}

static void delay_60us(void)
{
    for (volatile uint16_t i = 0; i < 900u; i++) { }   /* ~60us @72MHz */
}

/* clone MCU: SWSTART alone does not start conversion; EOC is unreliable. */
static uint16_t adc_read(void)
{
    ADC1->CR2 |= (7u << 17) | ADC_CR2_EXTTRIG;   /* EXTSEL = SWSTART */
    ADC1->CR2 |= ADC_CR2_SWSTART;
    delay_60us();
    return (uint16_t)(ADC1->DR & 0x0FFFu);
}

static uint16_t gray_read(uint8_t ch)
{
    GPIOA->BRR = (1u << 4) | (1u << 5) | (1u << 8);
    if ((ch & 1u) != 0u) { GPIOA->BSRR = (1u << 4); }
    if ((ch & 2u) != 0u) { GPIOA->BSRR = (1u << 5); }
    if ((ch & 4u) != 0u) { GPIOA->BSRR = (1u << 8); }
    delay_us_short();
    return adc_read();
}

/* 小延时（�? µs @72MHz�?*/
void delay_us_short(void)
{
    for (volatile uint8_t i = 0; i < 40; i++) { }
}

/* 归一化成 0..1000 的白度，并求质心 */
static int32_t g_sumw = 0;

/* 2026-12-12: cluster-based line tracking (analog_route style).
 * Whiteness per channel, "on" = w >= LINE_TH; contiguous on-channels form a
 * cluster; follow the cluster whose centre is nearest the previous centre.
 * e is in +-35 (channel weight table); lost = no channel on the line. */
#define LINE_TH 300

static uint8_t g_non = 0;        /* on-channels in the chosen cluster */
static int16_t g_cx10 = 0;       /* last cluster centre, 0.1 units */
static const int16_t GRAY_W[8] = { -35, -25, -15, -5, 5, 15, 25, 35 };

static int32_t gray_w_ch(uint8_t i, uint16_t raw)
{
    int32_t lo = (int32_t)g_gray_min[i];
    int32_t hi = (int32_t)g_gray_max[i];
    int32_t span = hi - lo;
    int32_t w;
    if (span >= 300) {
        w = ((int32_t)raw - lo) * 1000 / span;
        if (g_gray_pol == 0u) { w = 1000 - w; }
    } else if (g_gray_pol == 0u) {
        w = ((int32_t)3830 - (int32_t)raw) * 1000 / 3600;
    } else {
        w = ((int32_t)raw - 230) * 1000 / 3600;
    }
    if (w < 0) { w = 0; }
    if (w > 1000) { w = 1000; }
    return w;
}

static uint8_t gray_line_seen(uint16_t raw[8])
{
    uint8_t i;
    {
        uint8_t n = 0u;
        int32_t mx = 0;
        for (i = 0u; i < 8u; i++) {
            int32_t w = gray_w_ch(i, raw[i]);
            if (w >= LINE_TH) { n++; }
            if (w > mx) { mx = w; }
        }
        if (mx >= 600) { return 1u; }
        return (n >= 2u) ? 1u : 0u;
    }
}

static int16_t gray_calc(uint16_t raw[8])
{
    int32_t w[8];
    uint8_t on[8];
    uint8_t i;
    uint8_t have = 0u;
    uint8_t lo = 0u, hi = 0u, best_lo = 0u, best_hi = 0u;
    int32_t best_d = 0x7FFFFFFF;
    int32_t sum = 0, s2 = 0, c10;

    for (i = 0u; i < 8u; i++) {
        w[i]  = gray_w_ch(i, raw[i]);
        on[i] = (w[i] >= LINE_TH) ? 1u : 0u;
    }
    i = 0u;
    while (i < 8u) {
        if (on[i] == 0u) { i++; continue; }
        lo = i;
        while (i < 8u && on[i] != 0u) { i++; }
        hi = (uint8_t)(i - 1u);
        c10 = ((int32_t)GRAY_W[lo] + (int32_t)GRAY_W[hi]) * 5;
        {
            int32_t d = c10 - (int32_t)g_cx10;
            if (d < 0) { d = -d; }
            if (d < best_d) { best_d = d; best_lo = lo; best_hi = hi; have = 1u; }
        }
    }
    if (have == 0u) {
        g_lost = 1u; g_sumw = 0; g_non = 0u;
        return g_e;
    }
    g_lost = 0u;
    for (i = best_lo; i <= best_hi; i++) {
        sum += w[i];
        s2  += w[i] * GRAY_W[i];
    }
    g_sumw = sum;
    g_non  = (uint8_t)(best_hi - best_lo + 1u);
    if (sum <= 0) {
        g_e = 0;
        g_cx10 = (int16_t)(((int32_t)GRAY_W[best_lo] + (int32_t)GRAY_W[best_hi]) * 5);
        return g_e;
    }
    g_e = (int16_t)(s2 / sum);
    g_cx10 = (int16_t)(s2 * 10 / sum);
    return g_e;
}

static void gray_scan(uint16_t raw[8])
{
    uint8_t i;
    for (i = 0; i < 8u; i++) { raw[i] = gray_read(i); }
    if (g_gray_seeded == 0u) {
        for (i = 0; i < 8u; i++) { g_gray_min[i] = raw[i]; g_gray_max[i] = raw[i]; }
        g_gray_seeded = 1u;
    } else {
        for (i = 0; i < 8u; i++) {
            uint16_t r = raw[i];
            if (r < g_gray_min[i]) { g_gray_min[i] = r; }
            if (r > g_gray_max[i]) { g_gray_max[i] = r; }
        }
    }
}
/* ======================= 串口指令 ======================= */
static char  g_cmd[48];
static uint8_t g_cmd_len = 0;
static volatile uint8_t g_cmd_ready = 0;

void USART1_IRQHandler(void)
{
    if ((USART1->SR & USART_SR_RXNE) != 0u) {
        char c = (char)(USART1->DR & 0xFFu);
        if (c == '\r' || c == '\n') {
            if (g_cmd_len > 0u) { g_cmd[g_cmd_len] = '\0'; g_cmd_ready = 1u; }
        } else if (g_cmd_len < 47u) {
            g_cmd[g_cmd_len++] = c;
        }
    }
    if ((USART1->SR & USART_SR_ORE) != 0u) { (void)USART1->DR; }
}

/* 视觉帧：AA 55 | e(int16 LE) | conf | event | seq | XOR(�?) */
void USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    uint8_t b = (uint8_t)(USART3->DR & 0xFFu);
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u &&
        (sr & (USART_SR_FE | USART_SR_NE)) == 0u) { vis_feed(b); }
}

static void cmd_help(void)
{
    u1_puts("\r\n=== final_v1 ===\r\n");
    u1_puts(" g        go (track at base speed)\r\n");
    u1_puts(" s        stop\r\n");
    u1_puts(" c        gray watch (any key stops)\r\n");
    u1_puts(" k        calibrate gray (run over white then black)\r\n");
    u1_puts(" t <deg> <mode 0/1/2>  differential turn test\r\n");
    u1_puts(" p <kp|kd|base|steer> <val>\r\n");
    u1_puts(" e        count encoders 1s\r\n");
    u1_puts(" v        vision frame counter\r\n");
    u1_puts(" ?        this help\r\n");
}

static void cmd_gray_watch(void)
{
    motor_brake();
    uint16_t raw[8];
    u1_puts("gray watch: send any cmd to stop\r\n");
    while (g_cmd_ready == 0u) {
        uint8_t i;
        gray_scan(raw);
        u1_puts("w:");
        for (i = 0; i < 8u; i++) { u1_putc(' '); u1_putu(raw[i]); }
        u1_puts("  e="); u1_puti(gray_calc(raw));
        u1_puts(g_lost ? " LOST\r\n" : " ok\r\n");
        delay_ms(200u);
    }
}

static void cmd_calibrate(void)
{
    motor_brake();
    uint16_t raw[8];
    uint8_t i;
    int32_t k;

    for (i = 0; i < 8u; i++) { g_gray_min[i] = 4095u; g_gray_max[i] = 0u; }
    g_gray_seeded = 0u;
    u1_puts("calib: sweep the sensors over WHITE for 3s...\r\n");
    for (k = 0; k < 60; k++) {
        gray_scan(raw);
        for (i = 0; i < 8u; i++) {
            if (raw[i] < g_gray_min[i]) { g_gray_min[i] = raw[i]; }
            if (raw[i] > g_gray_max[i]) { g_gray_max[i] = raw[i]; }
        }
        delay_ms(50u);
    }
    u1_puts("calib: now over BLACK for 3s...\r\n");
    for (k = 0; k < 60; k++) {
        gray_scan(raw);
        for (i = 0; i < 8u; i++) {
            if (raw[i] < g_gray_min[i]) { g_gray_min[i] = raw[i]; }
            if (raw[i] > g_gray_max[i]) { g_gray_max[i] = raw[i]; }
        }
        delay_ms(50u);
    }
    u1_puts("calib done: min/max\r\n");
    for (i = 0; i < 8u; i++) {
        u1_putc(' '); u1_putu(g_gray_min[i]); u1_putc('/'); u1_putu(g_gray_max[i]);
    }
    u1_puts("\r\n");
}
/* ======================= 决赛：可调参�?+ 掉电保存 ======================= */

#define PARAM_MAGIC     0x46494E33u           /* "FIN1" */
#define PARAM_ADDR    0x0800FC00u           /* 64KB 芯片的最后一�?1KB */

typedef struct {
    uint32_t magic;
    int16_t  cruise;        /* 直道巡航 PWM */
    int16_t  slow;          /* 元素�?*/
    int16_t  creep;         /* 丢线搜索 */
    int16_t  kp10;          /* KP*10 */
    int16_t  kd10;          /* KD*10 */
    int16_t  ki10;          /* KI*10 */
    int16_t  i_lim;         /* integral clamp */
    int16_t  steer_max;
    int16_t  vis_min;       /* 视觉置信度下�?*/
    int16_t  vis_to;        /* 视觉超时 ms */
    int16_t  vis_gain;      /* 视觉权重 0..100 */
    int16_t  cell_cm;       /* 九宫格边�?*/
    uint8_t  grid_n;        /* 抽签格数 */
    uint8_t  grid_cells[6]; /* 1..9 */
    uint8_t  fork;          /* 0 �?1 �?2 �?*/
    uint8_t  island;        /* +1 右岛  -1 左岛 */
    uint8_t  tmode;         /* 0 STOP 1 HALF 2 REV */
    uint8_t  mirror;        /* 1 = 镜像赛道 */
    uint8_t  circdir;       /* 0 顺时针绕�? 1 逆时�?*/
    uint8_t  exit_node;     /* 九宫格出口节�?0..15 */
    int16_t  eft;           /* 三叉口到入格点的直线距离 cm */
    uint8_t  in45;          /* 0 �?1 �?45 2 �?45 (入格) */
    uint8_t  out45;         /* 同上（出格） */
    uint8_t  grid_row, grid_col, grid_head;  /* 入网格时的位置与朝向 */
    uint16_t crc;
} Params;

static Params g_p;

static uint16_t p_crc(const Params *p)
{
    const uint8_t *b = (const uint8_t *)p;
    uint16_t s = 0x5A5Au;
    uint16_t i;
    for (i = 0; i + 2u < (uint16_t)sizeof(Params); i++) { s = (uint16_t)(s * 31u + b[i]); }
    return s;
}

static void p_default(void)
{
    g_p.magic = PARAM_MAGIC;
    g_p.cruise = 999;
    g_p.slow = 700;
    g_p.creep = 300;
    g_p.kp10 = 55;              /* analog_route KP = 5.5 */
    g_p.kd10 = 70;              /* analog_route KD = 7.0 */
    g_p.ki10 = 0;               /* analog_route: pure PD, no integral */
    g_p.i_lim = 60;
    g_p.steer_max = 400;        /* analog_route STEER_MAX = 400 */
    g_p.vis_min = 30;
    g_p.vis_to = 150;
    g_p.vis_gain = 0;      /* v25: gray primary, vision only events */
    g_p.cell_cm = 40;
    g_p.grid_n = 0;
    g_p.fork = 1;
    g_p.island = 1;
    g_p.tmode = 1;
    g_p.mirror = 0;
    g_p.circdir = 0;
    g_p.exit_node = 15u;   /* 九号格的�?(3,3) */
    g_p.eft = 60;
    g_p.in45 = 1u;
    g_p.out45 = 1u;
    g_p.grid_row = 0u;    /* 入口 = 一号格的角 (0,0) */
    g_p.grid_col = 0u;
    g_p.grid_head = 0u;
    g_p.crc = 0u;
    g_p.crc = p_crc(&g_p);
}

static void flash_write_params(void)
{
    const uint16_t *src = (const uint16_t *)&g_p;
    uint16_t n = (uint16_t)(sizeof(Params) / 2u);
    uint16_t i;

    RCC->AHBENR |= RCC_AHBENR_FLITFEN;
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) { }

    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = PARAM_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) { }
    FLASH->CR &= ~FLASH_CR_PER;

    FLASH->CR |= FLASH_CR_PG;
    for (i = 0; i < n; i++) {
        *(volatile uint16_t *)(PARAM_ADDR + i * 2u) = src[i];
        while ((FLASH->SR & FLASH_SR_BSY) != 0u) { }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->CR |= FLASH_CR_LOCK;
}

static uint8_t param_load(void)
{
    const Params *p = (const Params *)PARAM_ADDR;
    if (p->magic != PARAM_MAGIC) { return 0u; }
    if (p->crc != p_crc(p)) { return 0u; }
    g_p = *p;
    return 1u;
}

/* ======================= 视觉 / 灰度 融合 ======================= */

#ifndef SRC_VISION
#define AUTO_RUN 1        /* 1 = �ϵ� 3 ����Զ���ʼѭ�� */
    #define SRC_VISION 0      /* v25: 0 = gray primary + vision events/fallback */
#endif

static uint8_t vis_fresh(void)
{
    if (g_vis_frames == 0u) { return 0u; }
    if ((uint32_t)(g_ms - g_vis_ms) > (uint32_t)g_p.vis_to) { return 0u; }
    return 1u;
}

static uint8_t vis_ok(void)
{
    if (!vis_fresh()) { return 0u; }
    if (g_vis_ev != 0u) { return 0u; }
    return 1u;
}

#if SRC_VISION
static int16_t fuse_e(uint8_t *lost_out, int32_t *sumw_out)
{
    if (sumw_out != 0) { *sumw_out = 0; }
    if (!vis_fresh()) { *lost_out = 1u; return 0; }
    *lost_out = 0u;
    if (g_vis_conf == 0u) { return 0; }
    return g_vis_e;
}
#else
static int16_t fuse_e(uint8_t *lost_out, int32_t *sumw_out)
{
    uint16_t raw[8];
    int16_t e;
    int32_t sumw = g_sumw;

    gray_scan(raw);
    e = gray_calc(raw);
    sumw = g_sumw;
    if (sumw_out != 0) { *sumw_out = sumw; }

    if (g_lost) { *lost_out = 1u; return 0; }
    *lost_out = 0u;
    return e;
}
#endif

/* ======================= 差速转弯（带方�?+ 斜坡�?======================= */

/* deg > 0 右转，deg < 0 左转；mode: 0 STOP 1 HALF 2 REV */
static float g_turn_dl = 0.0f, g_turn_deg = 0.0f;
static int32_t g_turn_it = 0;
static uint8_t  g_turn_cut = 0u;  /* 转弯被超时截断 */
static uint8_t  g_grid_fail = 0u; /* 九宫格位姿不可信 */

static uint8_t name_is(const char *a, const char *b)
{
    uint8_t i = 0u;
    while (b[i] != '\0') { if (a[i] != b[i]) { return 0u; } i++; }
    return (a[i] == '\0') ? 1u : 0u;
}

static uint8_t turn_moved(uint8_t mode, float al, float ar, uint32_t el)
{
    if (mode != 1u) { return (al > 0.3f || ar > 0.3f) ? 1u : 0u; }
    if (al > 0.3f && ar > 0.3f) { return 1u; }
    if (el > 300u && (al > 0.3f || ar > 0.3f)) { return 1u; }   /* 内轮被拖住 */
    return 0u;
}

static int8_t turn_go(float deg, uint8_t mode)
{
    uint8_t  right = (deg > 0.0f) ? 1u : 0u;
    float    adeg = (deg < 0.0f) ? -deg : deg;
    float    target;
    int32_t  outer, inner;
    float    l0, r0;
    uint32_t t0;
    uint32_t tmax;
    int32_t  i;

    g_turn_cut = 0u;
    if (adeg < 1.0f) { return 0; }
    target = adeg * TURN_CNT_PER_DEG / ENC_PER_CM;

    outer = (int32_t)g_p.creep;
    /* creep=300 起不动：实测左轮只走 1.3 cm 而右�?19.9 cm，抬�?550 */
    if (outer < 550) { outer = 550; }
    inner = (mode == 1u) ? (outer * 3 / 10) : ((mode == 2u) ? -outer : 0);
    /* 2026-12-08: 内轮 1/2 -> 3/10（R 19.2 -> 11.9 cm）；380 下限取消，内轮低于静摩擦自然停住 */

    l0 = enc_left_cm();
    r0 = enc_right_cm();
    t0 = g_ms;
    /* 时限随角度缩放：mode2(反转) 更快，mode0/1 慢 */
    tmax = 600u + (uint32_t)(adeg * ((mode == 2u) ? 10.0f : 22.0f));

    /* 起步助力：地面静摩擦大，先给 120 ms 高占空把�?�?起来再降�?creep */
    {
    /* smooth: HALF + TURN_SOFT -> keep moving, no kick */
    if (TURN_SOFT && (mode == 1u)) {
        l0 = enc_left_cm();
        r0 = enc_right_cm();
    } else {
        int32_t ko = outer * 2, ki = inner * 2;
        motor_brake();
        delay_ms(20);
        if (ko > 850) { ko = 850; }
        if (ki > 700) { ki = 700; }
        if (ki < 0) { ki = 0; }
        if (right) { motor_set(ko, ki); } else { motor_set(ki, ko); }
        delay_ms(120);
        l0 = enc_left_cm();
        r0 = enc_right_cm();
    }
    }

    for (i = 0; i < 8000; i++) {
        float dl_l = enc_left_cm() - l0;
        float dl_r = enc_right_cm() - r0;
        float dl = dl_l - dl_r;
        float al = (dl_l < 0.0f) ? -dl_l : dl_l;
        float ar = (dl_r < 0.0f) ? -dl_r : dl_r;

        /* 两轮都真的动了才准判完（�?HALF 档要求两轮都动；STOP/REV 档内轮本来就停） */
        if (turn_moved(mode, al, ar, (uint32_t)(g_ms - t0))) {
            /* 前进口径�?enc_*_cm 都是负的：右转时左轮(�?走得�?-> dl 为负 */
            if (right) { if (-dl >= target) { break; } }
            else       { if (dl >= target) { break; } }
        }

        if ((uint32_t)(g_ms - t0) > tmax) { g_turn_cut = 1u; break; }
        if (right) { motor_set(outer, inner); }
        else       { motor_set(inner, outer); }
        odom_update();
        vis_pump(72000u);
        delay_ms(1);
    }

    motor_brake();
    delay_ms(6);

    g_turn_it  = i;
    g_turn_dl  = (enc_left_cm() - l0) - (enc_right_cm() - r0);
    g_turn_deg = -g_turn_dl * ENC_PER_CM / TURN_CNT_PER_DEG;   /* dl<0=右转，取反使右转为正 */
    return 0;
}
/* ======================= 九宫�?======================= */

/*
 * 模型�?x4 节点阵（0..3 x 0..3），节点之间�?1 格长的边�? �?�?是节点围成的方块�? * 车始终站在节点上�?绕格一�? = 围绕某个方块�?4 条边 + 4 �?90°，绕完位姿不变�? * 目标�?1..9（左上起行优先）：先 BFS 到该格最近的角节点，再绕�? * �?代码里没�?情况�?，只�?动作"�?BFS"，任何组合都不需要改代码�? */

static float    g_dist;                /* 前向声明（定义在 st_track 区） */
static int8_t   find_line(void);       /* 前向声明 */

static uint8_t g_row = 3u, g_col = 0u, g_head = 0u;   /* 节点�?�?0..3, �?0N1E2S3W */
static float   g_node_blk = 0.0f;      /* 低于此里程不再认节点（防横带连触发） */

static uint8_t node_id(uint8_t r, uint8_t c)
{
    return (uint8_t)((r << 2) | c);
}

/* 节点到达：纯视觉看横带；里程只做去抖与兜�?*/
static float g_od_l = 0.0f, g_od_r = 0.0f;

/* 里程累加：主循环与九宫格阻塞循环共用一个状态，避免格内 g_dist 冻结 */
static void odom_update(void)
{
    float dl = enc_left_cm();
    float dr = enc_right_cm();
    float adl = dl - g_od_l;
    float adr = dr - g_od_r;
    g_od_l = dl;
    g_od_r = dr;
    if (adl < 0.0f) { adl = -adl; }
    if (adr < 0.0f) { adr = -adr; }
    g_dist += (adl + adr) * 0.5f;
}

static uint8_t node_ok(float d0, float cell)
{
    if (g_dist < g_node_blk) { return 0u; }
    if (!vis_fresh()) { return 0u; }
    if ((g_dist - d0) < cell * 0.45f) { return 0u; }
    if (g_vis_ev == 4u && (g_dist - d0) >= cell * 0.85f) { return 1u; }
    if (g_vis_ev == 1u && (g_dist - d0) >= cell * 0.90f) { return 1u; }  /* 直角弯角 */
    return 0u;
}

/* 走一条边：PID 跟线，见到节点停�?=节点 1=里程兜底 2=丢线超时 */
static int8_t edge_run(float cell)
{
    float d0 = g_dist;
    float last_e = 0.0f;
    uint32_t t0 = g_ms;
    int32_t base = (int32_t)g_p.slow;
    int8_t rv = 1;
    int32_t i;

    for (i = 0; i < 8000; i++) {
        uint8_t lost;
        int16_t e;
        float ef, d, steer;

        e = fuse_e(&lost, 0);
        if (lost) {
            motor_set(base / 2, base / 2);
        } else {
            ef = (float)e;
    if (ef > -2.5f && ef < 2.5f) { ef = 0.0f; }   /* 死区：±2.5 px 内不打方向 */
            d = ef - last_e;
            if (d > 10.0f) { d = 10.0f; }
            if (d < -10.0f) { d = -10.0f; }
            last_e = ef;
            steer = ((float)g_p.kp10 / 10.0f) * ef + ((float)g_p.kd10 / 10.0f) * d;
            if (steer >  (float)g_p.steer_max) { steer =  (float)g_p.steer_max; }
            if (steer < -(float)g_p.steer_max) { steer = -(float)g_p.steer_max; }
            motor_drive(base, (int32_t)steer);
        }

        odom_update();
        vis_pump(72000u);
        if (node_ok(d0, cell)) { rv = 0; break; }
        if ((g_dist - d0) > cell * 1.02f) { rv = 1; break; }
        if ((uint32_t)(g_ms - t0) > 4500u) { rv = 2; break; }
        delay_ms(1);
    }
    motor_brake();
    delay_ms(25);
    g_node_blk = g_dist + cell * 0.55f;
    return rv;
}

/* 4x4 节点�?BFS：返回路径（不含起点），0 = 到不�?*/
static uint8_t bfs_nodes(uint8_t from, uint8_t to, uint8_t *path)
{
    uint8_t prev[16];
    uint8_t q[16];
    uint8_t qh = 0u, qt = 0u;
    uint8_t i, k, m, n = 0u, cur;
    uint8_t tmp[16];

    for (i = 0u; i < 16u; i++) { prev[i] = 0xFFu; }
    q[qt++] = from; prev[from] = from;
    while (qh < qt) {
        uint8_t u = q[qh++];
        uint8_t r = (uint8_t)(u >> 2);
        uint8_t c = (uint8_t)(u & 3u);
        uint8_t nb[4];
        if (u == to) { break; }
        k = 0u;
        if (r > 0u) { nb[k++] = (uint8_t)(u - 4u); }
        if (r < 3u) { nb[k++] = (uint8_t)(u + 4u); }
        if (c > 0u) { nb[k++] = (uint8_t)(u - 1u); }
        if (c < 3u) { nb[k++] = (uint8_t)(u + 1u); }
        for (i = 0u; i < k; i++) {
            if (prev[nb[i]] == 0xFFu) { prev[nb[i]] = u; q[qt++] = nb[i]; }
        }
    }
    if (prev[to] == 0xFFu) { return 0u; }

    cur = to; m = 0u;
    while (cur != from && m < 16u) { tmp[m++] = cur; cur = prev[cur]; }
    for (i = 0u; i < m; i++) { path[i] = tmp[m - 1u - i]; }
    n = m;
    return n;
}

static void grid_face(uint8_t want)
{
    int8_t d = (int8_t)((want + 4u - g_head) % 4u);
    if (d == 1)      { turn_go( 90.0f, g_p.tmode); }
    else if (d == 3) { turn_go(-90.0f, g_p.tmode); }
    else if (d == 2) {
        turn_go( 90.0f, g_p.tmode);
        if (g_turn_cut) { g_grid_fail = 1u; return; }
        turn_go(90.0f, g_p.tmode);
    }
    if (g_turn_cut) { g_grid_fail = 1u; return; }
    g_head = want;
}

/* 走到相邻节点并更新位�?*/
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
    if (edge_run((float)g_p.cell_cm) == 2) {
        if (!find_line()) { g_grid_fail = 1u; return 1u; }
    }
    g_row = nr;
    g_col = nc;
    return 0u;
}

/* ---- 角节点与状态空间规划（先比格数，再比转弯数；绕�?4 �?3 转） ---- */

static uint8_t corner_of(uint8_t cell, uint8_t idx)
{
    uint8_t r = (uint8_t)((cell - 1u) / 3u);
    uint8_t c = (uint8_t)((cell - 1u) % 3u);
    switch (idx) {
    case 0u:  return node_id(r, c);           /* 左上 TL */
    case 1u:  return node_id(r, c + 1u);      /* 右上 TR */
    case 2u:  return node_id(r + 1u, c + 1u); /* 右下 BR */
    default:  return node_id(r + 1u, c);      /* 左下 BL */
    }
}

/*
 * 两条核心事实（v8 的依据）�? *   1) 绕圈不必�?4 次：从某个角沿着"进圈方向"�?4 条边、只�?3 次就能回�? *      同一个角，出来时朝向正好�?90°。省一次转向�? *   2) 进圈时最多只需 1 �?90°：一个角只有两条边，它们的行进方向互相垂�? *      （差 90°），所以任意到达朝向到"其中一个能直接进圈的方�?最多差 90°�? *      永远不会出现 180° 掉头�? *
 * 状�?= (节点 0..15, 朝向 0N1E2S3W)，共 64 个；代价打包�?legs*64 + turns�? * 比较�?先格数、后转弯�?�? */

#define NST 64u
#define STW(l, t) ((uint16_t)(((uint16_t)(l) << 6) | (uint16_t)(t)))
#define STL(w)    ((uint8_t)((w) >> 6))
#define STT(w)    ((uint8_t)((w) & 63u))
#define W_INF     0xFFFFu

static const uint8_t CWH[4]  = {1u, 2u, 3u, 0u};   /* 顺时针起圈朝�? TL:E TR:S BR:W BL:N */
static const uint8_t CCWH[4] = {2u, 3u, 0u, 1u};   /* 逆时针起圈朝�? TL:S TR:W BR:N BL:E */

volatile uint16_t g_ap_sw = 0u;   /* build_ap 实际扫了几轮 */
static uint8_t g_ap_ok = 0u;      /* 代价表只建一�?*/
static uint16_t g_ap[16][NST][4];   /* [目标][出发状态][到达朝向] -> legs*64+turns�? KB */

static uint8_t turn_n(uint8_t a, uint8_t b)
{
    uint8_t d = (uint8_t)((b + 4u - a) & 3u);
    return (d == 0u) ? 0u : 1u;   /* v10: 180° 也只�?1 次转�?*/
}

static int8_t nbr8(uint8_t n, uint8_t d)
{
    uint8_t r = (uint8_t)(n >> 2), c = (uint8_t)(n & 3u);
    if (d == 0u) { return (r > 0u) ? (int8_t)(n - 4u) : (int8_t)-1; }
    if (d == 1u) { return (c < 3u) ? (int8_t)(n + 1u) : (int8_t)-1; }
    if (d == 2u) { return (r < 3u) ? (int8_t)(n + 4u) : (int8_t)-1; }
    return (c > 0u) ? (int8_t)(n - 1u) : (int8_t)-1;
}

/* 到目标的代价表：反向 Bellman-Ford，一次算�?16 个目�?x 4 种到达朝�?*/
static void build_ap(void)
{
    uint8_t to, s, he, d, it, ch;
    for (to = 0u; to < 16u; to++) {
        for (s = 0u; s < NST; s++) { g_ap[to][s][0] = W_INF; g_ap[to][s][1] = W_INF;
                                     g_ap[to][s][2] = W_INF; g_ap[to][s][3] = W_INF; }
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
                        if (cand < g_ap[to][s][he]) {
                            g_ap[to][s][he] = cand;
                            ch = 1u;
                        }
                    }
                }
            }
            g_ap_sw++;
            if (!ch) { break; }
        }
    }
}

/* 沿代价场走到 dst，并�?want 朝向到达 */
static void goto_state(uint8_t dst, uint8_t want)
{
    uint8_t guard = 0u;
    while (guard++ < 40u) {
        uint8_t cur = node_id(g_row, g_col);
        uint16_t bestw = W_INF;
        uint8_t bd = 0xFFu, d;
        if (cur == dst && g_head == want) { break; }
        for (d = 0u; d < 4u; d++) {
            int8_t nx = nbr8(cur, d);
            uint16_t w;
            if (nx < 0) { continue; }
            w = g_ap[dst][(uint8_t)nx * 4u + d][want];
            if (w == W_INF) { continue; }
            w = (uint16_t)(w + STW(1u, turn_n(g_head, d)));
            if (w < bestw) { bestw = w; bd = d; }
        }
        if (bd == 0xFFu) { break; }
        if (node_step((uint8_t)nbr8(cur, bd)) != 0u) { break; }
    }
}

/* 到某个节点，到达朝向不限 */
static void goto_node(uint8_t dst)
{
    uint8_t he, bh = 0u;
    uint16_t bw = W_INF;
    for (he = 0u; he < 4u; he++) {
        uint16_t w = g_ap[dst][node_id(g_row, g_col) * 4u + g_head][he];
        if (w < bw) { bw = w; bh = he; }
    }
    if (bw != W_INF) { goto_state(dst, bh); }
}

/*
 * 从某个角进圈绕一整圈�? 条边 + 3 次同�?90°，回到同一角，出来朝向�?90°�? * in_head 是到达该角时的朝向；若它不等于两种起圈朝向之一，先�?90° 对齐�? */
static void circle_from(uint8_t corner_idx, uint8_t in_head)
{
    uint8_t dcw  = turn_n(in_head, CWH[corner_idx]);
    uint8_t dccw = turn_n(in_head, CCWH[corner_idx]);
    uint8_t st, cw, i;

    if (dcw <= dccw) { st = CWH[corner_idx];  cw = 1u; }   /* 顺时针，右转 */
    else             { st = CCWH[corner_idx]; cw = 0u; }   /* 逆时针，左转 */

    grid_face(st);
    for (i = 0u; i < 4u; i++) {
        int8_t rv = edge_run((float)g_p.cell_cm);
        if (rv != 0) {
            u1_puts("circle edge "); u1_putu(i);
            u1_puts(rv == 1 ? " dist" : " lost"); u1_puts("\r\n");
        }
        if (rv == 2) { find_line(); }
        if (i < 3u) {
            turn_go(cw ? 90.0f : -90.0f, g_p.tmode);
            if (g_turn_cut) { g_grid_fail = 1u; return; }
        }
    }
    g_head = cw ? (uint8_t)((st + 3u) & 3u) : (uint8_t)((st + 1u) & 3u);
}

/*
 * ===================== 九宫格规划（v10�?=====================
 * 需求（2026-12-07）：
 *  1) 三个格子顺序自由 -> 枚举全排�? *  2) 一级：经过的格边最�? *  3) 二级：转弯最少（180° 也只�?1 次）
 *  4) 三级�?80° 转弯最�? *  5) 仍并�?-> 随机选一�? *  6) 由选定的路线反推入�?/ 出口 45° 是左还是�? *  7) 上电即算好；三叉口检测到后执行（先开到第一个格点）
 *
 * 绕圈 = 4 条边 + 3 次同�?90°（转 3 次回原点，出圈朝向偏 90°）�? */

typedef struct { uint8_t corner; uint8_t head; uint8_t cw; } LoopStep;

static LoopStep g_ls[3];
static uint8_t  g_lsn;
static uint8_t  g_plan_in45;      /* 1 �?45  2 �?45  0 不转 */
static uint8_t  g_plan_out45;
static uint8_t  g_plan_hex;       /* 规划得到的出口朝向 */
static uint8_t  g_plan_h0;        /* 进格后的起始朝向 */
static uint16_t g_plan_legs, g_plan_turns, g_plan_t180;
static uint16_t g_rng = 0xACE1u;

static int8_t find_line(void);

static uint16_t rnd16(void)
{
    g_rng = (uint16_t)(g_rng * 1103u + 12345u);
    return g_rng;
}

/* 节点相对九宫格中心的外向对角线角度（0=N 90=E 180=S 270=W），
 * 只有四个角节点有定义（返�?-1 表示不是角）�?*/
static int16_t diag_out(uint8_t node, uint8_t inward)
{
    int16_t dx = (int16_t)((int16_t)(node & 3u) * 2 - 3);
    int16_t dy = (int16_t)((int16_t)(node >> 2) * 2 - 3);
    int16_t ex = inward ? (int16_t)-dx : dx;
    int16_t ey = inward ? (int16_t)-dy : dy;
    if (ex * ex != 9 || ey * ey != 9) { return -1; }   /* 非角节点 */
    if (ex > 0 && ey < 0) { return 45; }
    if (ex > 0 && ey > 0) { return 135; }
    if (ex < 0 && ey > 0) { return 225; }
    return 315;
}

/* 角度�?-> 45° 往哪边转：�?+45 右（1），�?-45 左（2�?*/
static uint8_t side45(int16_t from_deg, int16_t to_deg)
{
    int16_t d = (int16_t)(to_deg - from_deg);
    while (d < 0) { d = (int16_t)(d + 360); }
    while (d >= 360) { d = (int16_t)(d - 360); }
    if (d == 45) { return 1u; }
    if (d == 315) { return 2u; }
    return 0u;
}

static void circle_dir(uint8_t corner_idx, uint8_t cw)
{
    uint8_t st = cw ? CWH[corner_idx] : CCWH[corner_idx];
    uint8_t i;
    grid_face(st);
    for (i = 0u; i < 4u; i++) {
        int8_t rv;
        if (g_grid_fail) { return; }
        rv = edge_run((float)g_p.cell_cm);
        if (rv == 2 && !find_line()) { g_grid_fail = 1u; return; }
        if (i < 3u) {
            turn_go(cw ? 90.0f : -90.0f, g_p.tmode);
            if (g_turn_cut) { g_grid_fail = 1u; return; }
        }
    }
    g_head = cw ? (uint8_t)((st + 3u) & 3u) : (uint8_t)((st + 1u) & 3u);
}

/* 在代价场上干跑一遍（不动电机），�?180° 次数与转弯次�?*/
volatile uint32_t g_c_code = 0u, g_c_head = 0u, g_c_walk = 0u;

/* ---- sim_walk 缓存：同一 (起点,朝向,目标,到达朝向) 只走一�?---- */
#define SWC_N 512u
static uint32_t g_swc_key[SWC_N];
static uint16_t g_swc_val[SWC_N];
static uint8_t  g_swc_ok[SWC_N];

static void sim_walk_raw(uint8_t n0, uint8_t h0, uint8_t dst, uint8_t want,
                         uint8_t *t180, uint8_t *nt)
{
    uint8_t n = n0, h = h0, guard = 0u;
    g_c_walk++;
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
    uint32_t idx = ((key * 2654435761u) >> 24) & (SWC_N - 1u);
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
    {0u, 1u, 2u}, {0u, 2u, 1u}, {1u, 0u, 2u},
    {1u, 2u, 0u}, {2u, 0u, 1u}, {2u, 1u, 0u}
};

/* 上电算一次：全排�?x 每格(4 �?x 2 �? x 入口朝向 */
volatile uint32_t g_plan_ms = 0u;
volatile uint32_t g_ap_ms   = 0u;

static void grid_plan_compute(void)
{
    uint8_t n = g_p.grid_n, pi, hi, i;
    uint16_t code;   /* v15: uint8 永远到不�?512，会死循�?*/
    uint8_t hi_ok[4], he_ok[4], nhi, nhe, k, j;
    uint8_t en = node_id(g_p.grid_row, g_p.grid_col);
    int16_t din  = diag_out(en, 1u);          /* 入口内向对角�?*/
    int16_t dout = diag_out(g_p.exit_node, 0u); /* 出口外向对角�?*/
    uint8_t best_cn[3], best_hd[3], best_cw[3], best_cell[3];
    uint8_t best_h0 = 0u, best_hex = 0u;
    uint16_t bestL = 0xFFFFu, bestT = 0xFFFFu, best180 = 0xFFFFu;
    uint16_t ties = 0u;
    uint16_t code_max;
    uint32_t t0;

    g_lsn = 0u;
    if (n == 0u) { return; }
    if (n > 3u) { n = 3u; }
    code_max = (uint16_t)((n == 3u) ? 512u : ((n == 2u) ? 64u : 8u));

    /* v14: 入口/出口朝向先剪枝，只保留允许的 2 个值，热循环里不再�?side45 */
    nhi = 0u; nhe = 0u;
    for (k = 0u; k < 4u; k++) {
        if (din  < 0 || side45(din,  (int16_t)(k * 90)) != 0u) { hi_ok[nhi++] = k; }
        if (dout < 0 || side45((int16_t)(k * 90), dout) != 0u) { he_ok[nhe++] = k; }
    }
    if (nhi == 0u || nhe == 0u) { return; }

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    t0 = DWT->CYCCNT;

    if (!g_ap_ok) {           /* v16: 16x64x4 的代价表只建一次，之后复用 */
        build_ap();
        g_ap_ms = (DWT->CYCCNT - t0) / 72000u;
        g_ap_ok = 1u;
    } else {
        g_ap_ms = 0u;
    }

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
            uint16_t L, T, bw, w0, a180, ant, t180;
            uint8_t cell0, corner0, want0;
            g_c_code++;
            g_c_head++;
            for (i = 0u; i < n; i++) {
                uint8_t q = (uint8_t)((code >> (3u * i)) & 7u);
                cq[i] = (uint8_t)(q >> 1);
                cwv[i] = (uint8_t)(q & 1u);
            }

            /* v19: 鍏ュ彛涓ゆ湞鍚戞姌鍙犳垚涓€娆℃瘮杈冿紝鏁存潯閾惧彧绠椾竴閬?*/
            cell0 = g_p.grid_cells[PERM[pi][0]];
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
                uint8_t cell = g_p.grid_cells[PERM[pi][i]];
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
                uint16_t w = g_ap[g_p.exit_node][cur * 4u + h][he_ok[j]];
                if (w < bw) { bw = w; bh = he_ok[j]; }
            }
            if (bw == W_INF) { continue; }
            {
                uint8_t a1 = 0u, n1 = 0u;
                sim_walk(cur, h, g_p.exit_node, bh, &a1, &n1);
                t180 = (uint16_t)(t180 + a1);
            }
            L = (uint16_t)(L + (bw >> 6));
            T = (uint16_t)(T + (bw & 63u));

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
            best_h0 = hb; best_hex = bh; g_plan_hex = bh;
            for (i = 0u; i < n; i++) {
                uint8_t cell = g_p.grid_cells[PERM[pi][i]];
                best_cell[i] = cell;
                best_cn[i]   = corner_of(cell, cq[i]);
                best_cw[i]   = cwv[i];
                best_hd[i]   = cwv[i] ? CWH[cq[i]] : CCWH[cq[i]];
            }
        }
    }

    if (ties == 0u) { u1_puts("plan: NONE\r\n"); return; }

    g_lsn = n;
    for (i = 0u; i < n; i++) {
        g_ls[i].corner = best_cn[i];
        g_ls[i].head   = best_hd[i];
        g_ls[i].cw     = best_cw[i];
    }
    g_plan_h0 = best_h0;
    g_plan_legs = bestL;
    g_plan_turns = bestT;
    g_plan_t180 = best180;

    /* 入口 / 出口 45° 左右：由进格朝向、出格朝向反�?*/
    {
        g_plan_in45  = (din  >= 0) ? side45(din,  (int16_t)(best_h0 * 90)) : g_p.in45;
        g_plan_out45 = (dout >= 0) ? side45((int16_t)(best_hex * 90), dout) : g_p.out45;
    }

    u1_puts("plan: order=");
    for (i = 0u; i < n; i++) { u1_putu(best_cell[i]); u1_putc(','); }
    u1_puts(" legs="); u1_putu(bestL);
    u1_puts(" turns="); u1_putu(bestT);
    u1_puts(" t180="); u1_putu(best180);
    u1_puts(" h0="); u1_putu(best_h0);
    u1_puts(" in45="); u1_putu(g_plan_in45);
    u1_puts(" out45="); u1_putu(g_plan_out45);
    g_plan_ms = (uint32_t)((DWT->CYCCNT - t0) / 72000u);
    u1_puts(" ms="); u1_putu(g_plan_ms);
    u1_puts("\r\n");
}

static void grid_execute(void)
{
    uint8_t i;
    for (i = 0u; i < g_lsn; i++) {
        if (g_grid_fail) { return; }
        goto_state(g_ls[i].corner, g_ls[i].head);
        if (g_grid_fail) { return; }
        u1_puts("loop corner="); u1_putu(g_ls[i].corner);
        u1_puts(" head="); u1_putu(g_ls[i].head);
        u1_puts(" cw="); u1_putu(g_ls[i].cw); u1_puts("\r\n");
        circle_dir(g_ls[i].corner, g_ls[i].cw);
    }
    if (g_grid_fail) { return; }
    goto_state((uint8_t)g_p.exit_node, g_plan_hex);   /* 按规划朝向到位，out45 才一致 */
    if (g_grid_fail) { u1_puts("exit fail\r\n"); return; }
    if (g_plan_out45 != 0u) {
        turn_go((g_plan_out45 == 2u) ? -45.0f : 45.0f, g_p.tmode);
    if (g_turn_cut) { g_grid_fail = 1u; return; }
        u1_puts("out45\r\n");
    }
    u1_puts("exit node="); u1_putu(g_row); u1_putc(','); u1_putu(g_col); u1_puts("\r\n");
}

/* 三叉口检测到 -> 开始：先开到第一个格点，再偏 45° 进格 */
static uint8_t grid_run(void)
{
    g_grid_fail = 0u;
    if (g_lsn == 0u) { u1_puts("grid: no plan\r\n"); return 0u; }

    u1_puts("grid go: legs="); u1_putu(g_plan_legs);
    u1_puts(" turns="); u1_putu(g_plan_turns);
    u1_puts(" t180="); u1_putu(g_plan_t180); u1_puts("\r\n");

    if (g_p.eft > 0) {
        int8_t rv = edge_run((float)g_p.eft);
        if (rv == 2 && !find_line()) { g_grid_fail = 1u; return 0u; }
    }
    if (g_plan_in45 != 0u) {
        turn_go((g_plan_in45 == 2u) ? -45.0f : 45.0f, g_p.tmode);
        if (g_turn_cut) { g_grid_fail = 1u; return 0u; }
    }
    g_head = g_plan_h0;
    grid_execute();
    return (g_grid_fail == 0u) ? 1u : 0u;
}

/* ======================= 丢线找线 ======================= */

static int8_t find_line(void)
{
    int32_t dir;
    uint8_t r;

    /* 视觉没数据就不找线，直接停 */
    {
        uint32_t w = g_ms;
        while (!vis_fresh() && (uint32_t)(g_ms - w) < 80u) { vis_pump(20000u); }
    }
    if (!vis_fresh()) { motor_brake(); return 0; }

    for (r = 0; r < 2u; r++) {
        for (dir = -1; dir <= 1; dir += 2) {
            uint32_t t0 = g_ms;
            uint8_t lost;
            while ((uint32_t)(g_ms - t0) < 400u) {
                motor_set(dir > 0 ? (int32_t)g_p.creep : -(int32_t)g_p.creep,
                          dir > 0 ? -(int32_t)g_p.creep : (int32_t)g_p.creep);
                (void)fuse_e(&lost, 0);
                vis_pump(144000u);          /* 盲转时也要收帧 */
                if (!lost) { motor_brake(); return 1; }
                if (vis_fresh() && g_vis_ev == 0u && g_vis_e > -500 && g_vis_e < 500) {
                    motor_brake();
                    return 1;
                }
            }
            motor_brake();
            delay_ms(30);
        }
        /* 前后各退一点再�?*/
        motor_set(-(int32_t)g_p.creep, -(int32_t)g_p.creep);
        delay_ms(120);
        motor_brake();
    }
    return 0;
}

/* ======================= 状态机 ======================= */

#define ST_IDLE    0u
#define ST_TRACK   1u
#define ST_LOST    2u
#define ST_GRID    3u
#define ST_START   4u

/* ===== 赛道三段：九宫格前 / 九宫格 / 九宫格后 ===== */
#define STG_PRE    0u      /* 段1：起点 -> 三叉 -> 直段 -> 九宫格入口（路线脚本驱动） */
#define STG_GRID   1u      /* 段2：九宫格绕格（BFS 规划 + 45° 进出） */
#define STG_POST   2u      /* 段3：双多边形 -> 冲刺直道 -> 冲过终点（纯视觉拐点） */
static uint8_t g_stage = STG_PRE;
static uint8_t  g_grid_fired = 0u;   /* 九宫格只触发一次 */
static uint32_t g_stage_t0 = 0u;     /* 段计时起点 */

static uint8_t  g_state = ST_IDLE;
static uint32_t g_pivot_lock = 0u;
static uint32_t g_settle_until = 0u;   /* pivot ??????? */
static uint8_t  g_pivot_armed = 1u;   /* 允许下一次拐点触发 */
static uint8_t  g_pid_reset = 0u;
static float    s_prev_ef = 0.0f;
static float    s_dlp = 0.0f;
static int32_t  s_i_ms = 0;
static uint8_t  g_pid_freeze = 0u;
static float    g_pid_p = 0.0f, g_pid_i = 0.0f, g_pid_d = 0.0f;
static int32_t  g_grid_at = (int32_t)GRID_AT_CM;   /* >0: 走到这个里程进九宫格 */
static uint32_t s_start_t0 = 0u;   /* launch burst start */
static uint32_t g_lost_t = 0u;
static uint32_t g_white_t = 0u;
static float    g_dist = 0.0f;
static uint32_t g_t0 = 0u;



/* ================= 第一段路线脚本（九宫格前） ================= */
typedef struct {
    uint8_t  kind;
    uint16_t dist;
    int16_t  ang;
    uint8_t  mode;
} seg_step_t;

/* 默认：出框 → 盲走 → 直段循迹 → 盲走 → 到九宫格前（距离用 L 指令改） */
static seg_step_t g_seg1[SEG1_MAX] = {
    { SEG1_0_KIND, SEG1_0_CM, 0, 0u },
    { SEG1_1_KIND, SEG1_1_CM, 0, 0u },
    { SEG1_2_KIND, SEG1_2_CM, 0, 0u },
    { SEG_FOLLOW,  0u, 0, 0u }
};
static uint8_t g_seg_n     = SEG1_N;
static uint8_t g_seg_on    = 0u;
static uint8_t g_seg_i     = 0u;
static uint8_t g_seg_blind = 0u;
static float   g_seg_d0    = 0.0f;


static void seg1_status(void)
{
    uint8_t i;
    u1_puts("seg ");
    if (!g_seg_on) { u1_puts("off"); }
    else {
        u1_putu(g_seg_i); u1_puts("/"); u1_putu(g_seg_n);
        u1_puts(g_seg_blind ? " BLIND " : " FOLLOW ");
        u1_puti((int32_t)((g_dist - g_seg_d0) * 10.0f));
    }
    u1_puts(" |");
    for (i = 0u; i < g_seg_n && i < 8u; i++) {
        u1_putc(' '); u1_putu(i);
        u1_puts(g_seg1[i].kind == SEG_BLIND ? "B:" : (g_seg1[i].kind == SEG_TURN ? "T:" : "F:"));
        u1_puti((int32_t)g_seg1[i].dist);
    }
    u1_puts("\r\n");
}

static void seg1_start(void)
{
    g_seg_on = 1u; g_seg_i = 0u; g_seg_d0 = g_dist; g_seg_blind = 0u;
}
static void seg1_stop(void) { g_seg_on = 0u; g_seg_blind = 0u; }

/* ====== 2026-12-12 refactor: analog_route-style line following ====== */

static uint32_t s_freeze_until = 0u;
static int16_t  s_prev_e = 0;
static uint8_t  s_pivot_armed = 1u;
static uint32_t s_last_pivot_ms = 0u;
static int16_t  s_last_e = 0;
static uint32_t s_last_ok_ms = 0u;
static uint8_t  s_seen_line = 0u;
static uint32_t s_freeze_t0 = 0u;
static uint8_t  s_was_frozen = 0u;
static uint8_t  s_was_blind = 0u;
static uint8_t  s_prev_freeze = 0u;
static float    s_straight_base = 0.0f;

/* Pivot in place toward the side the line vanished from. Stops as soon as any
 * channel sees the line again, or 100 deg / 1500 ms timeout. */
static uint8_t corner_pivot(int8_t side)
{
    const int32_t outer = 999;
    float l0, r0, travel, target;
    uint32_t t0 = g_ms;
    uint16_t raw[8];
    uint8_t got = 0u;
    uint8_t i;

    l0 = enc_left_cm(); r0 = enc_right_cm();
    target = 100.0f * PIVOT_CNT_PER_DEG;
    for (;;) {
        if (side > 0) {
            motor_set(outer, 0);
            motor_brake_side(1);
            travel = (l0 - enc_left_cm()) * (float)ENC_PER_CM;
        } else {
            motor_set(0, outer);
            motor_brake_side(0);
            travel = (r0 - enc_right_cm()) * (float)ENC_PER_CM;
        }
        odom_update();
        for (i = 0u; i < 8u; i++) { raw[i] = gray_read(i); }
        if (gray_line_seen(raw)) { got = 1u; break; }
        if (travel >= target) { break; }
        if ((uint32_t)(g_ms - t0) > 1500u) { break; }
        vis_pump(72000u);
    }
    motor_brake();
    delay_ms(40u);
    s_was_frozen = 1u;
    g_settle_until = g_ms + 200u;
    return got;
}

static void st_start_step(void)
{
    gray_scan((uint16_t *)g_gray_raw);
    (void)gray_calc(g_gray_raw);
    if ((uint32_t)(g_ms - s_start_t0) >= START_MS) {
        motor_brake();
        g_state = ST_TRACK;
        seg1_start();
        g_lost_t = 0u;
        g_white_t = 0u;
        s_prev_e = 0.0f;
        s_was_frozen = 1u;
        g_settle_until = g_ms + 120u;
        u1_puts("START->TRACK d="); u1_puti((int32_t)g_dist); u1_puts("cm\r\n");
        return;
    }
    motor_set(START_SPEED, START_SPEED);
}

static void st_track_step(void)
{
    uint8_t lost;
    int16_t e;
    int32_t sumw = 0;
    float steer = 0.0f;
    float dl, dr;

    if (g_pid_reset != 0u) { s_prev_e = 0; s_freeze_until = 0u; g_pid_reset = 0u; }

    e = fuse_e(&lost, &sumw);
    dl = enc_left_cm();
    dr = enc_right_cm();
    odom_update();

    /* ---- SEG1 scripted segments (BLIND = encoders only) ---- */
    if (g_seg_on) {
        if (g_seg_i >= g_seg_n) { g_seg_on = 0u; g_seg_blind = 0u; }
        else {
            seg_step_t *st = &g_seg1[g_seg_i];
            if (st->kind == SEG_TURN) {
                turn_go((float)st->ang, st->mode);
                g_seg_i++; g_seg_d0 = g_dist; g_seg_blind = 0u;
                return;
            }
            g_seg_blind = (st->kind == SEG_BLIND) ? 1u : 0u;
            if (st->dist > 0u && (g_dist - g_seg_d0) >= (float)st->dist) {
                g_seg_i++; g_seg_d0 = g_dist; g_seg_blind = 0u;
                u1_puts("seg->"); u1_putu(g_seg_i); u1_puts("\r\n");
            }
        }
    }
    if (g_seg_blind && s_was_blind == 0u) { s_straight_base = dr - dl; }
    s_was_blind = g_seg_blind;
    if (g_seg_blind) {
        float errb = (dr - dl) - s_straight_base;
        float stb  = -errb * 8.0f;
        if (stb >  300.0f) { stb =  300.0f; }
        if (stb < -300.0f) { stb = -300.0f; }
        motor_drive((int32_t)g_p.cruise, (int32_t)stb);
        return;
    }

    /* ---- wide white (n_on >= 7) or vision cross (ev=4): freeze PID 200 ms --- */
    if (g_non >= 7u || (g_vis_ev == 4u && vis_fresh())) {
        if (s_freeze_t0 == 0u) { s_freeze_t0 = g_ms; }
        if (s_seen_line != 0u && (uint32_t)(g_ms - s_freeze_t0) <= 1200u) {
            s_freeze_until = g_ms + 200u;
        } else {
            s_freeze_until = 0u;   /* white field / no line yet: do not lock */
            if (s_seen_line == 0u) {
                motor_set((int32_t)g_p.creep, (int32_t)g_p.creep);
                return;
            }
        }
    } else {
        s_freeze_t0 = 0u;
    }
    g_pid_freeze = ((int32_t)(s_freeze_until - g_ms) > 0) ? 1u : 0u;

    /* ---- lost: one-shot edge pivot (900 ms cooldown), else creep -> ST_LOST ---- */
    if (!lost) {
        s_last_ok_ms = g_ms; s_last_e = e; s_pivot_armed = 1u; s_seen_line = 1u;
    }
    if (lost) {
        if (g_lost_t == 0u) { g_lost_t = g_ms; }
        if (s_pivot_armed != 0u &&
            (uint32_t)(g_ms - s_last_ok_ms) <= 120u &&
            (s_last_e > 12 || s_last_e < -12) &&
            (uint32_t)(g_ms - s_last_pivot_ms) > 900u) {
            u1_puts("corner edge\r\n");
            s_pivot_armed = 0u;
            s_last_pivot_ms = g_ms;
            (void)corner_pivot(s_last_e > 0 ? (int8_t)1 : (int8_t)-1);
            g_lost_t = 0u;
            g_pid_freeze = 0u;
            s_prev_freeze = 0u;
            return;
        }
        if ((uint32_t)(g_ms - g_lost_t) > 300u) {
            motor_brake();
            g_state = ST_LOST;
            s_prev_freeze = 0u;
            return;
        }
        {
            float ef2 = (float)e;
            if (ef2 >  35.0f) { ef2 =  35.0f; }
            if (ef2 < -35.0f) { ef2 = -35.0f; }
            steer = ((float)g_p.kp10 / 10.0f) * ef2;
            if (steer >  (float)g_p.steer_max) { steer =  (float)g_p.steer_max; }
            if (steer < -(float)g_p.steer_max) { steer = -(float)g_p.steer_max; }
            {
                int32_t lc = (int32_t)g_p.creep / 2 + (int32_t)steer;
                int32_t rc = (int32_t)g_p.creep / 2 - (int32_t)steer;
                if (lc < 0) { lc = 0; }
                if (lc > 999) { lc = 999; }
                if (rc < 0) { rc = 0; }
                if (rc > 999) { rc = 999; }
                motor_set(lc, rc);
            }
        }
        s_prev_freeze = 0u;
        return;
    }
    g_lost_t = 0u;

    /* ---- PID frozen: hold straight on encoders ---- */
    if (g_pid_freeze != 0u) {
        if (s_prev_freeze == 0u) { s_straight_base = dr - dl; }
        s_prev_freeze = 1u;
        s_was_frozen = 1u;
        float errb = (dr - dl) - s_straight_base;
        float stb  = -errb * 8.0f;
        if (stb >  300.0f) { stb =  300.0f; }
        if (stb < -300.0f) { stb = -300.0f; }
        motor_drive((int32_t)g_p.cruise, (int32_t)stb);
        return;
    }
    s_prev_freeze = g_pid_freeze;

    /* ---- analog_route PID: e in +-35, KP 5.5, KD 7.0, no I ---- */
    if (s_was_frozen != 0u) { s_prev_e = e; s_was_frozen = 0u; }
    {
        float de = (float)(e - s_prev_e);
        if (de >  20.0f) { de =  20.0f; }
        if (de < -20.0f) { de = -20.0f; }
        s_prev_e = e;
        steer = ((float)g_p.kp10 / 10.0f) * (float)e
              + ((float)g_p.kd10 / 10.0f) * de;
        if (g_ms < g_settle_until) { steer *= 0.5f; }
        if (steer >  (float)g_p.steer_max) { steer =  (float)g_p.steer_max; }
        if (steer < -(float)g_p.steer_max) { steer = -(float)g_p.steer_max; }
        g_pid_p = steer; g_pid_i = 0.0f; g_pid_d = 0.0f;
    }
    /* ---- wheel speeds with WHEEL_MIN compensation (analog_route) ---- */
    {
        int32_t base  = (int32_t)g_p.cruise;
        int32_t left  = base + (int32_t)steer;
        int32_t right = base - (int32_t)steer;
        const int32_t wmn = 150;
        if (left  < wmn) { left  = wmn; right = 2 * base - left; }
        if (right < wmn) { right = wmn; left  = 2 * base - right; }
        if (left  > 999) { left  = 999; }
        if (right > 999) { right = 999; }
        if (left  < 0) { left  = 0; }
        if (right < 0) { right = 0; }
        motor_set(left, right);
    }
}

/* ======================= 指令 ======================= */

static void cmd_help_final(void)
{
    u1_puts("\r\n=== FINALS v1 ===\r\n");
    u1_puts(" g          start (TRACK)\r\n");
    u1_puts(" x          stop / abort\r\n");
    u1_puts(" n 1 5 9    set grid cells (1..9, up to 3)\r\n");
    u1_puts(" 579        shortcut, same as \"n 5 7 9\"\r\n");
    u1_puts(" a <cm>     enter grid at this distance\r\n");
    u1_puts(" p <k> <v>  cruise slow creep kp kd steer vmin vto vgain cell\r\n");
    u1_puts("            (slow>=700; full-steer speed is set by 999-steer)\r\n");
    u1_puts(" P          seg1 status\r\n");
    u1_puts(" K <n> <deg> <m>  set seg1 entry to turn\r\n");
    u1_puts(" C <0/1>    circdir (unused)\r\n");
    u1_puts(" i <r> <c> <h>  set grid entry row/col/head(0N1E2S3W)\r\n");
    u1_puts(" f <0/1>    fork 0 left 1 straight 2 right\r\n");
    u1_puts(" o <-1/1>   island dir\r\n");
    u1_puts(" m <0/1>    mirror track\r\n");
    u1_puts(" T <0/1/2>  turn mode STOP/HALF/REV\r\n");
    u1_puts(" s          save params to flash\r\n");
    u1_puts(" d          load defaults\r\n");
    u1_puts(" r          reset state (re-arm)\r\n");
    u1_puts(" t <deg> <m>  turn test\r\n");
    u1_puts(" c / k      gray watch / calibrate\r\n");
    u1_puts(" pol <0/1>  line dark=0 / bright=1 (default 0)\r\n");
    u1_puts(" kp/ki/kd <x10> pid gains, il <n> i-limit\r\n");
    u1_puts(" e / v      encoders / vision\r\n");
    u1_puts(" q          encoder live 12s (hand spin)\r\n");
    u1_puts(" M <l> <r> <ms>  drive test, prints dL/dR\r\n");
    u1_puts(" ?          help\r\n");
}

static int32_t parse_at(int *pi)
{
    int i = *pi;
    int32_t v = 0;
    int neg = 0;
    while (g_cmd[i] == ' ') { i++; }
    if (g_cmd[i] == '-') { neg = 1; i++; }
    while (g_cmd[i] >= '0' && g_cmd[i] <= '9') { v = v * 10 + (g_cmd[i] - '0'); i++; }
    *pi = i;
    return neg ? -v : v;
}

static int32_t parse_i(int idx)
{
    int32_t v = 0;
    int neg = 0;
    while (g_cmd[idx] == ' ') { idx++; }
    if (g_cmd[idx] == '-') { neg = 1; idx++; }
    while (g_cmd[idx] >= '0' && g_cmd[idx] <= '9') { v = v * 10 + (g_cmd[idx] - '0'); idx++; }
    return neg ? -v : v;
}

static void cmd_param(void)
{
    char name[8];
    int i = 1, n = 0;
    int32_t v;

    while (g_cmd[i] == ' ') { i++; }
    while (g_cmd[i] != ' ' && g_cmd[i] != '\0' && n < 7) { name[n++] = g_cmd[i++]; }
    name[n] = '\0';
    { int j = i; while (g_cmd[j] == ' ') { j++; }
      if (!((g_cmd[j] >= '0' && g_cmd[j] <= '9') || g_cmd[j] == '-')) {
          u1_puts("?value\r\n"); return; } }
    v = parse_i(i);

    if      (name_is(name, "cree") || name_is(name, "creep")) { g_p.creep = (int16_t)v; }
    else if (name_is(name, "cell"))                            { if (v < 20) { v = 20; } if (v > 100) { v = 100; } g_p.cell_cm = (int16_t)v; }
    else if (name_is(name, "cr") || name_is(name, "cruise"))   { if (v < 150) { v = 150; } if (v > 999) { v = 999; } g_p.cruise = (int16_t)v; }
    else if (name_is(name, "sl") || name_is(name, "slow"))     { if (v < 300) { v = 300; } if (v > 999) { v = 999; } g_p.slow = (int16_t)v; }
    else if (name_is(name, "kp"))                              { if (v < 0) { v = 0; } if (v > 200) { v = 200; } g_p.kp10 = (int16_t)v; }
    else if (name_is(name, "kd"))                              { if (v < 0) { v = 0; } if (v > 200) { v = 200; } g_p.kd10 = (int16_t)v; }
    else if (name_is(name, "ki"))                              { g_p.ki10 = (int16_t)v; }
    else if (name_is(name, "il"))                              { g_p.i_lim = (int16_t)v; }
    else if (name_is(name, "st"))                              { if (v < 0) { v = 0; } if (v > 499) { v = 499; } g_p.steer_max = (int16_t)v; }
    else if (name_is(name, "vm"))                              { g_p.vis_min = (int16_t)v; }
    else if (name_is(name, "vt"))                              { if (v < 20) { v = 20; } if (v > 1000) { v = 1000; } g_p.vis_to = (int16_t)v; }
    else if (name_is(name, "vg"))                              { g_p.vis_gain = (int16_t)v; }
    else if (name_is(name, "pol"))                             { g_gray_pol = (uint8_t)((v != 0) ? 1u : 0u); }
    else if (name_is(name, "ef"))                              { g_p.eft = (int16_t)v; }
    else if (name_is(name, "in"))                              { g_p.in45 = (uint8_t)v; }
    else if (name_is(name, "ou"))                              { g_p.out45 = (uint8_t)v; }
    else if (name_is(name, "steer") || name_is(name, "sm"))    { if (v < 0) { v = 0; } if (v > 499) { v = 499; } g_p.steer_max = (int16_t)v; }
    else if (name_is(name, "vmin"))                            { g_p.vis_min = (int16_t)v; }
    else if (name_is(name, "vto"))                             { g_p.vis_to = (int16_t)v; }
    else if (name_is(name, "vgain"))                           { g_p.vis_gain = (int16_t)v; }
    else { u1_puts("?param "); u1_puts(name); u1_puts("\r\n"); return; }

    u1_puts(name); u1_puts("="); u1_puti(v); u1_puts("\r\n");
}

static void cmd_grid_cells(void)
{
    int i = 1;
    uint8_t n = 0;
    if (g_cmd[0] >= '1' && g_cmd[0] <= '9') { i = 0; }   /* v17: 纯数字输�?*/
    while (g_cmd[i] != '\0' && n < 3u) {
        while (g_cmd[i] == ' ') { i++; }
        if (g_cmd[i] < '1' || g_cmd[i] > '9') { break; }
        g_p.grid_cells[n++] = (uint8_t)(g_cmd[i] - '0');
        i++;
    }
    g_p.grid_n = n;
    u1_puts("grid n="); u1_putu(n); u1_puts(" :");
    for (i = 0; i < (int)n; i++) { u1_putc(' '); u1_putu(g_p.grid_cells[i]); }
    u1_puts("\r\n");
}

static void grid_set_and_plan(void)
{
    cmd_grid_cells();
    grid_plan_compute();
    u1_puts("plan ms="); u1_putu(g_plan_ms);
    u1_puts(" ap="); u1_putu(g_ap_ms); u1_puts("\r\n");
}

/* q: 12 s live encoder readout, wrap-safe accumulation */
static void cmd_enc_live(void)
{
    motor_brake();
    g_state = ST_IDLE; g_stage = STG_PRE;
    int32_t acc_l = 0;
    int32_t r0 = g_enc_right;
    uint16_t c_last = (uint16_t)TIM2->CNT;
    int i;
    int k;

    u1_puts("enc live 12s - spin a wheel by hand\r\n");
    for (i = 0; i < 40; i++) {
        for (k = 0; k < 3; k++) {
            uint16_t c = (uint16_t)TIM2->CNT;
            acc_l += (int32_t)(int16_t)(c - c_last);
            c_last = c;
            delay_ms(100u);
        }
        u1_puts("dL="); u1_puti(acc_l);
        u1_puts(" dR="); u1_puti(g_enc_right - r0);
        u1_puts(" Lraw="); u1_puti((int32_t)(int16_t)TIM2->CNT);
        u1_puts("\r\n");
    }
    u1_puts("enc live done\r\n");
}

/* M <l> <r> <ms>: drive both sides at given PWM, then report encoder deltas */
static void cmd_drive(int32_t l, int32_t r, int32_t ms)
{
    int32_t acc_l = 0;
    int32_t r0 = g_enc_right;
    uint16_t c_last;
    int32_t i;
    int32_t n;

    if (ms < 50)   { ms = 50; }
    if (ms > 3000) { ms = 3000; }

    c_last = (uint16_t)TIM2->CNT;
    motor_set(l, r);
    n = ms / 10;
    for (i = 0; i < n; i++) {
        uint16_t c = (uint16_t)TIM2->CNT;
        acc_l += (int32_t)(int16_t)(c - c_last);
        c_last = c;
        delay_ms(10u);
    }
    motor_brake();
    delay_ms(120u);
    u1_puts("drive L="); u1_puti(l);
    u1_puts(" R="); u1_puti(r);
    u1_puts(" ms="); u1_puti(ms);
    u1_puts(" dL="); u1_puti(acc_l);
    u1_puts(" dR="); u1_puti(g_enc_right - r0);
    u1_puts("\r\n");
}

static void cmd_tele(void)
{
    u1_puts("st="); u1_putu(g_state);
    u1_puts(" e="); u1_puti(g_e);
    u1_puts(" vis="); u1_puti(g_vis_e);
    u1_puts(" conf="); u1_putu(g_vis_conf);
    u1_puts(" ev="); u1_putu(g_vis_ev);
                u1_puts(" pid="); u1_puti((int32_t)(g_pid_p * 10.0f));
                u1_puts("/"); u1_puti((int32_t)(g_pid_i * 10.0f));
                u1_puts("/"); u1_puti((int32_t)(g_pid_d * 10.0f));
    u1_puts(" fr="); u1_putu(g_vis_frames);
    u1_puts(" bad="); u1_putu(g_vis_bads);
    u1_puts(" node="); u1_putu(g_row); u1_putc(',');
    u1_putu(g_col); u1_puts(" head="); u1_putu(g_head);
    u1_puts("\r\n");
}

#ifndef BENCH_N
#define BENCH_N 0
#endif

/* ======================= 主程�?======================= */

#define AUTO90_TEST 0   /* 1 = 上电 3 s 后自动右�?90°（测试用）；0 = 正常待命 */

int main(void)
{
    clock_init();
    tick_init();
    motor_init();
    enc_init();
    gray_init();
    uart1_init();
    uart3_init();

    p_default();
    if (param_load()) {
        u1_puts("params: flash\r\n");
    } else {
        u1_puts("params: default\r\n");
    }
    g_p.cell_cm = 40;           /* 强制 40：flash 里可能存过旧值 */
    g_p.cruise = SEG1_CRUISE;   /* 强制起步速度，覆盖 flash 里的旧参数 */
    g_p.slow   = SEG1_SLOW;
    g_p.vis_gain = 0;           /* v25: camera only for events */
    g_p.kp10 = 55; g_p.kd10 = 70; g_p.ki10 = 0; g_p.steer_max = 400;
    g_p.vis_to = 150;
    if (g_p.tmode > 2u) { g_p.tmode = 1u; }
    if (g_p.creep < 150) { g_p.creep = 150; }
    if (g_p.creep > 400) { g_p.creep = 400; }
    u1_puts("pid kp="); u1_putu((uint32_t)g_p.kp10);
    u1_puts(" kd="); u1_putu((uint32_t)g_p.kd10);
    u1_puts(" sm="); u1_putu((uint32_t)g_p.steer_max); u1_puts("\r\n");
    g_row = g_p.grid_row;
    g_col = g_p.grid_col;
    g_head = g_p.grid_head;

/* ===== v18: PC 脚本只改下面这一行（1..3 个数字），上电自动按它规�?===== */
#define GRID_PRESET "159"

#if BENCH_N > 0
    g_p.grid_row = 0u; g_p.grid_col = 0u; g_p.grid_head = 1u; g_p.exit_node = 15u;
    g_p.grid_n = 3u; g_p.grid_cells[0] = 5u; g_p.grid_cells[1] = 7u; g_p.grid_cells[2] = 9u;
#endif
    {
        const char *ps = GRID_PRESET;
        uint8_t pn = 0u;
        while (*ps != '\0' && pn < 3u) {
            if (*ps >= '1' && *ps <= '9') { g_p.grid_cells[pn++] = (uint8_t)(*ps - '0'); }
            ps++;
        }
        if (pn > 0u) {
            uint8_t pi2;
            g_p.grid_n = pn;
            u1_puts("preset n="); u1_putu(pn); u1_puts(" :");
            for (pi2 = 0u; pi2 < pn; pi2++) { u1_putc(' '); u1_putu(g_p.grid_cells[pi2]); }
            u1_puts("\r\n");
        }
    }
    grid_plan_compute();

    motor_brake();
    cmd_help_final();

#if AUTO90_TEST
    /* ===== AUTO90: 上电 3 s 后自动右�?90°，转完待机（命令仍可用） ===== */
    u1_puts("\r\nAUTO90 ready, 3s...\r\n");
    delay_ms(3000);
    /* ===== 标定：先直行 100 cm，再原地�?90°，用卷尺量实际值反�?===== */
    {
        float l0, r0, d;
        int32_t i;
        u1_puts("CAL1 fwd 100cm\r\n");
        l0 = enc_left_cm(); r0 = enc_right_cm();
        for (i = 0; i < 9000; i++) {
            d = ((enc_left_cm() - l0) + (enc_right_cm() - r0)) * 0.5f;
            if (d < 0.0f) { d = -d; }
            if (d >= 100.0f) { break; }
            motor_set(SPEED_CRUISE, SPEED_CRUISE);
            delay_ms(1);
        }
        motor_brake();
        delay_ms(80);
        d = ((enc_left_cm() - l0) + (enc_right_cm() - r0)) * 0.5f;
        if (d < 0.0f) { d = -d; }
        u1_puts("CAL1 d10="); u1_puti((int32_t)(d * 10.0f));
        u1_puts(" it="); u1_puti(i);
        u1_puts("\r\n");
    }
    delay_ms(2000);

    u1_puts("CAL2 turn 90 mode2\r\n");
    g_turn_it = 0;
    turn_go(90.0f, 2u);
    u1_puts("CAL2 dL10="); u1_puti((int32_t)(g_turn_dl * 100.0f));
    u1_puts(" deg10="); u1_puti((int32_t)(g_turn_deg * 10.0f));
    u1_puts(" it="); u1_puti(g_turn_it);
    u1_puts("\r\nCAL done (idle)\r\n");
    motor_brake();
#endif

#if AUTO_RUN
    /* 2026-12-12: no vision prerequisite. SEG1 (50 cm follow + 60 cm blind)
     * starts by itself one second after power-up. */
    delay_ms(1000u);
    g_state   = ST_START;
    g_dist    = 0.0f;
    s_start_t0 = g_ms;
    g_lost_t  = 0u;
    g_white_t = 0u;
    g_t0      = g_ms;
    g_stage      = STG_PRE;
    g_grid_fired = 0u;
    g_stage_t0   = g_ms;
    g_od_l = enc_left_cm(); g_od_r = enc_right_cm();
    u1_puts("SEG1: "); u1_puti((int32_t)SEG1_0_CM); u1_puts("cm follow + "); u1_puti((int32_t)SEG1_1_CM); u1_puts("cm blind @"); u1_puti(SEG1_CRUISE); u1_puts("\r\n");
    u1_puts("GO\r\n");
#endif

    for (;;) {
        if (g_cmd_ready != 0u) {
            char c = g_cmd[0];
            g_cmd_ready = 0u;
            g_cmd_len = 0u;

            if (c == 'g') {
                g_stage = STG_PRE;
                g_grid_fired = 0u;
                g_stage_t0 = g_ms;
                g_state = ST_TRACK;
                g_dist = 0.0f;
                g_od_l = enc_left_cm(); g_od_r = enc_right_cm();
                g_row = g_p.grid_row; g_col = g_p.grid_col; g_head = g_p.grid_head;
                g_node_blk = 0.0f;
                seg1_start();
                g_lost_t = 0u;
                g_white_t = 0u;
                g_t0 = g_ms;
                u1_puts("GO\r\n");
            } else if (c == 'x') {
                g_state = ST_IDLE;
                motor_brake();
                u1_puts("STOP\r\n");
            } else if (c == 'S') {
                seg1_start();
                g_state = ST_TRACK; g_dist = 0.0f; g_lost_t = 0u; g_white_t = 0u; g_t0 = g_ms;
                u1_puts("SEG start\r\n"); seg1_status();
            } else if (c == 'Z') {
                seg1_stop(); u1_puts("SEG stop\r\n");
            } else if (c == 'P') {
                seg1_status();
            } else if (c == 'L') {
                int idx2 = 1;
                int32_t k2 = parse_at(&idx2);
                int32_t d2 = parse_at(&idx2);
                if (k2 >= 0 && k2 < (int32_t)g_seg_n) { g_seg1[k2].dist = (uint16_t)d2; }
                seg1_status();
            } else if (c == 'K') {
                int kix = 1;
                int32_t k3 = parse_at(&kix);
                int32_t a3 = parse_at(&kix);
                int32_t m3 = parse_at(&kix);
                if (a3 > 180) { a3 = 180; }
                if (a3 < -180) { a3 = -180; }
                if (m3 < 0) { m3 = 0; }
                if (m3 > 2) { m3 = 2; }
                if (k3 >= 0 && k3 < (int32_t)g_seg_n) {
                    g_seg1[k3].kind = SEG_TURN; g_seg1[k3].ang = (int16_t)a3; g_seg1[k3].mode = (uint8_t)m3;
                }
                seg1_status();

            } else if (c == 'n') {
                grid_set_and_plan();
            } else if (c >= '1' && c <= '9') {
                /* v17: 直接�?579 �?57 再回�?= n 5 7 9 */
                grid_set_and_plan();
            } else if (c == 'p') {
                cmd_param();
            } else if (c == 'i') {
                int idx = 1;
                {
                    int32_t vr = parse_at(&idx), vc = parse_at(&idx), vh = parse_at(&idx);
                    if (vr < 0) { vr = 0; } if (vr > 3) { vr = 3; }
                    if (vc < 0) { vc = 0; } if (vc > 3) { vc = 3; }
                    if (vh < 0) { vh = 0; } if (vh > 3) { vh = 3; }
                    g_p.grid_row = (uint8_t)vr; g_p.grid_col = (uint8_t)vc; g_p.grid_head = (uint8_t)vh;
                }
                g_row = g_p.grid_row;
                g_col = g_p.grid_col;
                g_head = g_p.grid_head;
                u1_puts("entry "); u1_putu(g_row); u1_putc(',');
                u1_putu(g_col); u1_putc(' '); u1_putu(g_head); u1_puts("\r\n");
                if (g_p.grid_n != 0u) { grid_plan_compute(); }
            } else if (c == 'f') {
                g_p.fork = (uint8_t)parse_i(1);
                u1_puts("fork="); u1_putu(g_p.fork); u1_puts("\r\n");
            } else if (c == 'o') {
                g_p.island = (uint8_t)(int8_t)parse_i(1);
                u1_puts("island="); u1_puti((int32_t)(int8_t)g_p.island); u1_puts("\r\n");
            } else if (c == 'X') {
                {
                    int32_t ve = parse_i(1);
                    if (ve < 0) { ve = 0; } if (ve > 15) { ve = 15; }
                    g_p.exit_node = (uint8_t)ve;
                }
                u1_puts("exit_node="); u1_putu(g_p.exit_node); u1_puts("\r\n");
            } else if (c == 'C') {
                g_p.circdir = (uint8_t)parse_i(1);
                u1_puts("circdir="); u1_putu(g_p.circdir); u1_puts("\r\n");
            } else if (c == 'm') {
                g_p.mirror = (uint8_t)parse_i(1);
                u1_puts("mirror="); u1_putu(g_p.mirror); u1_puts("\r\n");
            } else if (c == 'T') {
                g_p.tmode = (uint8_t)parse_i(1);
                u1_puts("tmode="); u1_putu(g_p.tmode); u1_puts("\r\n");
            } else if (c == 's') {
                g_p.crc = p_crc(&g_p);
                flash_write_params();
                u1_puts("saved\r\n");
            } else if (c == 'd') {
                p_default();
                u1_puts("defaults\r\n");
            } else if (c == 'r') {
                g_state = ST_IDLE;
                g_dist = 0.0f;
                g_white_t = 0u;
                g_lost_t = 0u;
                g_row = g_p.grid_row;
                g_col = g_p.grid_col;
                g_head = g_p.grid_head;
                motor_brake();
                u1_puts("re-armed\r\n");
            } else if (c == 'a') {
                g_grid_at = parse_i(1);
                u1_puts("grid_at="); u1_puti(g_grid_at); u1_puts("\r\n");
            } else if (c == 'b') {
                cmd_tele();
            } else if (c == 't') {
                motor_brake(); g_state = ST_IDLE; g_stage = STG_PRE;
                int idx = 1;
                int32_t deg  = parse_at(&idx);
                int32_t mode = parse_at(&idx);
                u1_puts("turn "); u1_puti(deg); u1_puts(" mode "); u1_puti(mode); u1_puts("\r\n");
                turn_go((float)deg, (uint8_t)mode);
                u1_puts("  dL10="); u1_puti((int32_t)(g_turn_dl * 100.0f));
                u1_puts(" deg10="); u1_puti((int32_t)(g_turn_deg * 10.0f));
                u1_puts(" it="); u1_puti(g_turn_it);
                u1_puts(" done\r\n");
            } else if (c == 'c') {
                g_state = ST_IDLE; g_stage = STG_PRE; cmd_gray_watch();
                motor_brake();
            } else if (c == 'k') {
                g_state = ST_IDLE; g_stage = STG_PRE; cmd_calibrate();
            } else if (c == 'e') {
                motor_brake(); g_state = ST_IDLE; g_stage = STG_PRE;
                int32_t l0 = enc_left_raw();
                int32_t r0 = g_enc_right;
                delay_ms(1000u);
                u1_puts("enc dL="); u1_puti(enc_left_raw() - l0);
                u1_puts(" dR="); u1_puti(g_enc_right - r0);
                u1_puts("\r\n");
            } else if (c == 'M') {
                motor_brake(); g_state = ST_IDLE; g_stage = STG_PRE;
                int idx = 1;
                int32_t ml = parse_at(&idx);
                int32_t mr = parse_at(&idx);
                int32_t mt = parse_at(&idx);
                cmd_drive(ml, mr, mt);
            } else if (c == 'q') {
                cmd_enc_live();
            } else if (c == 'v') {
                u1_puts("vis frames="); u1_putu(g_vis_frames);
                u1_puts(" bad="); u1_putu(g_vis_bads);
                u1_puts(" e="); u1_puti(g_vis_e);
                u1_puts(" conf="); u1_putu(g_vis_conf);
                u1_puts(" ev="); u1_putu(g_vis_ev);
                u1_puts(" pid="); u1_puti((int32_t)(g_pid_p * 10.0f));
                u1_puts("/"); u1_puti((int32_t)(g_pid_i * 10.0f));
                u1_puts("/"); u1_puti((int32_t)(g_pid_d * 10.0f));
                u1_puts("\r\n");
            } else if (c == 'j') {
                grid_plan_compute();
                u1_puts("plan ms="); u1_putu(g_plan_ms); u1_puts("\r\n");
            } else if (c == '?') {
                cmd_help_final();
            } else {
                u1_puts("?\r\n");
            }
        }

        if (g_state == ST_IDLE) {
            static uint32_t gray_t = 0u;
            if ((uint32_t)(g_ms - gray_t) >= 200u) { gray_t = g_ms; gray_scan((uint16_t *)g_gray_raw); }
        }
        if (g_state == ST_START) {
            st_start_step();
        }
        if (g_state == ST_TRACK) {
            st_track_step();
            /* 九宫格入口：走到 g_grid_at 指定里程后接�?*/
            /* 段1 -> 段2：路线脚本跑完且里程到位（或有视觉三叉事件）就进九宫格 */
            /* 2026-12-11: ????????(????????,??????) */
            /* 2026-12-12: the 9-grid entrance is reported by vision as ev=7.
             * Stop 200 ms, then run the grid BFS plan (grid_run). */
            if (g_state == ST_TRACK && g_stage == STG_PRE && g_grid_fired == 0u &&
                vis_fresh() && g_vis_ev == 7u &&
                (g_grid_at <= 0 || g_dist >= (float)g_grid_at)) {
                g_grid_fired = 1u;
                motor_brake();
                delay_ms(200u);
                g_state = ST_GRID;
                g_stage = STG_GRID;
                u1_puts("STAGE2 grid\r\n");
            }
        } else if (g_state == ST_LOST) {
            if (find_line()) {
                g_state = ST_TRACK;
                u1_puts("line found\r\n");
            } else {
                /* 找不到线不要判死：边泵串口边等，视觉恢复/放回赛道能自己继续 */
                {
                    uint32_t w = g_ms;
                    while ((uint32_t)(g_ms - w) < 300u) { vis_pump(72000u); }
                }
            }
        }
        else if (g_state == ST_GRID) {
            if (grid_run() == 0u) {
                motor_brake();
                g_state = ST_IDLE;
                u1_puts("GRID FAILED\r\n");
                continue;
            }
            /* grid done -> post-grid: back to plain line following */
            g_stage = STG_POST;
            g_state = ST_TRACK;
            g_stage_t0 = g_ms;
            seg1_stop();
            g_pivot_lock = g_ms + 300u;
            g_lost_t = 0u;
            u1_puts("STAGE3 post-grid\r\n");
        }

        delay_ms(2u);
    }
}

