/**
 *******************************************************************************
 * @file  ir_nec.c
 * @brief NEC 红外接收（PB8，TMRA_4 通道 3 输入捕获，INT084）。
 *
 * 实现参考 app\654\EPC_DCBM\src\lr.c 的 lr_receive_init / IRQ084_Handler：
 *   - PB8 复用为 TIMA_4_PWM3（功能号 4），作为 TMRA_4 通道 3 捕获输入；
 *   - 捕获中断 INT_SRC_TMRA_4_CMP -> INT084，双沿触发；
 *   - 以 DWT 计时间隔判读 NEC 各段宽度（us）。
 * 与参考代码的区别：时间基准用 DWT（1us），并直接读引脚电平判断边沿方向，
 * 不依赖“电平翻转”假设，丢失边沿后可自动重新同步。
 *******************************************************************************
 */
/*******************************************************************************
 * 包含文件
 ******************************************************************************/
#include "ir_nec.h"
#include "main.h"
#include <stddef.h>

/*******************************************************************************
 * 本地预处理符号/宏 ('#define')
 ******************************************************************************/
/* NEC 时序阈值（us），按参考代码的 100us tick 阈值换算：
 *   引导码 mark 9ms  -> 6ms ~ 12ms
 *   引导码 space 4.5ms -> 2.5ms ~ 6ms
 *   数据位 mark 560us -> 0.3ms ~ 1ms
 *   数据位 space 560us(0) / 1690us(1) -> 0.3~1ms / 1.2~2.5ms
 *   超过 20ms 无沿：认为帧结束，重新同步 */
#define IR_LEADER_MARK_MIN_US       (6000UL)
#define IR_LEADER_MARK_MAX_US      (12000UL)
#define IR_LEADER_SPACE_MIN_US      (2500UL)
#define IR_LEADER_SPACE_MAX_US      (6000UL)
#define IR_BIT_MARK_MIN_US           (300UL)
#define IR_BIT_MARK_MAX_US          (1000UL)
#define IR_BIT_SPACE0_MIN_US         (300UL)
#define IR_BIT_SPACE0_MAX_US        (1000UL)
#define IR_BIT_SPACE1_MIN_US        (1200UL)
#define IR_BIT_SPACE1_MAX_US        (2500UL)
#define IR_RESYNC_US               (20000UL)
#define IR_BIT_NUM                    (32U)

/* 解码状态 */
#define IR_STATE_LEADER             (0U)    /* 等待引导码 mark 结束      */
#define IR_STATE_LEADER_SPACE       (1U)    /* 等待引导码 space 结束     */
#define IR_STATE_BIT_MARK           (2U)    /* 等待数据位 mark 结束      */
#define IR_STATE_BIT_SPACE          (3U)    /* 等待数据位 space 结束     */

/*******************************************************************************
 * 本地变量定义 ('static')
 ******************************************************************************/
static uint32_t s_u32CyclesPerUs;
static volatile uint8_t s_u8State;
static volatile uint32_t s_u32Code;
static volatile uint8_t s_u8BitCnt;
static volatile uint32_t s_u32LastCycles;
static volatile uint8_t s_u8LastValid;
static volatile uint8_t s_u8FrameReady;
static volatile uint8_t s_u8FrameAddr;
static volatile uint8_t s_u8FrameCmd;
static volatile uint32_t s_u32FrameCycles;

/*******************************************************************************
 * 本地函数实现
 ******************************************************************************/
/* TMRA_4 通道 3 捕获中断：每来一个边沿，测量“上一个电平段”的宽度。 */
static void IrNec_RxCallback(void)
{
    uint32_t u32Now = DWT->CYCCNT;
    uint32_t u32WidthUs;
    en_pin_state_t enPin;

    /* 清除通道 3 捕获标志 */
    if ((CM_TMRA_4->STFLR & TMRA_STFLR_CMPF3) == 0U) {
        return;
    }
    CM_TMRA_4->STFLR = (uint16_t)(~TMRA_STFLR_CMPF3);

    if (s_u8LastValid != 0U) {
        u32WidthUs = (u32Now - s_u32LastCycles) / s_u32CyclesPerUs;
    } else {
        u32WidthUs = 0U;
        s_u8LastValid = 1U;
    }
    s_u32LastCycles = u32Now;

    /* 长时间无沿：丢弃半帧，重新同步 */
    if (u32WidthUs > IR_RESYNC_US) {
        s_u8State  = IR_STATE_LEADER;
        s_u8BitCnt = 0U;
        s_u32Code  = 0UL;
    }

    /* 接收头低有效：当前为高说明刚结束一段 mark（低），反之刚结束 space。 */
    enPin = GPIO_ReadInputPins(GPIO_PORT_B, GPIO_PIN_08);

    if (enPin == PIN_SET) {
        /* 刚结束的是一段低电平（mark） */
        switch (s_u8State) {
        case IR_STATE_LEADER:               /* 引导码 mark 9ms */
            if ((u32WidthUs >= IR_LEADER_MARK_MIN_US) &&
                (u32WidthUs <= IR_LEADER_MARK_MAX_US)) {
                s_u8State  = IR_STATE_LEADER_SPACE;
                s_u8BitCnt = 0U;
                s_u32Code  = 0UL;
            }
            break;

        case IR_STATE_BIT_SPACE:            /* 数据位 mark 560us */
            if ((u32WidthUs >= IR_BIT_MARK_MIN_US) &&
                (u32WidthUs <= IR_BIT_MARK_MAX_US)) {
                s_u8State = IR_STATE_BIT_MARK;
            } else {
                s_u8State = IR_STATE_LEADER;
            }
            break;

        default:
            break;
        }
    } else {
        /* 刚结束的是一段高电平（space） */
        switch (s_u8State) {
        case IR_STATE_LEADER_SPACE:         /* 引导码 space 4.5ms */
            if ((u32WidthUs >= IR_LEADER_SPACE_MIN_US) &&
                (u32WidthUs <= IR_LEADER_SPACE_MAX_US)) {
                s_u8State = IR_STATE_BIT_SPACE;
            } else {
                s_u8State = IR_STATE_LEADER;
            }
            break;

        case IR_STATE_BIT_MARK:             /* 位间隔：560us=0，1690us=1 */
            if ((u32WidthUs >= IR_BIT_SPACE0_MIN_US) &&
                (u32WidthUs <= IR_BIT_SPACE0_MAX_US)) {
                s_u32Code >>= 1;
            } else if ((u32WidthUs >= IR_BIT_SPACE1_MIN_US) &&
                       (u32WidthUs <= IR_BIT_SPACE1_MAX_US)) {
                s_u32Code = (s_u32Code >> 1) | 0x80000000UL;
            } else {
                s_u8State = IR_STATE_LEADER;
                break;
            }

            s_u8BitCnt++;
            if (s_u8BitCnt >= IR_BIT_NUM) {
                uint8_t u8Addr    = (uint8_t)(s_u32Code & 0xFFUL);
                uint8_t u8AddrInv = (uint8_t)((s_u32Code >> 8U) & 0xFFUL);
                uint8_t u8Cmd     = (uint8_t)((s_u32Code >> 16U) & 0xFFUL);
                uint8_t u8CmdInv  = (uint8_t)((s_u32Code >> 24U) & 0xFFUL);

                if (((uint8_t)(u8Addr ^ u8AddrInv) == 0xFFU) &&
                    ((uint8_t)(u8Cmd ^ u8CmdInv) == 0xFFU)) {
                    s_u8FrameAddr    = u8Addr;
                    s_u8FrameCmd     = u8Cmd;
                    s_u32FrameCycles = DWT->CYCCNT;
                    s_u8FrameReady   = 1U;
                }
                s_u8State = IR_STATE_LEADER;
            } else {
                s_u8State = IR_STATE_BIT_SPACE;
            }
            break;

        default:
            break;
        }
    }
}

/*******************************************************************************
 * 全局函数实现
 ******************************************************************************/
void IrNec_RxInit(void)
{
    stc_gpio_init_t stcGpioInit;
    stc_irq_signin_config_t stcIrqSignin;

    s_u32CyclesPerUs = SystemCoreClock / 1000000UL;
    if (s_u32CyclesPerUs == 0UL) {
        s_u32CyclesPerUs = 200UL;
    }
    s_u8State      = IR_STATE_LEADER;
    s_u32Code      = 0UL;
    s_u8BitCnt     = 0U;
    s_u8LastValid  = 0U;
    s_u8FrameReady = 0U;

    /* PB8 数字输入，复用为 TIMA_4_PWM3（TMRA_4 通道 3 捕获输入）。
     * 板上已有 R14 10K 上拉到 3.3V。 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir  = PIN_DIR_IN;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_08, &stcGpioInit);
    GPIO_SetFunc(GPIO_PORT_B, GPIO_PIN_08, GPIO_FUNC_4);

    /* TMRA_4 时钟与捕获配置（寄存器配置与参考代码 lr_receive_init 一致） */
    FCG_Fcg2PeriphClockCmd(FCG2_PERIPH_TMRA_4, ENABLE);
    CM_TMRA_4->BCSTRL = 0x42U;
    CM_TMRA_4->BCSTRH = 0x00U;
    CM_TMRA_4->CNTER  = 0U;
    CM_TMRA_4->PERAR  = 0xFFFFU;
    CM_TMRA_4->CCONR3 = 0x4031U;
    CM_TMRA_4->CMPAR3 = 0U;
    CM_TMRA_4->ICONR |= 0x0004U;      /* 通道 3 捕获中断使能 */

    stcIrqSignin.enIntSrc    = INT_SRC_TMRA_4_CMP;
    stcIrqSignin.enIRQn      = INT084_IRQn;
    stcIrqSignin.pfnCallback = IrNec_RxCallback;
    /* 注册失败时不要打开 NVIC：IRQ084_Handler 会跳到空回调 -> HardFault。 */
    if (INTC_IrqSignIn(&stcIrqSignin) != LL_OK) {
        return;
    }
    NVIC_ClearPendingIRQ(INT084_IRQn);
    NVIC_SetPriority(INT084_IRQn, 1U);
    NVIC_EnableIRQ(INT084_IRQn);

    bCM_TMRA_4->BCSTRL_b.START = 1U;  /* 启动 TMRA_4 计数 */
}

uint8_t IrNec_GetFrame(ir_nec_frame_t *pstcFrame)
{
    uint32_t u32Primask;
    uint8_t u8Ready;

    if (pstcFrame == NULL) {
        return 0U;
    }

    u32Primask = __get_PRIMASK();
    __disable_irq();
    u8Ready = s_u8FrameReady;
    if (u8Ready != 0U) {
        pstcFrame->addr      = s_u8FrameAddr;
        pstcFrame->cmd       = s_u8FrameCmd;
        pstcFrame->valid     = 1U;
        pstcFrame->u32Cycles = s_u32FrameCycles;
        s_u8FrameReady       = 0U;
    }
    __set_PRIMASK(u32Primask);

    return u8Ready;
}

void IrNec_RxFlush(void)
{
    uint32_t u32Primask = __get_PRIMASK();

    __disable_irq();
    s_u8FrameReady = 0U;
    s_u8State      = IR_STATE_LEADER;
    s_u8BitCnt     = 0U;
    s_u32Code      = 0UL;
    s_u8LastValid  = 0U;
    __set_PRIMASK(u32Primask);
}

/*******************************************************************************
 * 文件结束
 ******************************************************************************/
