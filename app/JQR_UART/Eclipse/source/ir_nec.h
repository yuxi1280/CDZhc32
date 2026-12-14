/**
 *******************************************************************************
 * @file  ir_nec.h
 * @brief NEC 红外接收（PB8，TMRA_4 通道 3 输入捕获）。
 *
 * 接收头 DYWH-IRM-3638J16 接 PB8，输出低电平有效：
 *   空闲/间隔 = 高电平，载波突发（mark）= 低电平。
 * 解码参考 app\654\EPC_DCBM\src\lr.c 的 TMRA_4 捕获方案，
 * 时间基准改用 DWT 周期计数器，分辨率 1us。
 *******************************************************************************
 */
#ifndef __IR_NEC_H__
#define __IR_NEC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*******************************************************************************
 * 类型定义
 ******************************************************************************/
typedef struct {
    uint8_t addr;       /* 地址字节（低字节）           */
    uint8_t cmd;        /* 命令字节                     */
    uint8_t valid;      /* 1 = 有效帧                   */
    uint32_t u32Cycles; /* 整帧解完时刻的 DWT 计数值    */
} ir_nec_frame_t;

/*******************************************************************************
 * 函数原型
 ******************************************************************************/
/**
 * @brief  初始化 PB8 红外接收（TMRA_4 通道 3 输入捕获 + INT084）。
 * @note   必须在时钟和 DWT 配置好之后、LL_PERIPH_WP 之前调用。
 * @param  无
 * @retval 无
 */
void IrNec_RxInit(void);

/**
 * @brief  非阻塞获取一帧解码完成的 NEC 数据。
 * @param  [out] pstcFrame: 输出的地址/命令
 * @retval 1: 取到有效帧
 * @retval 0: 无新帧
 */
uint8_t IrNec_GetFrame(ir_nec_frame_t *pstcFrame);

/**
 * @brief  丢弃已缓存/半解的帧，回到等待引导码状态。
 * @note   发射红外前调用，避免把本机发射的帧（接收头自拾取）当成回帧。
 * @param  无
 * @retval 无
 */
void IrNec_RxFlush(void);

#ifdef __cplusplus
}
#endif

#endif /* __IR_NEC_H__ */
