/**
 * @file app_ir_led.h
 * @brief 24-key RGB LED strip IR control (NEC TX on P19 + RX on P18)
 * @version 2.0
 * @date 2026-06-03
 * @copyright Copyright (c) Tuya Inc.
 */
#ifndef __APP_IR_LED_H__
#define __APP_IR_LED_H__

#include "tuya_cloud_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Function declarations
 * --------------------------------------------------------------------------- */
/**
 * @brief Initialize IR TX/RX and start background tasks
 * @return OPRT_OK on success, error code on failure
 * @note TX cycles the learned 24-key codebook when enabled; RX prints decoded
 *       NEC frames. Both can run concurrently on independent pins.
 */
OPERATE_RET app_ir_led_init(VOID_T);

/**
 * @brief Send one NEC frame burst by key index (0..23)
 * @param[in] index key index in the learned codebook
 * @return OPRT_OK on success, OPRT_INVALID_PARM if index out of range
 * @note Requires APP_IR_LED_ENABLE_TX; no-op if TX is disabled at build time.
 */
OPERATE_RET app_ir_led_send_index(UINT8_T index);

/**
 * @brief Send one NEC frame burst with explicit addr/cmd
 * @param[in] addr NEC address half
 * @param[in] cmd NEC command half
 * @return OPRT_OK on success, error code on failure
 * @note Requires APP_IR_LED_ENABLE_TX.
 */
OPERATE_RET app_ir_led_send_raw(uint16_t addr, uint16_t cmd);

#ifdef __cplusplus
}
#endif

#endif /* __APP_IR_LED_H__ */
