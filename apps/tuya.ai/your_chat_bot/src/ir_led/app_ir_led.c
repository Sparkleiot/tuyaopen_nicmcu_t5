/**
 * @file app_ir_led.c
 * @brief 24-key RGB LED strip IR control (simultaneous TX + RX).
 *        - TX: software bit-bang NEC over a 38kHz PWM carrier on P19. Bypasses
 *          the SDK single-timer IR send path, whose per-edge hw-timer restart
 *          is too slow on this board and stretches each pulse to ~100ms.
 *        - RX: NEC receive on P18 via the SDK IR driver (GPIO edge capture),
 *          decodes and prints every key for codebook learning.
 * @version 2.0
 * @date 2026-06-03
 * @copyright Copyright (c) Tuya Inc.
 */
#include "app_ir_led.h"

#include "tal_api.h"
#include "tkl_pwm.h"
#include "tkl_pinmux.h"
#include "tdd_ir_driver.h"
#include "tdl_ir_dev_manage.h"

/* ---------------------------------------------------------------------------
 * Macros
 * --------------------------------------------------------------------------- */
#if defined(APP_IR_LED_ENABLE_TX) && (APP_IR_LED_ENABLE_TX == 1)
#define APP_IR_TX_ENABLED       (1)
#else
#define APP_IR_TX_ENABLED       (0)
#endif

#if defined(APP_IR_LED_ENABLE_RX) && (APP_IR_LED_ENABLE_RX == 1)
#define APP_IR_RX_ENABLED       (1)
#else
#define APP_IR_RX_ENABLED       (0)
#endif

#ifndef APP_IR_LED_TX_PIN
#define IR_TX_PIN               (19U)
#else
#define IR_TX_PIN               APP_IR_LED_TX_PIN
#endif

#ifndef APP_IR_LED_RX_PIN
#define IR_RX_PIN               (18)
#else
#define IR_RX_PIN               APP_IR_LED_RX_PIN
#endif

#ifndef APP_IR_LED_RECV_TIMER
#define IR_RECV_TIMER           (3)
#else
#define IR_RECV_TIMER           APP_IR_LED_RECV_TIMER
#endif

#ifndef APP_IR_LED_KEY_INTERVAL_MS
#define IR_KEY_INTERVAL_MS      (1500U)
#else
#define IR_KEY_INTERVAL_MS      APP_IR_LED_KEY_INTERVAL_MS
#endif

#define IR_CARRIER_HZ           (38000U)
#define IR_PWM_DUTY_PERMYRIAD   (5000U)

#define NEC_LEADER_MARK_US      (9000U)
#define NEC_LEADER_SPACE_US     (4500U)
#define NEC_BIT_MARK_US         (560U)
#define NEC_ZERO_SPACE_US       (560U)
#define NEC_ONE_SPACE_US        (1690U)
#define NEC_STOP_MARK_US        (560U)

#define IR_FRAME_BURST          (2U)
#define IR_FRAME_GAP_MS         (108U)

#define IR_LEARN_DEV_NAME       "app_ir_rx"
#define IR_LEARN_RECV_TIMEOUT   (1000U)

#define TASK_IR_PRIORITY        THREAD_PRIO_2
#define TASK_IR_STACK_SIZE      4096

/* ---------------------------------------------------------------------------
 * Type definitions
 * --------------------------------------------------------------------------- */
typedef struct {
    const char *name;
    uint16_t addr;
    uint16_t cmd;
} APP_IR_KEY_T;

/* ---------------------------------------------------------------------------
 * External symbols
 * --------------------------------------------------------------------------- */
#if APP_IR_TX_ENABLED
extern void bk_delay_us(uint32_t us);
#endif

/* ---------------------------------------------------------------------------
 * File scope variables
 * --------------------------------------------------------------------------- */
#if APP_IR_TX_ENABLED
static THREAD_HANDLE s_tx_thrd_hdl = NULL;
static int s_pwm_ch = -1;

/*
 * Codebook learned from the physical 24-key remote (addr=0x00EF constant).
 */
static CONST APP_IR_KEY_T s_ir24_keys[] = {
    {"KEY00", 0x00EF, 0x00FF},
    {"KEY01", 0x00EF, 0x01FE},
    {"KEY02", 0x00EF, 0x02FD},
    {"KEY03", 0x00EF, 0x03FC},
    {"KEY04", 0x00EF, 0x04FB},
    {"KEY05", 0x00EF, 0x05FA},
    {"KEY06", 0x00EF, 0x06F9},
    {"KEY07", 0x00EF, 0x07F8},
    {"KEY08", 0x00EF, 0x08F7},
    {"KEY09", 0x00EF, 0x09F6},
    {"KEY10", 0x00EF, 0x0AF5},
    {"KEY11", 0x00EF, 0x0BF4},
    {"KEY12", 0x00EF, 0x0CF3},
    {"KEY13", 0x00EF, 0x0DF2},
    {"KEY14", 0x00EF, 0x0EF1},
    {"KEY15", 0x00EF, 0x0FF0},
    {"KEY16", 0x00EF, 0x10EF},
    {"KEY17", 0x00EF, 0x11EE},
    {"KEY18", 0x00EF, 0x12ED},
    {"KEY19", 0x00EF, 0x13EC},
    {"KEY20", 0x00EF, 0x14EB},
    {"KEY21", 0x00EF, 0x15EA},
    {"KEY22", 0x00EF, 0x16E9},
    {"KEY23", 0x00EF, 0x17E8},
};

#define IR24_KEY_COUNT  (sizeof(s_ir24_keys) / sizeof(s_ir24_keys[0]))
#endif /* APP_IR_TX_ENABLED */

#if APP_IR_RX_ENABLED
static THREAD_HANDLE s_rx_thrd_hdl = NULL;
static IR_HANDLE_T s_ir_handle = NULL;
#endif /* APP_IR_RX_ENABLED */

/* ---------------------------------------------------------------------------
 * Transmitter (software bit-bang NEC)
 * --------------------------------------------------------------------------- */
#if APP_IR_TX_ENABLED
/**
 * @brief Carrier ON for the given duration
 * @param[in] us mark duration in microseconds
 * @return none
 */
STATIC VOID_T __app_ir_mark(uint32_t us)
{
    tkl_pwm_start((TUYA_PWM_NUM_E)s_pwm_ch);
    bk_delay_us(us);
}

/**
 * @brief Carrier OFF for the given duration
 * @param[in] us space duration in microseconds
 * @return none
 */
STATIC VOID_T __app_ir_space(uint32_t us)
{
    tkl_pwm_stop((TUYA_PWM_NUM_E)s_pwm_ch);
    bk_delay_us(us);
}

/**
 * @brief Send a single NEC frame by software bit-bang
 * @param[in] addr NEC address half
 * @param[in] cmd NEC command half
 * @return OPRT_OK on success, OPRT_COM_ERROR if carrier not ready
 */
STATIC OPERATE_RET __app_ir_send_nec(uint16_t addr, uint16_t cmd)
{
    uint8_t bytes[4];
    uint32_t irq_mask = 0;
    uint8_t i = 0;
    uint8_t b = 0;

    if (s_pwm_ch < 0) {
        return OPRT_COM_ERROR;
    }

    bytes[0] = (uint8_t)((addr >> 8) & 0xFFU);
    bytes[1] = (uint8_t)(addr & 0xFFU);
    bytes[2] = (uint8_t)((cmd >> 8) & 0xFFU);
    bytes[3] = (uint8_t)(cmd & 0xFFU);

    irq_mask = tal_system_enter_critical();

    __app_ir_mark(NEC_LEADER_MARK_US);
    __app_ir_space(NEC_LEADER_SPACE_US);

    for (i = 0; i < 4; i++) {
        for (b = 0; b < 8; b++) {
            __app_ir_mark(NEC_BIT_MARK_US);
            if (bytes[i] & (uint8_t)(1U << b)) {
                __app_ir_space(NEC_ONE_SPACE_US);
            } else {
                __app_ir_space(NEC_ZERO_SPACE_US);
            }
        }
    }

    __app_ir_mark(NEC_STOP_MARK_US);
    tkl_pwm_stop((TUYA_PWM_NUM_E)s_pwm_ch);

    tal_system_exit_critical(irq_mask);

    return OPRT_OK;
}

/**
 * @brief Send addr/cmd as a burst of NEC frames
 * @param[in] tag log label (may be NULL)
 * @param[in] addr NEC address half
 * @param[in] cmd NEC command half
 * @return OPRT_OK on success
 */
STATIC OPERATE_RET __app_ir_send_burst(CONST char *tag, uint16_t addr, uint16_t cmd)
{
    uint8_t i = 0;

    for (i = 0; i < IR_FRAME_BURST; i++) {
        __app_ir_send_nec(addr, cmd);
        if ((uint32_t)(i + 1) < (uint32_t)IR_FRAME_BURST) {
            tal_system_sleep(IR_FRAME_GAP_MS);
        }
    }

    PR_INFO("IR TX [%s] addr=0x%04X cmd=0x%04X burst=%u",
            (tag ? tag : "?"), addr, cmd, IR_FRAME_BURST);

    return OPRT_OK;
}

/**
 * @brief Initialize the 38kHz PWM carrier on the IR TX pin (stopped)
 * @return OPRT_OK on success, error code on failure
 */
STATIC OPERATE_RET __app_ir_pwm_init(VOID_T)
{
    TUYA_PWM_BASE_CFG_T pwm_cfg = {
        .polarity = TUYA_PWM_NEGATIVE,
        .duty = IR_PWM_DUTY_PERMYRIAD,
        .frequency = IR_CARRIER_HZ,
    };
    OPERATE_RET rt = OPRT_OK;

    s_pwm_ch = tkl_io_pin_to_func(IR_TX_PIN, TUYA_IO_TYPE_PWM);
    if (s_pwm_ch < 0) {
        PR_ERR("P%u has no PWM, cannot drive IR carrier", IR_TX_PIN);
        return OPRT_NOT_SUPPORTED;
    }

    rt = tkl_pwm_init((TUYA_PWM_NUM_E)s_pwm_ch, &pwm_cfg);
    if (OPRT_OK != rt) {
        PR_ERR("ir pwm init failed ch%d, %d", s_pwm_ch, rt);
        return rt;
    }

    tkl_pwm_stop((TUYA_PWM_NUM_E)s_pwm_ch);
    PR_NOTICE("IR carrier ready: P%u -> pwm ch%d", IR_TX_PIN, s_pwm_ch);

    return OPRT_OK;
}

/**
 * @brief Cycle the 24-key codebook on the TX pin
 * @param[in] args unused
 * @return none
 */
static void __app_ir_tx_task(void *args)
{
    uint32_t index = 0;

    (void)args;

    tal_system_sleep(500);
    PR_NOTICE("IR TX: bit-bang NEC P%u %uHz %u keys %ums",
              IR_TX_PIN, IR_CARRIER_HZ, (uint32_t)IR24_KEY_COUNT, IR_KEY_INTERVAL_MS);

    for (;;) {
        for (index = 0; index < IR24_KEY_COUNT; index++) {
            (void)__app_ir_send_burst(s_ir24_keys[index].name,
                                      s_ir24_keys[index].addr,
                                      s_ir24_keys[index].cmd);
            tal_system_sleep(IR_KEY_INTERVAL_MS);
        }
        PR_NOTICE("---- IR TX cycle done ----");
    }
}

/**
 * @brief Start the IR transmitter background task
 * @return OPRT_OK on success, error code on failure
 */
STATIC OPERATE_RET __app_ir_tx_start(VOID_T)
{
    OPERATE_RET rt = OPRT_OK;
    THREAD_CFG_T thrd_param = {0};

    rt = __app_ir_pwm_init();
    if (OPRT_OK != rt) {
        return rt;
    }

    thrd_param.stackDepth = TASK_IR_STACK_SIZE;
    thrd_param.priority = TASK_IR_PRIORITY;
    thrd_param.thrdname = "app_ir_tx";

    return tal_thread_create_and_start(&s_tx_thrd_hdl, NULL, NULL,
                                       __app_ir_tx_task, NULL, &thrd_param);
}
#endif /* APP_IR_TX_ENABLED */

/* ---------------------------------------------------------------------------
 * Receiver (SDK NEC decode)
 * --------------------------------------------------------------------------- */
#if APP_IR_RX_ENABLED
/**
 * @brief Register IR hardware in receive-only mode
 * @return OPRT_OK on success, error code on failure
 */
STATIC OPERATE_RET __app_ir_recv_register(VOID_T)
{
    IR_DRV_CFG_T hw_cfg = {0};

    hw_cfg.send_pin   = IR_INPUT_INVALID;
    hw_cfg.recv_pin   = IR_RX_PIN;
    hw_cfg.send_timer = IR_INPUT_INVALID;
    hw_cfg.recv_timer = IR_RECV_TIMER;
    hw_cfg.send_duty  = 50;

    return tdd_ir_driver_register(IR_LEARN_DEV_NAME, IR_DRV_SINGLE_TIMER, hw_cfg);
}

/**
 * @brief Open IR device in NEC receive-only mode
 * @return OPRT_OK on success, error code on failure
 */
STATIC OPERATE_RET __app_ir_recv_open(VOID_T)
{
    OPERATE_RET rt = OPRT_OK;
    IR_DEV_CFG_T dev_cfg = {0};

    TUYA_CALL_ERR_RETURN(tdl_ir_dev_find(IR_LEARN_DEV_NAME, &s_ir_handle));

    dev_cfg.ir_mode = IR_MODE_RECV_ONLY;
    dev_cfg.recv_queue_num = 6;
    dev_cfg.recv_buf_size = 512;
    dev_cfg.recv_timeout = 200;
    dev_cfg.prot_opt = IR_PROT_NEC;
    dev_cfg.prot_cfg.nec_cfg.is_nec_msb = 0;
    dev_cfg.prot_cfg.nec_cfg.lead_err = 31;
    dev_cfg.prot_cfg.nec_cfg.logics_err = 46;
    dev_cfg.prot_cfg.nec_cfg.logic0_err = 46;
    dev_cfg.prot_cfg.nec_cfg.logic1_err = 40;
    dev_cfg.prot_cfg.nec_cfg.repeat_err = 24;

    rt = tdl_ir_dev_open(s_ir_handle, &dev_cfg);
    if (OPRT_OK != rt) {
        PR_ERR("ir recv open failed, %d", rt);
    }

    return rt;
}

/**
 * @brief Receive loop: decode and print NEC frames on the RX pin
 * @param[in] args unused
 * @return none
 */
static void __app_ir_rx_task(void *args)
{
    OPERATE_RET rt = OPRT_OK;
    IR_DATA_U *recv = NULL;

    (void)args;

    PR_NOTICE("IR RX: NEC on P%d timer=%d", IR_RX_PIN, IR_RECV_TIMER);

    for (;;) {
        rt = tdl_ir_dev_recv(s_ir_handle, &recv, IR_LEARN_RECV_TIMEOUT);
        if (OPRT_OK != rt || NULL == recv) {
            continue;
        }

        PR_NOTICE("IR RX: addr=0x%04X cmd=0x%04X repeat=%u | byte=0x%02X/0x%02X",
                  recv->nec_data.addr, recv->nec_data.cmd, recv->nec_data.repeat_cnt,
                  (uint32_t)((recv->nec_data.addr >> 8) & 0xFFU),
                  (uint32_t)((recv->nec_data.cmd >> 8) & 0xFFU));

        tdl_ir_dev_recv_release(s_ir_handle, recv);
        recv = NULL;
    }
}

/**
 * @brief Start the IR receiver background task
 * @return OPRT_OK on success, error code on failure
 */
STATIC OPERATE_RET __app_ir_rx_start(VOID_T)
{
    OPERATE_RET rt = OPRT_OK;
    THREAD_CFG_T thrd_param = {0};

    rt = __app_ir_recv_register();
    if (OPRT_OK != rt) {
        PR_ERR("ir recv register failed %d (P%d)", rt, IR_RX_PIN);
        return rt;
    }

    rt = __app_ir_recv_open();
    if (OPRT_OK != rt) {
        return rt;
    }

    thrd_param.stackDepth = TASK_IR_STACK_SIZE;
    thrd_param.priority = TASK_IR_PRIORITY;
    thrd_param.thrdname = "app_ir_rx";

    return tal_thread_create_and_start(&s_rx_thrd_hdl, NULL, NULL,
                                       __app_ir_rx_task, NULL, &thrd_param);
}
#endif /* APP_IR_RX_ENABLED */

/* ---------------------------------------------------------------------------
 * Public API
 * --------------------------------------------------------------------------- */
/**
 * @brief Send one NEC frame burst by key index
 * @param[in] index key index 0..23
 * @return OPRT_OK on success, OPRT_INVALID_PARM or OPRT_NOT_SUPPORTED on error
 */
OPERATE_RET app_ir_led_send_index(UINT8_T index)
{
#if APP_IR_TX_ENABLED
    if (index >= IR24_KEY_COUNT) {
        return OPRT_INVALID_PARM;
    }

    return __app_ir_send_burst(s_ir24_keys[index].name,
                               s_ir24_keys[index].addr,
                               s_ir24_keys[index].cmd);
#else
    (void)index;
    return OPRT_NOT_SUPPORTED;
#endif
}

/**
 * @brief Send one NEC frame burst with explicit addr/cmd
 * @param[in] addr NEC address half
 * @param[in] cmd NEC command half
 * @return OPRT_OK on success, error code on failure
 */
OPERATE_RET app_ir_led_send_raw(uint16_t addr, uint16_t cmd)
{
#if APP_IR_TX_ENABLED
    return __app_ir_send_burst("raw", addr, cmd);
#else
    (void)addr;
    (void)cmd;
    return OPRT_NOT_SUPPORTED;
#endif
}

/**
 * @brief Initialize IR TX/RX and start background tasks
 * @return OPRT_OK on success, error code on failure
 */
OPERATE_RET app_ir_led_init(VOID_T)
{
    OPERATE_RET rt = OPRT_OK;

#if APP_IR_RX_ENABLED
    rt = __app_ir_rx_start();
    if (OPRT_OK != rt) {
        PR_ERR("app ir rx start failed, %d", rt);
        return rt;
    }
#endif

#if APP_IR_TX_ENABLED
    rt = __app_ir_tx_start();
    if (OPRT_OK != rt) {
        PR_ERR("app ir tx start failed, %d", rt);
        return rt;
    }
#endif

    PR_NOTICE("app_ir_led_init ok (tx=%d rx=%d)", APP_IR_TX_ENABLED, APP_IR_RX_ENABLED);
    return OPRT_OK;
}
