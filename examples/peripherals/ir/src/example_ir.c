/**
 * @file example_ir.c
 * @brief 24-key RGB LED strip IR remote simulator on P19.
 *        Software bit-bang NEC over a 38kHz PWM carrier (bypasses the SDK
 *        single-timer IR driver, whose per-edge hw-timer restart is too slow
 *        on this board and stretches each pulse to ~100ms).
 * @version 2.0
 * @date 2026-06-03
 * @copyright Copyright (c) Tuya Inc.
 */
#include "tuya_cloud_types.h"
#include "tal_api.h"

#include "tkl_output.h"
#include "tkl_pwm.h"
#include "tkl_pinmux.h"
#include "example_ir.h"

/* ---------------------------------------------------------------------------
 * Macros
 * --------------------------------------------------------------------------- */
#ifndef EXAMPLE_IR_TX_PIN
#define IR_TX_PIN               (19U)
#else
#define IR_TX_PIN               EXAMPLE_IR_TX_PIN
#endif

#define IR_CARRIER_HZ           (38000U)
#define IR_PWM_DUTY_PERMYRIAD   (5000U)   /* 50.00%, range 1..10000 */

/* NEC timing (microseconds) */
#define NEC_LEADER_MARK_US      (9000U)
#define NEC_LEADER_SPACE_US     (4500U)
#define NEC_BIT_MARK_US         (560U)
#define NEC_ZERO_SPACE_US       (560U)
#define NEC_ONE_SPACE_US        (1690U)
#define NEC_STOP_MARK_US        (560U)

#define IR_FRAME_BURST          (2U)      /* repeat each command N frames */
#define IR_FRAME_GAP_MS         (108U)    /* NEC standard frame period (~108ms) */
#define IR_KEY_INTERVAL_MS      (1800U)   /* dwell so each color is clearly visible */
#define IR_BOOT_GAP_MS          (300U)

#define TASK_IR_PRIORITY        THREAD_PRIO_2
#define TASK_IR_STACK_SIZE      4096

/* ---------------------------------------------------------------------------
 * Type definitions
 * --------------------------------------------------------------------------- */
typedef struct {
    const char *name;
    uint16_t addr;
    uint16_t cmd;
} EXAMPLE_IR_KEY_T;

/* ---------------------------------------------------------------------------
 * External symbols
 * --------------------------------------------------------------------------- */
extern void bk_delay_us(uint32_t us);

/* ---------------------------------------------------------------------------
 * File scope variables
 * --------------------------------------------------------------------------- */
static THREAD_HANDLE sg_ir_thrd_hdl = NULL;
static int sg_pwm_ch = -1;

/*
 * WLED IR24_OLD: most common cheap 24-key RGB strip remote (0xFFxxxx).
 * addr/cmd are the two 16-bit halves of the 32-bit NEC frame
 * (bytes sent LSB-first: addr_hi, addr_lo, cmd_hi, cmd_lo).
 *
 * Demo-friendly order: ON first, then colors, brightness/effects, OFF last,
 * so a full cycle reads like "turn on -> walk colors -> dim -> effects -> off".
 * Index 0 is ON and is re-asserted at the start of every cycle.
 */
#define IR24_OLD_ON_INDEX   (0U)

static CONST EXAMPLE_IR_KEY_T s_ir24_old_keys[] = {
    {"ON",       0x00FF, 0xB04F},
    {"RED",      0x00FF, 0x9867},
    {"ORANGE",   0x00FF, 0x02FD},
    {"YELLOW",   0x00FF, 0x38C7},
    {"GREEN",    0x00FF, 0xD827},
    {"CYAN",     0x00FF, 0x7887},
    {"BLUE",     0x00FF, 0x8877},
    {"PURPLE",   0x00FF, 0x20DF},
    {"PINK",     0x00FF, 0xF00F},
    {"WHITE",    0x00FF, 0xA857},
    {"REDDISH",  0x00FF, 0xE817},
    {"YELLOWISH",0x00FF, 0x50AF},
    {"GREENISH", 0x00FF, 0x48B7},
    {"TURQUOISE",0x00FF, 0x32CD},
    {"AQUA",     0x00FF, 0x28D7},
    {"DEEPBLUE", 0x00FF, 0x6897},
    {"MAGENTA",  0x00FF, 0x708F},
    {"BRI+",     0x00FF, 0x906F},
    {"BRI-",     0x00FF, 0xB847},
    {"FLASH",    0x00FF, 0xB24D},
    {"STROBE",   0x00FF, 0x00FF},
    {"FADE",     0x00FF, 0x58A7},
    {"SMOOTH",   0x00FF, 0x30CF},
    {"OFF",      0x00FF, 0xF807},
};

#define IR24_OLD_KEY_COUNT  (sizeof(s_ir24_old_keys) / sizeof(s_ir24_old_keys[0]))

/* WLED IR24 (0xF7xxxx) codebook for newer/WLED-style remotes */
static CONST EXAMPLE_IR_KEY_T s_ir24_f7_keys[] = {
    {"F7-ON",    0xF708, 0xC03F},
    {"F7-OFF",   0xF708, 0x40BF},
    {"F7-RED",   0xF708, 0x20DF},
    {"F7-GREEN", 0xF708, 0xA05F},
    {"F7-BLUE",  0xF708, 0x609F},
    {"F7-WHITE", 0xF708, 0xE01F},
};

#define IR24_F7_KEY_COUNT  (sizeof(s_ir24_f7_keys) / sizeof(s_ir24_f7_keys[0]))

/* ---------------------------------------------------------------------------
 * Function implementations
 * --------------------------------------------------------------------------- */
/**
 * @brief Carrier ON for the given duration
 * @param[in] us mark duration in microseconds
 * @return none
 * @note Must run with scheduler interrupts masked for stable timing.
 */
STATIC VOID_T __ir_mark(uint32_t us)
{
    tkl_pwm_start((TUYA_PWM_NUM_E)sg_pwm_ch);
    bk_delay_us(us);
}

/**
 * @brief Carrier OFF for the given duration
 * @param[in] us space duration in microseconds
 * @return none
 * @note Must run with scheduler interrupts masked for stable timing.
 */
STATIC VOID_T __ir_space(uint32_t us)
{
    tkl_pwm_stop((TUYA_PWM_NUM_E)sg_pwm_ch);
    bk_delay_us(us);
}

/**
 * @brief Send a single NEC frame by software bit-bang
 * @param[in] addr NEC address half (16-bit)
 * @param[in] cmd NEC command half (16-bit)
 * @return OPRT_OK on success
 * @note Bytes are transmitted LSB-first as {addr_hi, addr_lo, cmd_hi, cmd_lo}.
 *       The whole frame (~68ms) runs in a critical section to avoid task
 *       preemption corrupting the waveform.
 */
STATIC OPERATE_RET __ir_send_nec(uint16_t addr, uint16_t cmd)
{
    uint8_t bytes[4];
    uint32_t irq_mask = 0;
    uint8_t i = 0;
    uint8_t b = 0;

    if (sg_pwm_ch < 0) {
        return OPRT_COM_ERROR;
    }

    bytes[0] = (uint8_t)((addr >> 8) & 0xFFU);
    bytes[1] = (uint8_t)(addr & 0xFFU);
    bytes[2] = (uint8_t)((cmd >> 8) & 0xFFU);
    bytes[3] = (uint8_t)(cmd & 0xFFU);

    irq_mask = tal_system_enter_critical();

    __ir_mark(NEC_LEADER_MARK_US);
    __ir_space(NEC_LEADER_SPACE_US);

    for (i = 0; i < 4; i++) {
        for (b = 0; b < 8; b++) {
            __ir_mark(NEC_BIT_MARK_US);
            if (bytes[i] & (uint8_t)(1U << b)) {
                __ir_space(NEC_ONE_SPACE_US);
            } else {
                __ir_space(NEC_ZERO_SPACE_US);
            }
        }
    }

    __ir_mark(NEC_STOP_MARK_US);
    tkl_pwm_stop((TUYA_PWM_NUM_E)sg_pwm_ch);

    tal_system_exit_critical(irq_mask);

    return OPRT_OK;
}

/**
 * @brief Send a key command as a burst of repeated NEC frames
 * @param[in] key key descriptor
 * @return OPRT_OK on success
 */
STATIC OPERATE_RET __ir_send_key(CONST EXAMPLE_IR_KEY_T *key)
{
    uint8_t i = 0;
    SYS_TIME_T t0 = 0;

    if (NULL == key) {
        return OPRT_INVALID_PARM;
    }

    t0 = tal_system_get_millisecond();
    for (i = 0; i < IR_FRAME_BURST; i++) {
        __ir_send_nec(key->addr, key->cmd);
        if ((uint32_t)(i + 1) < (uint32_t)IR_FRAME_BURST) {
            tal_system_sleep(IR_FRAME_GAP_MS);
        }
    }

    PR_INFO("IR24 [%s] addr=0x%04X cmd=0x%04X burst=%u cost=%ums",
            key->name, key->addr, key->cmd, IR_FRAME_BURST,
            (UINT32_T)(tal_system_get_millisecond() - t0));

    return OPRT_OK;
}

/**
 * @brief Boot: turn the strip ON once from both codebooks
 * @return none
 */
STATIC VOID_T __ir_boot_on(VOID_T)
{
    PR_NOTICE("IR boot: send ON (OLD24 + F7)");
    (void)__ir_send_key(&s_ir24_old_keys[IR24_OLD_ON_INDEX]);
    tal_system_sleep(IR_BOOT_GAP_MS);
    (void)__ir_send_key(&s_ir24_f7_keys[0]);
    tal_system_sleep(IR_BOOT_GAP_MS);
}

/**
 * @brief Walk the 24-key codebook slowly, one key at a time
 * @param[in] args unused
 * @return none
 * @note Each cycle re-asserts ON first so color keys land while the strip is
 *       on, then dwells IR_KEY_INTERVAL_MS per key so each effect is visible.
 */
static void __ir_example_task(void *args)
{
    uint32_t index = 0;

    (void)args;

    PR_NOTICE("IR24 demo: bit-bang NEC, TX P%u, %uHz, %u keys, dwell %ums",
              IR_TX_PIN, IR_CARRIER_HZ, (uint32_t)IR24_OLD_KEY_COUNT, IR_KEY_INTERVAL_MS);

    tal_system_sleep(300);
    __ir_boot_on();
    tal_system_sleep(500);

    for (;;) {
        for (index = 0; index < IR24_OLD_KEY_COUNT; index++) {
            (void)__ir_send_key(&s_ir24_old_keys[index]);
            tal_system_sleep(IR_KEY_INTERVAL_MS);
        }

        PR_NOTICE("---- cycle done, restart from ON ----");
        tal_system_sleep(IR_KEY_INTERVAL_MS);
    }
}

/**
 * @brief Initialize the 38kHz PWM carrier on the IR TX pin (stopped)
 * @return OPRT_OK on success
 */
STATIC OPERATE_RET __ir_pwm_init(VOID_T)
{
    TUYA_PWM_BASE_CFG_T pwm_cfg = {
        .polarity = TUYA_PWM_NEGATIVE,
        .duty = IR_PWM_DUTY_PERMYRIAD,
        .frequency = IR_CARRIER_HZ,
    };
    OPERATE_RET rt = OPRT_OK;

    sg_pwm_ch = tkl_io_pin_to_func(IR_TX_PIN, TUYA_IO_TYPE_PWM);
    if (sg_pwm_ch < 0) {
        PR_ERR("P%u has no PWM function, cannot drive IR carrier", IR_TX_PIN);
        return OPRT_NOT_SUPPORTED;
    }

    rt = tkl_pwm_init((TUYA_PWM_NUM_E)sg_pwm_ch, &pwm_cfg);
    if (OPRT_OK != rt) {
        PR_ERR("ir pwm init failed on ch%d, %d", sg_pwm_ch, rt);
        return rt;
    }

    tkl_pwm_stop((TUYA_PWM_NUM_E)sg_pwm_ch);
    PR_NOTICE("IR carrier ready: P%u -> pwm ch%d", IR_TX_PIN, sg_pwm_ch);

    return OPRT_OK;
}

/**
 * @brief Application entry
 * @return none
 */
void user_main()
{
    OPERATE_RET rt = OPRT_OK;
    THREAD_CFG_T thrd_param = {0};

    tal_log_init(TAL_LOG_LEVEL_DEBUG, 4096, (TAL_LOG_OUTPUT_CB)tkl_log_output);

    PR_NOTICE("Application information:");
    PR_NOTICE("Project name:        %s", PROJECT_NAME);
    PR_NOTICE("App version:         %s", PROJECT_VERSION);
    PR_NOTICE("Compile time:        %s", __DATE__);
    PR_NOTICE("TuyaOpen version:    %s", OPEN_VERSION);
    PR_NOTICE("Platform chip:       %s", PLATFORM_CHIP);
    PR_NOTICE("Platform board:      %s", PLATFORM_BOARD);

    rt = __ir_pwm_init();
    if (OPRT_OK != rt) {
        return;
    }

    thrd_param.stackDepth = TASK_IR_STACK_SIZE;
    thrd_param.priority = TASK_IR_PRIORITY;
    thrd_param.thrdname = "ir24";
    TUYA_CALL_ERR_LOG(tal_thread_create_and_start(&sg_ir_thrd_hdl, NULL, NULL,
                                                    __ir_example_task, NULL, &thrd_param));

    return;
}

#if OPERATING_SYSTEM == SYSTEM_LINUX
void main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    user_main();

    while (1) {
        tal_system_sleep(500);
    }
}
#else

static THREAD_HANDLE ty_app_thread = NULL;

/**
 * @brief Tuya application thread
 * @param[in] arg unused
 * @return none
 */
static void tuya_app_thread(void *arg)
{
    (void)arg;
    user_main();

    tal_thread_delete(ty_app_thread);
    ty_app_thread = NULL;
}

void tuya_app_main(void)
{
    THREAD_CFG_T thrd_param = {0};

    thrd_param.stackDepth = 1024 * 4;
    thrd_param.priority = THREAD_PRIO_1;
    thrd_param.thrdname = "tuya_app_main";
    tal_thread_create_and_start(&ty_app_thread, NULL, NULL, tuya_app_thread, NULL, &thrd_param);
}
#endif
