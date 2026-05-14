/**
 * @file app_odo.c
 * @brief 基于速度积分的总里程/小计里程与掉电保存。
 *
 * 设计说明：
 * 1) 速度来源：g_yxt_data.speed（单位 km/h，已由协议层滤波）；
 * 2) 积分方式：按 dt_ms 做定点积分，避免浮点与累计误差；
 * 3) 保存策略：RUN 期间只置“待保存”标志，持续上电时按周期落盘；
 *    速度归零不立即写 Flash，OFF 入口或显式请求仍立即保存，优先保障显示刷新稳定性；
 * 4) 存储方式：使用 BSP Flash 用户页中的偏移区，避免覆盖 NFC 白名单数据。
 */
#include "app_odo.h"

#include "sys_config.h"
#include "yxt_proto.h"
#include "bsp_flash.h"
#include "app_work.h"

#include <string.h>

/* 系统 1ms Tick，由定时器中断维护。 */
extern volatile uint32_t sys_tick_1ms;

#ifndef FEATURE_QS500_ODO
#define FEATURE_QS500_ODO                (0U)
#endif

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_ODO

#ifndef APP_ODO_FLASH_OFFSET
/* 里程存储在参数页中的偏移（字节）：默认 128，避开 NFC 当前头部与卡槽区域。 */
#define APP_ODO_FLASH_OFFSET             (128U)
#endif
#ifndef APP_ODO_SAVE_STEP_01KM
/* 里程变化保存步进：每增加 N*0.1km 置位“需要保存”标志（不在 RUN 立即写 Flash）。 */
#define APP_ODO_SAVE_STEP_01KM           (1U)
#endif
#ifndef APP_ODO_PERIODIC_SAVE_MS
/* 持续上电时的周期保存间隔，单位 ms。 */
#define APP_ODO_PERIODIC_SAVE_MS         (300000UL)
#endif
#ifndef QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST
/* 清零功能联调开关：1=忽略 YXT 速度并固定按 0km/h 处理；0=使用真实 YXT 速度。 */
#define QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST (0U)
#endif

/* 每 0.1km 对应的毫米数。 */
#define APP_ODO_MM_PER_01KM              (100000UL)
/* 定点积分比例：distance_mm = speed_kmh * dt_ms * 5 / 18。 */
#define APP_ODO_MM_NUM_MUL               (5ULL)
#define APP_ODO_MM_NUM_DIV               (18ULL)
/* 里程存储格式标识与版本。 */
#define APP_ODO_STORE_MAGIC              (0x314F444FU) /* "ODO1" */
#define APP_ODO_STORE_VERSION            (0x01U)

/**
 * @brief Flash 持久化结构。
 * @note 固定长度结构，后续扩展请升级 version 并保留兼容读取逻辑。
 */
typedef struct {
    uint32_t magic;          /* 魔数，用于识别存储块有效性。 */
    uint8_t  version;        /* 存储版本号。 */
    uint8_t  reserved0;
    uint8_t  reserved1;
    uint8_t  reserved2;
    uint32_t total_01km;     /* 总里程，单位 0.1km。 */
    uint32_t trip_01km;      /* 小计里程，单位 0.1km。 */
    uint32_t total_mm_res;   /* 总里程余数，单位 mm。 */
    uint32_t trip_mm_res;    /* 小计里程余数，单位 mm。 */
    uint16_t crc16;          /* 结构头到余数字段的 CRC16。 */
    uint16_t reserved3;
} App_ODO_Store_t;

/* 里程状态全局对象。 */
App_ODO_Status_t g_app_odo_status = {0};

/* 积分器分子累加器：保留未除尽的小数，保证长期积分不丢精度。 */
static uint64_t s_odo_mm_num_acc = 0ULL;
/* 上一次积分时间戳（ms）。 */
static uint32_t s_odo_last_calc_ms = 0U;
/* 最近一次保存时的总里程（0.1km），用于步进保存判断。 */
static uint32_t s_odo_last_saved_01km = 0U;
/* 最近一次 Flash 保存时间戳（ms），用于持续上电周期保存。 */
static uint32_t s_odo_last_save_ms = 0U;
/* 保存请求标志：由步进/定时/下电触发。 */
static bool s_odo_save_pending = false;

/**
 * @brief 计算 CRC16（Modbus 多项式 0xA001）。
 */
static uint16_t App_ODO_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

/**
 * @brief 获取 ODO 存储块在参数页中的绝对地址。
 */
static uint32_t App_ODO_GetStoreAddr(void)
{
    return (BSP_FLASH_USER_START_ADDR + APP_ODO_FLASH_OFFSET);
}

/**
 * @brief 校验 ODO 存储偏移与长度是否仍落在参数页范围内。
 */
static bool App_ODO_IsStoreLayoutValid(void)
{
    uint32_t addr = App_ODO_GetStoreAddr();
    return BSP_Flash_IsRangeValid(addr, (uint32_t)sizeof(App_ODO_Store_t));
}

/**
 * @brief 归一化里程余数，确保范围在 [0, 100000)。
 */
static void App_ODO_NormalizeResidue(void)
{
    if (g_app_odo_status.total_mm_res >= APP_ODO_MM_PER_01KM) {
        uint32_t carry = g_app_odo_status.total_mm_res / APP_ODO_MM_PER_01KM;
        g_app_odo_status.total_01km += carry;
        g_app_odo_status.total_mm_res %= APP_ODO_MM_PER_01KM;
    }

    if (g_app_odo_status.trip_mm_res >= APP_ODO_MM_PER_01KM) {
        uint32_t carry = g_app_odo_status.trip_mm_res / APP_ODO_MM_PER_01KM;
        g_app_odo_status.trip_01km += carry;
        g_app_odo_status.trip_mm_res %= APP_ODO_MM_PER_01KM;
    }
}

/**
 * @brief 从 Flash 加载里程存档。
 */
static bool App_ODO_LoadFromFlash(void)
{
    App_ODO_Store_t store = {0};
    uint16_t crc_calc;
    uint32_t addr = App_ODO_GetStoreAddr();

    if (!App_ODO_IsStoreLayoutValid()) {
        return false;
    }

    if (BSP_Flash_Read(addr, (uint8_t *)&store, (uint32_t)sizeof(store)) != BSP_FLASH_OK) {
        return false;
    }

    if (store.magic != APP_ODO_STORE_MAGIC) {
        return false;
    }
    if (store.version != APP_ODO_STORE_VERSION) {
        return false;
    }

    crc_calc = App_ODO_Crc16((const uint8_t *)&store, (uint16_t)(sizeof(store) - sizeof(store.crc16) - sizeof(store.reserved3)));
    if (crc_calc != store.crc16) {
        return false;
    }

    g_app_odo_status.total_01km = store.total_01km;
    g_app_odo_status.total_mm_res = store.total_mm_res;
#if defined(PROJECT_TARGET_QS500)
    /* QS500 需求：小计里程按“每次上下电清零”处理，不从 Flash 恢复。 */
    g_app_odo_status.trip_01km = 0U;
    g_app_odo_status.trip_mm_res = 0U;
#else
    g_app_odo_status.trip_01km = store.trip_01km;
    g_app_odo_status.trip_mm_res = store.trip_mm_res;
#endif
    App_ODO_NormalizeResidue();
    g_app_odo_status.loaded_from_flash = true;
    return true;
}

/**
 * @brief 保存当前里程到 Flash。
 */
static bool App_ODO_SaveToFlash(void)
{
    App_ODO_Store_t store;
    uint32_t addr = App_ODO_GetStoreAddr();
    uint16_t crc_calc;

    if (!App_ODO_IsStoreLayoutValid()) {
        return false;
    }

    memset(&store, 0, sizeof(store));
    store.magic = APP_ODO_STORE_MAGIC;
    store.version = APP_ODO_STORE_VERSION;
    store.total_01km = g_app_odo_status.total_01km;
    store.trip_01km = g_app_odo_status.trip_01km;
    store.total_mm_res = g_app_odo_status.total_mm_res;
    store.trip_mm_res = g_app_odo_status.trip_mm_res;
    crc_calc = App_ODO_Crc16((const uint8_t *)&store, (uint16_t)(sizeof(store) - sizeof(store.crc16) - sizeof(store.reserved3)));
    store.crc16 = crc_calc;

    if (BSP_Flash_WriteBytes(addr, (const uint8_t *)&store, (uint32_t)sizeof(store)) != BSP_FLASH_OK) {
        return false;
    }

    s_odo_last_saved_01km = g_app_odo_status.total_01km;
    s_odo_last_save_ms = sys_tick_1ms;
    s_odo_save_pending = false;
    return true;
}

/**
 * @brief 用当前速度做一次 dt_ms 积分并更新里程。
 */
static void App_ODO_IntegrateSpeed(uint8_t speed_kmh, uint32_t dt_ms)
{
    uint64_t delta_num;
    uint32_t delta_mm;

    /* 定点积分：
     * distance_mm = speed_kmh * dt_ms * 5 / 18
     * 与示例工程 1 秒周期 speed*278 的思路一致，但这里按真实 dt 积分且保留余数，误差更小。
     */
    delta_num = ((uint64_t)speed_kmh) * ((uint64_t)dt_ms) * APP_ODO_MM_NUM_MUL;
    s_odo_mm_num_acc += delta_num;

    delta_mm = (uint32_t)(s_odo_mm_num_acc / APP_ODO_MM_NUM_DIV);
    s_odo_mm_num_acc %= APP_ODO_MM_NUM_DIV;
    if (delta_mm == 0U) {
        return;
    }

    g_app_odo_status.total_mm_res += delta_mm;
    g_app_odo_status.trip_mm_res += delta_mm;
    App_ODO_NormalizeResidue();
}

void App_ODO_Init(void)
{
    memset(&g_app_odo_status, 0, sizeof(g_app_odo_status));
    s_odo_mm_num_acc = 0ULL;
    s_odo_last_calc_ms = sys_tick_1ms;
    s_odo_last_saved_01km = 0U;
    s_odo_last_save_ms = sys_tick_1ms;
    s_odo_save_pending = false;

    if (!App_ODO_LoadFromFlash()) {
        /* 首次上电或存档损坏时从 0 起步，并立即写入一份默认存档。 */
        g_app_odo_status.total_01km = 0U;
        g_app_odo_status.trip_01km = 0U;
        g_app_odo_status.total_mm_res = 0U;
        g_app_odo_status.trip_mm_res = 0U;
        g_app_odo_status.loaded_from_flash = false;
        s_odo_save_pending = true;
        (void)App_ODO_SaveToFlash();
    } else {
        s_odo_last_saved_01km = g_app_odo_status.total_01km;
    }
}

void App_ODO_Task(void)
{
    uint32_t now_ms = sys_tick_1ms;
    uint32_t dt_ms = now_ms - s_odo_last_calc_ms;
    uint8_t speed_kmh = g_yxt_data.speed;

    if (dt_ms == 0U) {
        return;
    }
    s_odo_last_calc_ms = now_ms;
#if defined(PROJECT_TARGET_QS500) && (QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST == 1U)
    speed_kmh = 0U;
#endif

    /* 累计规则（按当前需求）：只要 YXT 速度>0 就累计；速度为 0 不累计。 */
    if (speed_kmh > 0U) {
        App_ODO_IntegrateSpeed(speed_kmh, dt_ms);

        /* 步进保存触发：总里程每增长 N*0.1km 即置位保存请求。 */
        if ((g_app_odo_status.total_01km - s_odo_last_saved_01km) >= APP_ODO_SAVE_STEP_01KM) {
            s_odo_save_pending = true;
        }
    }

    if (s_odo_save_pending &&
        App_Work_IsMode(APP_WORK_MODE_WORK) &&
        ((now_ms - s_odo_last_save_ms) >= APP_ODO_PERIODIC_SAVE_MS)) {
        /* 持续上电时按周期保存，避免速度归零瞬间擦写 Flash 造成显示抖动。 */
        (void)App_ODO_SaveToFlash();
    }
}

void App_ODO_RequestSaveNow(void)
{
    s_odo_save_pending = true;
    (void)App_ODO_SaveToFlash();
}

void App_ODO_ClearTrip(void)
{
    g_app_odo_status.trip_01km = 0U;
    g_app_odo_status.trip_mm_res = 0U;
    s_odo_save_pending = true;
    /* 清小计若发生在 RUN，先只置位；等下电或显式请求再写，避免影响显示扫描。 */
    if (!App_Work_IsMode(APP_WORK_MODE_WORK)) {
        (void)App_ODO_SaveToFlash();
    }
}

void App_ODO_ClearAll(void)
{
    g_app_odo_status.total_01km = 0U;
    g_app_odo_status.trip_01km = 0U;
    g_app_odo_status.total_mm_res = 0U;
    g_app_odo_status.trip_mm_res = 0U;
    s_odo_mm_num_acc = 0ULL;
    s_odo_last_saved_01km = 0U;
    s_odo_save_pending = true;
    (void)App_ODO_SaveToFlash();
}

uint32_t App_ODO_GetTotal01km(void)
{
    return g_app_odo_status.total_01km;
}

uint32_t App_ODO_GetTrip01km(void)
{
    return g_app_odo_status.trip_01km;
}

#else

/* 非 QS500 或未启用里程功能时提供同名空实现，避免上层分散条件编译。 */
App_ODO_Status_t g_app_odo_status = {0};
void App_ODO_Init(void) {}
void App_ODO_Task(void) {}
void App_ODO_RequestSaveNow(void) {}
void App_ODO_ClearTrip(void) {}
void App_ODO_ClearAll(void) {}
uint32_t App_ODO_GetTotal01km(void) { return 0U; }
uint32_t App_ODO_GetTrip01km(void) { return 0U; }

#endif
