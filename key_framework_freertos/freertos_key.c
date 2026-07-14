/**
 * @file    freertos_key.c
 * @brief   FreeRTOS 按键框架 - 实现文件
 * 
 * 最终修复：
 * 1. 双击在松开时触发
 * 2. 统一使用 pdMS_TO_TICKS()
 * 3. 删除死字段 stable_level 和 last_event_tick
 * 
 * @date    2026-07-12
 */

#include "freertos_key.h"
#include "hw_key.h"

/* ==========================================
 * 内部宏定义
 * ========================================== */

#define STATE_IDLE          0
#define STATE_PRESSED       1   // 按下消抖
#define STATE_DOWN          2   // 确认按下
#define STATE_UP            3   // 松开（等待双击）
#define STATE_DOUBLE_CHECK  4   // 双击消抖
#define STATE_LONG_PRESS    5   // 长按中

/* ==========================================
 * 静态变量
 * ========================================== */

static QueueHandle_t xKeyQueue = NULL;

static KeyConfig key_config = {
    .active_level = 0,
    .debounce_ms = 20,
    .click_max_ms = 200,
    .double_click_gap_ms = 300,
    .long_press_ms = 1000,
    .repeat_ms = 200,
};

/* 按键运行时状态 */
typedef struct {
    uint8_t     state;          // 状态机状态
    uint32_t    state_tick;     // 进入当前状态的 tick
    uint8_t     click_count;    // 单击计数
} KeyState;

static KeyState key_states[KEY_ID_MAX];

/* 按键缓存 */
static KEY_STATUS key_cache;

/* ==========================================
 * 硬件抽象层
 * ========================================== */

static void key_read_all(void)
{
    key_cache = key_scan();
}

static uint8_t key_get_level(KeyID id)
{
    uint8_t raw = 0;
    
    switch (id)
    {
    case KEY_ID_UP:     raw = key_cache.up;     break;
    case KEY_ID_DOWN:   raw = key_cache.down;   break;
    case KEY_ID_LEFT:   raw = key_cache.left;   break;
    case KEY_ID_RIGHT:  raw = key_cache.right;  break;
    case KEY_ID_MID:    raw = key_cache.mid;    break;
    default:            return 0;
    }
    
    return (key_config.active_level == 0) ? (raw == 0) : raw;
}

static void key_send_event(KeyID id, KeyEvent event)
{
    KeyEvent_t evt = {
        .id = id,
        .event = event,
        .tick = xTaskGetTickCount()
    };
    
    if (xKeyQueue != NULL)
    {
        xQueueSend(xKeyQueue, &evt, 0);
    }
}

/* ==========================================
 * 公共 API 实现
 * ========================================== */

BaseType_t Key_Init(const KeyConfig *config)
{
    if (config != NULL)
    {
        key_config = *config;
    }
    
    if (xKeyQueue == NULL)
    {
        xKeyQueue = xQueueCreate(KEY_QUEUE_LENGTH, sizeof(KeyEvent_t));
        if (xKeyQueue == NULL)
        {
            return pdFALSE;
        }
    }
    
    for (int i = 0; i < KEY_ID_MAX; i++)
    {
        key_states[i].state = STATE_IDLE;
        key_states[i].state_tick = 0;
        key_states[i].click_count = 0;
    }
    
    return pdTRUE;
}

/**
 * @brief 按键扫描任务（核心）
 * 
 * 状态机：
 * 
 * IDLE → PRESSED (消抖) → DOWN
 *                              ↓
 *               ┌──────────────┴──────────────┐
 *               ↓                              ↓
 *             UP (双击等待)                LONG_PRESS
 *               ↓                              ↓
 *          DOUBLE_CHECK (消抖)              连按/松开
 *               ↓
 *          双击松开时触发
 */
void Key_ScanTask(void)
{
    uint32_t now = xTaskGetTickCount();
    
    key_read_all();  // 只读一次
    
    for (int i = 0; i < KEY_ID_MAX; i++)
    {
        KeyState *ks = &key_states[i];
        uint8_t level = key_get_level((KeyID)i);
        
        switch (ks->state)
        {
        /* 空闲 */
        case STATE_IDLE:
            if (level)
            {
                ks->state = STATE_PRESSED;
                ks->state_tick = now;
            }
            break;
        
        /* 按下消抖 */
        case STATE_PRESSED:
            if (level)
            {
                if ((now - ks->state_tick) >= pdMS_TO_TICKS(key_config.debounce_ms))
                {
                    ks->state = STATE_DOWN;
                    ks->state_tick = now;
                    ks->click_count = 0;
                }
            }
            else
            {
                ks->state = STATE_IDLE;
            }
            break;
        
        /* 确认按下 - 等待松开或长按 */
        case STATE_DOWN:
            if (!level)
            {
                // 松开
                if ((now - ks->state_tick) < pdMS_TO_TICKS(key_config.click_max_ms))
                {
                    // 短按松开，进入双击等待
                    ks->state = STATE_UP;
                    ks->state_tick = now;
                    ks->click_count++;
                }
                else
                {
                    // 长按松开
                    key_send_event((KeyID)i, KEY_EVT_LONG_RELEASE);
                    ks->state = STATE_IDLE;
                }
            }
            else
            {
                // 仍然按下，检查长按
                if ((now - ks->state_tick) >= pdMS_TO_TICKS(key_config.long_press_ms))
                {
                    key_send_event((KeyID)i, KEY_EVT_LONG_PRESS);
                    ks->state = STATE_LONG_PRESS;
                    ks->state_tick = now;
                }
            }
            break;
        
        /* 松开 - 等待双击 */
        case STATE_UP:
            if (level)
            {
                // 再次按下，进入双击消抖
                ks->state = STATE_DOUBLE_CHECK;
                ks->state_tick = now;
                ks->click_count++;
            }
            else if ((now - ks->state_tick) >= pdMS_TO_TICKS(key_config.double_click_gap_ms))
            {
                // 超时，确认单击
                if (ks->click_count == 1)
                {
                    key_send_event((KeyID)i, KEY_EVT_CLICK);
                }
                ks->state = STATE_IDLE;
            }
            break;
        
        /* 双击消抖 - 等待松开时触发 */
        case STATE_DOUBLE_CHECK:
            if (level)
            {
                // 持续按下，等待消抖
                if ((now - ks->state_tick) >= pdMS_TO_TICKS(key_config.debounce_ms))
                {
                    // 消抖完成，但不触发事件，等待松开
                    // 保持在这个状态，等松开时再触发
                }
            }
            else
            {
                // 松开：双击消抖通过，触发双击事件
                key_send_event((KeyID)i, KEY_EVT_DOUBLE_CLICK);
                ks->state = STATE_IDLE;
            }
            break;
        
        /* 长按中 */
        case STATE_LONG_PRESS:
            if (!level)
            {
                key_send_event((KeyID)i, KEY_EVT_LONG_RELEASE);
                ks->state = STATE_IDLE;
            }
            else if ((now - ks->state_tick) >= pdMS_TO_TICKS(key_config.repeat_ms))
            {
                key_send_event((KeyID)i, KEY_EVT_REPEAT);
                ks->state_tick = now;
            }
            break;
        
        default:
            ks->state = STATE_IDLE;
            break;
        }
    }
}

BaseType_t Key_GetEvent(KeyEvent_t *evt)
{
    if (xKeyQueue == NULL || evt == NULL)
        return pdFALSE;
    
    return xQueueReceive(xKeyQueue, evt, 0);
}

BaseType_t Key_WaitEvent(KeyEvent_t *evt, TickType_t timeout)
{
    if (xKeyQueue == NULL || evt == NULL)
        return pdFALSE;
    
    return xQueueReceive(xKeyQueue, evt, timeout);
}

QueueHandle_t Key_GetQueue(void)
{
    return xKeyQueue;
}