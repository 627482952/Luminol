/* Mechanical-Shutter Extra Beep Plugin — shutx.s5p (ABI v3 "S5P3", strict FAT32 8.3)
 *
 * 背景（DC-S5 实机验证的事实）：
 *   固件只在「电子快门」下播放快门提示音：
 *     - 快于 1/15 s  → 槽位 20
 *     - 慢于 1/15 s  → 槽位 14（曝光开始）+ 17（曝光结束）
 *   「机械快门」与「电子前帘」只有物理帘幕声，固件不调用任何提示音槽位。
 *
 * 本插件：让机械快门也有自定义音效。
 *   全按快门（SHUTTER_FULL / b0 0x00000200）→ 调用固件 AUDIO_PlaySound(slot, vol)。
 *
 * 行为（与用户确认的最终版）：
 *   - **一次快门只响一声**（150 ms 去抖），单张 / 慢门 / 连拍都一样。
 *   - 播放槽位可配置（默认 20 = 用户自定义的「呀」）。
 *
 * 为什么不做「连拍逐帧补音」（2026-12-04 实机结论，勿再尝试）：
 *   固件 AUDIO_PlaySound（0x06479B38）与 AUDIO_PlaySoundEx（0x0647994C）均为
 *   **纯排队**投递到声音任务消息队列；0x064783DA 的"停止"消息也无法抢占正在
 *   播放的音，固件没有混音器。逐帧触发会让音效在队列里越积越多（实测连拍
 *   20 次回调 → 10 次播放全部排队，连拍结束后仍在响）。因此只保留「一按一声」。
 *
 * 生命周期（ABI v3 三段式，保持冷/热启 < 150 ms）：
 *   on_register : 纯 RAM —— 绑定服务、注册按键钩子与 UI 条目（无 SD I/O）
 *   on_config_ready : 不需要
 *   on_deinit   : 置停标志（不写 SD、不睡眠）
 *
 * 安全边界：
 *   - 纯调用，ZERO Hook / ZERO 固件内存补丁 / ZERO DMA 缓冲 / ZERO 堆分配。
 *   - 按键回调返回 0（绝不吞掉快门键），不影响拍照。
 *   - Core 在热卸载 / 关机时自动移除本插件的按键钩子与 UI。
 *
 * ⚠️ 电子快门下相机会自己播放槽位音，本插件再播一次会双响，
 *    因此「补音开关」默认关闭；用电子快门时请保持关闭。
 */
#include <stddef.h>
#include <stdint.h>
#include "s5_plugin_abi.h"

/* ============ 常量 ============ */
#define FOURCC_SHTX          0x58485453u /* "SHTX" */
#define VA_AUDIO_PLAY        0x06479B38u /* AUDIO_PlaySound(id, vol: 1=low 2=high 0=mute) */
#define VA_SYSTIM_MS         0x08AB6394u /* RTOS 毫秒时基（sys->tick_ms 不可用时的兜底） */

#define SHTX_DEBOUNCE_MS     150u
#define SHTX_SLOT_MIN        0
#define SHTX_SLOT_MAX        27

typedef void (*audio_play_fn)(uint32_t id, uint32_t vol);

/* ============ 小型状态（.bss < 32 B） ============ */
static S5CoreApi        s_api_store;
static const S5CoreApi *s_api     = 0;
static S5KeyHandle      s_key_h   = S5_KEY_INVALID_HANDLE;
static int32_t          s_on      = 0;    /* 补音开关（默认关，避免电子快门双响） */
static int32_t          s_slot    = 20;   /* 播放槽位 */
static int32_t          s_vol_lvl = 1;    /* 0=低, 1=高 */
static uint32_t         s_plays   = 0u;   /* 已触发次数 */
static uint32_t         s_last_ms = 0u;   /* 去抖时间戳 */

/* ============ 工具 ============ */
static int32_t shutx_get_i32(void *ctx) {
    return ctx ? *(int32_t *)ctx : 0;
}

static void shutx_set_i32(void *ctx, int32_t new_val) {
    if (ctx) *(int32_t *)ctx = new_val;
}

static uint32_t shutx_now_ms(void) {
    if (s_api && s_api->tick_ms) {
        uint32_t v = s_api->tick_ms();
        if (v != 0u) return v;
    }
    return *(const volatile uint32_t *)(uintptr_t)VA_SYSTIM_MS;
}

static void shutx_play(void) {
    audio_play_fn play = (audio_play_fn)(uintptr_t)(VA_AUDIO_PLAY | 1u);
    int32_t slot = s_slot;
    if (slot < SHTX_SLOT_MIN) slot = SHTX_SLOT_MIN;
    if (slot > SHTX_SLOT_MAX) slot = SHTX_SLOT_MAX;
    play((uint32_t)slot, (s_vol_lvl == 0) ? 1u : 2u);
}

/* 无符号十进制输出（不依赖 snprintf） */
static void shutx_u32_str(uint32_t v, char *buf, uint32_t cap, uint32_t *pos) {
    char tmp[11];
    uint32_t n = 0u;
    if (v == 0u) { tmp[n++] = '0'; }
    while (v > 0u && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0u && *pos + 1u < cap) buf[(*pos)++] = tmp[--n];
}

static void shutx_append(const char *s, char *buf, uint32_t cap, uint32_t *pos) {
    while (s && *s && *pos + 1u < cap) buf[(*pos)++] = *s++;
}

/* ============ 按键回调：全按快门，一按一声 ============ */
static int shutx_on_key(void *ctx, const S5KeyEvent *ev) {
    (void)ctx;
    if (!s_on || !ev) return 0;
    if (!(ev->ev_flags & S5_KEY_EV_PRESS)) return 0;
    /* 只在实时取景拍摄界面生效（回放/菜单不触发） */
    if (!(ev->screen_mask & S5_KEY_SCOPE_LIVEVIEW)) return 0;

    uint32_t now = shutx_now_ms();
    if (now != 0u && s_last_ms != 0u && (uint32_t)(now - s_last_ms) < SHTX_DEBOUNCE_MS)
        return 0;                            /* 去抖：一次按下只响一声 */
    s_last_ms = now;

    shutx_play();
    s_plays++;
    return 0;                                /* 关键：绝不吞掉快门键 */
}

static void shutx_fmt_status(void *ctx, char *buf, uint32_t max_len) {
    uint32_t pos = 0u;
    (void)ctx;
    if (!buf || max_len < 4u) return;
    shutx_append("已触发 ", buf, max_len, &pos);
    shutx_u32_str(s_plays, buf, max_len, &pos);
    shutx_append(" 次", buf, max_len, &pos);
    buf[pos] = 0;
}

static void shutx_act_preview(void *ctx) {
    (void)ctx;
    shutx_play();
    s_plays++;
}

static void shutx_act_reset(void *ctx) {
    (void)ctx;
    s_plays = 0u;
}

static const char *const SHTX_VOL_LABELS[2] = { "低", "高" };

/* ============ ABI v3 生命周期 ============ */
static int shutx_on_register(const S5PluginCtx *ctx) {
    if (s5_plugin_bind_api(ctx, &s_api_store) != 0)
        return -1;
    s_api = &s_api_store;

    /* 1. 全按快门按键钩子（旁听，不吞键） */
    if (s_api->key_register) {
        static const S5KeyHookSpec key_spec = {
            .plugin_fourcc = FOURCC_SHTX,
            .key_id        = S5_KEY_ID_SHUTTER_FULL,
            .scope_mask    = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask       = S5_KEY_EV_PRESS,
            .priority      = 5,
            .on_key        = shutx_on_key,
        };
        s_key_h = s_api->key_register(&key_spec);
        if (s_key_h < 0) return -2;
    } else {
        return -3;
    }

    /* 2. UI：一级表「机械快门补音」 */
    if (!s_api->ui_add_l1_tab || !s_api->ui_register_item)
        return -4;

    S5UiHandle l1 = s_api->ui_add_l1_tab("机械快门补音", FOURCC_SHTX);
    if (l1 < 0) return -10;

    static const S5UiItemSpec items[6] = {
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 1u, .kind = S5_UI_TOGGLE,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "补音开关",
            .ctx = &s_on, .get_val = shutx_get_i32, .set_val = shutx_set_i32,
        },
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 2u, .kind = S5_UI_INT,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "播放槽位",
            .ctx = &s_slot, .get_val = shutx_get_i32, .set_val = shutx_set_i32,
            .int_min = SHTX_SLOT_MIN, .int_max = SHTX_SLOT_MAX, .int_step = 1,
        },
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 3u, .kind = S5_UI_ENUM,
            .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
            .label = "音量档",
            .enum_labels = SHTX_VOL_LABELS, .enum_count = 2u,
            .ctx = &s_vol_lvl, .get_val = shutx_get_i32, .set_val = shutx_set_i32,
        },
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 4u, .kind = S5_UI_ACTION,
            .label = "试听当前槽位",
            .on_action = shutx_act_preview,
        },
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 5u, .kind = S5_UI_INFO,
            .flags = S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
            .refresh_ms = 250u,
            .label = "运行状态",
            .format_val = shutx_fmt_status,
        },
        {
            .plugin_fourcc = FOURCC_SHTX, .item_id = 6u, .kind = S5_UI_ACTION,
            .label = "清零计数",
            .on_action = shutx_act_reset,
        },
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        if (s_api->ui_register_item(l1, &items[i]) < 0) return -11;
    }

    if (s_api->trace_push) s_api->trace_push('S');
    if (s_api->log_str) s_api->log_str("[shutx] mechanical-shutter beep ready (one shot = one beep)\n");
    return 0;
}

static void shutx_on_deinit(const S5PluginCtx *ctx, s5_deinit_reason_t reason) {
    (void)ctx;
    (void)reason;                            /* 纯 RAM 状态，无需区分 UNLOAD/POWER_OFF */
    s_on    = 0;
    s_key_h = S5_KEY_INVALID_HANDLE;
}

static const S5PluginDesc g_shutx_desc = {
    .magic           = S5_PLUGIN_DESC_MAGIC,
    .abi_major       = S5_PLUGIN_ABI_MAJOR,
    .name            = "shutx",
    .flags           = S5_PLG_FLAG_NONE,
    .on_register     = shutx_on_register,
    .on_config_ready = 0,
    .on_deinit       = shutx_on_deinit,
};

__attribute__((section(".text.s5_plugin_entry")))
const S5PluginDesc *s5_plugin_entry(void) {
    return &g_shutx_desc;
}
