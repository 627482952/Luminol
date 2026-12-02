/* Lumix DC-S5 (V2.9) DevKit Unified Core Physical Key Hook Service (Zero-FPU)
 *
 * Centralizes:
 *   1. Hardware-verified catalog of all DC-S5 physical buttons, dials, joysticks,
 *      grip/lens switches, and touch-back softkeys (`s5_key_get_desc`).
 *   2. Exact Panasonic GUI screen classification (`s5_key_get_screen_state`).
 *   3. Priority-ordered plugin key dispatch (`s5_key_dispatch_pkt`) wired into
 *      Core's master poll gate (0x06642F5C) & 4-way anti-penetration interceptors
 *      (0x0663EB5A / 0x0663E87E / 0x0663FE34 / 0x0663E3A6).
 */
#include "s5_key_abi.h"
#include "s5_ui_abi.h"
#include "s5_sdk.h"

#define S5_VA_GUI_SCREEN_ID    0x08A9288Cu
#define S5_GUI_SCREEN_LIVEVIEW 0x1001u
#define S5_VA_GUI_LV_ACTIVE    0x08A928B4u
#define S5_VA_GUI_DISP_EN      0x08AA0F96u
#define S5_VA_GUI_DISP_SUPP    0x08AA0FF8u
#define S5_VA_UI_MODE_REC      0x08AA1110u
#define S5_VA_UI_MODE_BUSY     0x08AA1120u
#define S5_VA_LV_DISP_MODE     0x08AA0CA7u

typedef struct {
    uint8_t       used;
    uint8_t       active;
    int8_t        owner_slot;
    uint8_t       pad;
    uint32_t      order;
    S5KeyHookSpec spec;
} S5KeySlot;

static S5KeySlot s_slots[S5_KEY_MAX_HOOKS];
static int32_t   s_loading_owner = -1;
static uint32_t  s_next_order    = 1u;

#ifdef S5_HOST_TEST
static uint16_t s_test_screen_id = S5_GUI_SCREEN_LIVEVIEW;
static uint32_t s_test_rec       = 1u;
static uint32_t s_test_busy      = 0u;
static uint32_t s_test_lv_act    = 1u;
static uint8_t  s_test_disp_en   = 1u;
static uint32_t s_test_disp_supp = 0u;
static uint8_t  s_test_disp_mode = 1u;

void s5_key_test_set_screen(uint16_t screen_id, uint32_t rec, uint32_t busy,
                            uint32_t lv_act, uint8_t disp_en, uint32_t disp_supp,
                            uint8_t disp_mode) {
    s_test_screen_id = screen_id;
    s_test_rec       = rec;
    s_test_busy      = busy;
    s_test_lv_act    = lv_act;
    s_test_disp_en   = disp_en;
    s_test_disp_supp = disp_supp;
    s_test_disp_mode = disp_mode;
}
#endif

static const S5KeyDesc k_descs[] = {
    { S5_KEY_ID_SHUTTER_FULL,    S5_KEY_BANK_B0,    S5_UI_KEY_SHUTTER_FULL, 0u, 0x00000200u, S5_VA_KEY_SHUTTER_FULL, "KEY_SHUTTER_FULL",    "全按快门" },
    { S5_KEY_ID_SHUTTER_HALF,    S5_KEY_BANK_B0,    S5_UI_KEY_SHUTTER_HALF, 0u, 0x00000100u, S5_VA_KEY_SHUTTER_HALF, "KEY_SHUTTER_HALF",    "半按快门" },
    { S5_KEY_ID_UP,              S5_KEY_BANK_B0,    S5_UI_KEY_UP,           0u, 0x00000004u, S5_VA_KEY_UP,           "KEY_UP",              "方向上" },
    { S5_KEY_ID_DOWN,            S5_KEY_BANK_B0,    S5_UI_KEY_DOWN,         0u, 0x00000008u, S5_VA_KEY_DOWN,         "KEY_DOWN",            "方向下" },
    { S5_KEY_ID_LEFT,            S5_KEY_BANK_B0,    S5_UI_KEY_LEFT,         0u, 0x00000001u, S5_VA_KEY_LEFT,         "KEY_LEFT",            "方向左" },
    { S5_KEY_ID_RIGHT,           S5_KEY_BANK_B0,    S5_UI_KEY_RIGHT,        0u, 0x00000002u, S5_VA_KEY_RIGHT,        "KEY_RIGHT",           "方向右" },
    { S5_KEY_ID_CENTER,          S5_KEY_BANK_B0,    S5_UI_KEY_CENTER,       0u, 0x00000010u, S5_VA_KEY_CENTER,       "KEY_CENTER",          "MENU/SET" },
    { S5_KEY_ID_PLAY,            S5_KEY_BANK_B0,    S5_UI_KEY_PLAY,         0u, 0x00000020u, S5_VA_KEY_PLAY,         "KEY_PLAY",            "回放键" },
    { S5_KEY_ID_DISP,            S5_KEY_BANK_B0,    S5_UI_KEY_DISP,         0u, 0x00000040u, S5_VA_KEY_DISP,         "KEY_DISPLAY",         "DISP键" },
    { S5_KEY_ID_DELETE,          S5_KEY_BANK_B0,    S5_UI_KEY_DELETE,       0u, 0x00000080u, S5_VA_KEY_DELETE,       "KEY_DELETE",          "Fn1/删除返回" },
    { S5_KEY_ID_DELETE_LONG,     S5_KEY_BANK_B1,    S5_UI_KEY_DELETE_LONG,  0u, 0x00001000u, 0u,                     "KEY_DELETE_LONG",     "长按删除返回" },
    { S5_KEY_ID_BACK_ALT,        S5_KEY_BANK_B1,    S5_UI_KEY_DELETE,       0u, 0x00004000u, S5_VA_KEY_BACK_ALT,     "KEY_BACK_ALT",        "备用返回" },
    { S5_KEY_ID_TOUCH_BACK,      S5_KEY_BANK_TOUCH, S5_UI_KEY_DELETE,       0u, 0x00000840u, 0u,                     "TOUCH_BACK",          "触屏返回" },
    { S5_KEY_ID_AF_ON,           S5_KEY_BANK_B0,    S5_UI_KEY_AF_ON,        0u, 0x00000400u, S5_VA_KEY_AF_ON,        "KEY_AF_AE_LOCK",      "AF ON" },
    { S5_KEY_ID_MOVIE,           S5_KEY_BANK_B0,    S5_UI_KEY_MOVIE,        0u, 0x00000800u, S5_VA_KEY_MOVIE,        "KEY_MOVIE",           "录像键" },
    { S5_KEY_ID_Q_MENU,          S5_KEY_BANK_B0,    S5_UI_KEY_Q_MENU,       0u, 0x00002000u, S5_VA_KEY_Q_MENU,       "KEY_Q_MENU",          "Q菜单" },
    { S5_KEY_ID_LVF,             S5_KEY_BANK_B0,    S5_UI_KEY_LVF,          0u, 0x00004000u, S5_VA_KEY_LVF,          "KEY_LCD_EVF",         "LVF切换" },
    { S5_KEY_ID_AF_MODE,         S5_KEY_BANK_B0,    S5_UI_KEY_AF_MODE,      0u, 0x00200000u, S5_VA_KEY_AF_MODE,      "KEY_FUNCTION_3",      "对焦点键" },
    { S5_KEY_ID_FN1,             S5_KEY_BANK_B0,    S5_UI_KEY_FN1,          0u, 0x00080000u, S5_VA_KEY_FN1,          "KEY_FUNCTION_1",      "虚拟Fn1" },
    { S5_KEY_ID_FN2,             S5_KEY_BANK_B0,    S5_UI_KEY_FN2,          0u, 0x00100000u, S5_VA_KEY_FN2,          "KEY_FUNCTION_2",      "前Fn2键" },
    { S5_KEY_ID_FN3,             S5_KEY_BANK_B0,    S5_UI_KEY_AF_MODE,      0u, 0x00200000u, S5_VA_KEY_FN3,          "KEY_FUNCTION_3",      "对焦点/Fn3" },
    { S5_KEY_ID_AF_MF,           S5_KEY_BANK_B0,    S5_UI_KEY_AF_MODE,      0u, 0x00020000u, S5_VA_KEY_AF_MF,        "KEY_AF_MF",           "AF/MF(旧位)" },
    { S5_KEY_ID_ISO,             S5_KEY_BANK_B0,    S5_UI_KEY_ISO,          0u, 0x00800000u, S5_VA_KEY_ISO,          "KEY_ISO",             "ISO键" },
    { S5_KEY_ID_WB,              S5_KEY_BANK_B0,    S5_UI_KEY_WB,           0u, 0x01000000u, S5_VA_KEY_WB,           "KEY_WB",              "WB键" },
    { S5_KEY_ID_EXPOSE,          S5_KEY_BANK_B0,    S5_UI_KEY_EXPOSE,       0u, 0x02000000u, S5_VA_KEY_EXPOSE,       "KEY_EXPOSE",          "曝光补偿" },
    { S5_KEY_ID_CTRL_DIAL_L,     S5_KEY_BANK_B0,    S5_UI_KEY_UP,           0u, 0x04000000u, S5_VA_KEY_CTRL_DIAL,    "CONTROL_DIAL_LEFT",   "后控制轮左" },
    { S5_KEY_ID_CTRL_DIAL_R,     S5_KEY_BANK_B0,    S5_UI_KEY_DOWN,         0u, 0x08000000u, S5_VA_KEY_CTRL_DIAL,    "CONTROL_DIAL_RIGHT",  "后控制轮右" },
    { S5_KEY_ID_ZOOM_WIDE,       S5_KEY_BANK_B0,    0u,                     0u, 0x10000000u, S5_VA_KEY_ZOOM_LEVER,   "ZOOM_LEVER_WIDE",     "变焦W" },
    { S5_KEY_ID_ZOOM_TELE,       S5_KEY_BANK_B0,    0u,                     0u, 0x20000000u, S5_VA_KEY_ZOOM_LEVER,   "ZOOM_LEVER_TELE",     "变焦T" },
    { S5_KEY_ID_FRONT_DIAL_L,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_L,       0u, 0x00000001u, S5_VA_KEY_FRONT_DIAL,   "FRONT_DIAL_LEFT",     "前波轮左" },
    { S5_KEY_ID_FRONT_DIAL_R,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_R,       0u, 0x00000002u, S5_VA_KEY_FRONT_DIAL,   "FRONT_DIAL_RIGHT",    "前波轮右" },
    { S5_KEY_ID_REAR_DIAL_L,     S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_L,       0u, 0x00000004u, S5_VA_KEY_REAR_DIAL,    "REAR_DIAL_LEFT",      "后波轮左" },
    { S5_KEY_ID_REAR_DIAL_R,     S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_R,       0u, 0x00000008u, S5_VA_KEY_REAR_DIAL,    "REAR_DIAL_RIGHT",     "后波轮右" },
    { S5_KEY_ID_GRIP_FDIAL_L,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_L,       0u, 0x00000010u, 0u,                     "GRIP_FDIAL_LEFT",     "手柄前轮左" },
    { S5_KEY_ID_GRIP_FDIAL_R,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_R,       0u, 0x00000020u, 0u,                     "GRIP_FDIAL_RIGHT",    "手柄前轮右" },
    { S5_KEY_ID_GRIP_RDIAL_L,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_L,       0u, 0x00000040u, 0u,                     "GRIP_RDIAL_LEFT",     "手柄后轮左" },
    { S5_KEY_ID_GRIP_RDIAL_R,    S5_KEY_BANK_B1,    S5_UI_KEY_DIAL_R,       0u, 0x00000080u, 0u,                     "GRIP_RDIAL_RIGHT",    "手柄后轮右" },
    { S5_KEY_ID_FN_LEVER_L,      S5_KEY_BANK_B1,    0u,                     0u, 0x00000100u, S5_VA_KEY_FN_LEVER,     "FN_LEVER_LEFT",       "Fn拨杆1" },
    { S5_KEY_ID_FN_LEVER_R,      S5_KEY_BANK_B1,    0u,                     0u, 0x00000200u, S5_VA_KEY_FN_LEVER,     "FN_LEVER_RIGHT",      "Fn拨杆2" },
    { S5_KEY_ID_GRIP_FN,         S5_KEY_BANK_B1,    0u,                     0u, 0x00000400u, S5_VA_KEY_GRIP_FN,      "GRIP_FUNCTION",       "手柄Fn" },
    { S5_KEY_ID_WIFI,            S5_KEY_BANK_B1,    0u,                     0u, 0x00000800u, S5_VA_KEY_WIFI,         "KEY_WIFI",            "Wi-Fi键" },
    { S5_KEY_ID_LENS_FN,         S5_KEY_BANK_B1,    0u,                     0u, 0x00008000u, S5_VA_KEY_LENS_FN,      "KEY_LENS_FN",         "镜头Fn" },
    { S5_KEY_ID_SET_ALT,         S5_KEY_BANK_B1,    S5_UI_KEY_CENTER,       0u, 0x00200000u, S5_VA_KEY_SET_ALT,      "KEY_SET_ALT",         "SET键" },
    { S5_KEY_ID_JOY_LEFT,        S5_KEY_BANK_B2,    S5_UI_KEY_LEFT,         0u, 0x00000001u, S5_VA_KEY_JOY_LEFT,     "JOYSTICK_LEFT",       "摇杆左" },
    { S5_KEY_ID_JOY_RIGHT,       S5_KEY_BANK_B2,    S5_UI_KEY_RIGHT,        0u, 0x00000002u, S5_VA_KEY_JOY_RIGHT,    "JOYSTICK_RIGHT",      "摇杆右" },
    { S5_KEY_ID_JOY_UP,          S5_KEY_BANK_B2,    S5_UI_KEY_UP,           0u, 0x00000004u, S5_VA_KEY_JOY_UP,       "JOYSTICK_UP",         "摇杆上" },
    { S5_KEY_ID_JOY_DOWN,        S5_KEY_BANK_B2,    S5_UI_KEY_DOWN,         0u, 0x00000008u, S5_VA_KEY_JOY_DOWN,     "JOYSTICK_DOWN",       "摇杆下" },
    { S5_KEY_ID_JOY_CENTER,      S5_KEY_BANK_B2,    S5_UI_KEY_CENTER,       0u, 0x00000010u, S5_VA_KEY_JOY_CENTER,   "JOYSTICK_CENTER",     "摇杆按" },
    { S5_KEY_ID_JOY_UL,          S5_KEY_BANK_B2,    0u,                     0u, 0x00000400u, 0x0664779Eu,            "JOYSTICK_UL",         "摇杆左上" },
    { S5_KEY_ID_JOY_UR,          S5_KEY_BANK_B2,    0u,                     0u, 0x00000800u, 0x06647A1Au,            "JOYSTICK_UR",         "摇杆右上" },
    { S5_KEY_ID_JOY_DL,          S5_KEY_BANK_B2,    0u,                     0u, 0x00001000u, 0x066478E6u,            "JOYSTICK_DL",         "摇杆左下" },
    { S5_KEY_ID_JOY_DR,          S5_KEY_BANK_B2,    0u,                     0u, 0x00002000u, 0x06647B54u,            "JOYSTICK_DR",         "摇杆右下" },
    { S5_KEY_ID_GRIP_JOY_LEFT,   S5_KEY_BANK_B2,    S5_UI_KEY_LEFT,         0u, 0x00000020u, S5_VA_KEY_GRIP_JOY_L,   "GRIP_JOY_LEFT",       "手柄杆左" },
    { S5_KEY_ID_GRIP_JOY_RIGHT,  S5_KEY_BANK_B2,    S5_UI_KEY_RIGHT,        0u, 0x00000040u, S5_VA_KEY_GRIP_JOY_R,   "GRIP_JOY_RIGHT",      "手柄杆右" },
    { S5_KEY_ID_GRIP_JOY_UP,     S5_KEY_BANK_B2,    S5_UI_KEY_UP,           0u, 0x00000080u, S5_VA_KEY_GRIP_JOY_U,   "GRIP_JOY_UP",         "手柄杆上" },
    { S5_KEY_ID_GRIP_JOY_DOWN,   S5_KEY_BANK_B2,    S5_UI_KEY_DOWN,         0u, 0x00000100u, S5_VA_KEY_GRIP_JOY_D,   "GRIP_JOY_DOWN",       "手柄杆下" },
    { S5_KEY_ID_GRIP_JOY_CENTER, S5_KEY_BANK_B2,    S5_UI_KEY_CENTER,       0u, 0x00000200u, 0u,                     "GRIP_JOY_CENTER",     "手柄杆按" },
};

#define K_DESC_COUNT ((uint32_t)(sizeof(k_descs) / sizeof(k_descs[0])))

void s5_key_init(void) {
    uint8_t *p = (uint8_t *)s_slots;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(s_slots); ++i)
        p[i] = 0u;
    s_loading_owner = -1;
    s_next_order    = 1u;
}

void s5_key_shutdown(void) {
    s5_key_init();
}

void s5_key_set_loading_owner(int32_t owner_slot) {
    s_loading_owner = owner_slot;
}

void s5_key_release_owner(int32_t owner_slot) {
    for (uint32_t i = 0u; i < S5_KEY_MAX_HOOKS; ++i) {
        if (s_slots[i].used && (int32_t)s_slots[i].owner_slot == owner_slot) {
            s_slots[i].used   = 0u;
            s_slots[i].active = 0u;
        }
    }
}

const S5KeyDesc *s5_key_get_desc(uint32_t key_id) {
    for (uint32_t i = 0u; i < K_DESC_COUNT; ++i) {
        if (k_descs[i].id == key_id)
            return &k_descs[i];
    }
    return 0;
}

uint32_t s5_key_desc_count(void) {
    return K_DESC_COUNT;
}

S5KeyHandle s5_key_register(const S5KeyHookSpec *spec) {
    if (!spec || !spec->on_key)
        return S5_KEY_INVALID_HANDLE;
    if (spec->key_id != S5_KEY_ID_ANY && s5_key_get_desc(spec->key_id) == 0)
        return S5_KEY_INVALID_HANDLE;

    for (uint32_t i = 0u; i < S5_KEY_MAX_HOOKS; ++i) {
        if (!s_slots[i].used) {
            s_slots[i].used       = 1u;
            s_slots[i].active     = 1u;
            s_slots[i].owner_slot = (int8_t)s_loading_owner;
            s_slots[i].pad        = 0u;
            s_slots[i].order      = s_next_order++;
            s_slots[i].spec       = *spec;
            if (s_slots[i].spec.scope_mask == 0u)
                s_slots[i].spec.scope_mask = S5_KEY_SCOPE_LIVEVIEW;
            if (s_slots[i].spec.ev_mask == 0u)
                s_slots[i].spec.ev_mask = S5_KEY_EV_PRESS;
            return (S5KeyHandle)i;
        }
    }
    return S5_KEY_INVALID_HANDLE;
}

int s5_key_unregister(S5KeyHandle h) {
    if (h < 0 || (uint32_t)h >= S5_KEY_MAX_HOOKS || !s_slots[h].used)
        return S5_ERR_INVAL;
    s_slots[h].used   = 0u;
    s_slots[h].active = 0u;
    return S5_OK;
}

int s5_key_set_active(S5KeyHandle h, int active) {
    if (h < 0 || (uint32_t)h >= S5_KEY_MAX_HOOKS || !s_slots[h].used)
        return S5_ERR_INVAL;
    s_slots[h].active = active ? 1u : 0u;
    return S5_OK;
}

int s5_key_has_active_hooks(void) {
    for (uint32_t i = 0u; i < S5_KEY_MAX_HOOKS; ++i) {
        if (s_slots[i].used && s_slots[i].active && s_slots[i].spec.on_key)
            return 1;
    }
    return 0;
}

uint32_t s5_key_get_screen_state(S5ScreenState *out_state) {
#ifdef S5_HOST_TEST
    uint16_t screen_id = s_test_screen_id;
    uint32_t rec       = s_test_rec;
    uint32_t busy      = s_test_busy;
    uint32_t lv_act    = s_test_lv_act;
    uint8_t  disp_en   = s_test_disp_en;
    uint32_t disp_supp = s_test_disp_supp;
    uint8_t  disp_mode = s_test_disp_mode;
#else
    uint16_t screen_id = *(const volatile uint16_t *)(uintptr_t)S5_VA_GUI_SCREEN_ID;
    uint32_t rec       = *(const volatile uint32_t *)(uintptr_t)S5_VA_UI_MODE_REC;
    uint32_t busy      = *(const volatile uint32_t *)(uintptr_t)S5_VA_UI_MODE_BUSY;
    uint32_t lv_act    = *(const volatile uint32_t *)(uintptr_t)S5_VA_GUI_LV_ACTIVE;
    uint8_t  disp_en   = *(const volatile uint8_t  *)(uintptr_t)S5_VA_GUI_DISP_EN;
    uint32_t disp_supp = *(const volatile uint32_t *)(uintptr_t)S5_VA_GUI_DISP_SUPP;
    uint8_t  disp_mode = *(const volatile uint8_t  *)(uintptr_t)S5_VA_LV_DISP_MODE;
#endif

    uint8_t is_live = (disp_mode != 2u &&
                       screen_id == S5_GUI_SCREEN_LIVEVIEW &&
                       busy == 0u &&
                       rec == 1u &&
                       lv_act == 1u &&
                       disp_en != 0u &&
                       disp_supp == 0u) ? 1u : 0u;

    uint32_t scope;
    if (is_live) {
        scope = S5_KEY_SCOPE_LIVEVIEW;
    } else if (disp_mode == 2u || rec == 2u || (screen_id & 0xF000u) == 0x3000u) {
        scope = S5_KEY_SCOPE_PLAYBACK;
    } else if ((screen_id & 0xF000u) == 0x5000u || (screen_id & 0xF000u) == 0x7000u || busy != 0u) {
        scope = S5_KEY_SCOPE_MENU;
    } else {
        scope = S5_KEY_SCOPE_OTHER;
    }

    if (out_state) {
        out_state->scope_mask       = scope;
        out_state->screen_id        = screen_id;
        out_state->disp_mode        = disp_mode;
        out_state->is_live_shooting = is_live;
    }
    return scope;
}

int s5_is_live_shooting_view(void) {
    return (s5_key_get_screen_state(0) == S5_KEY_SCOPE_LIVEVIEW) ? 1 : 0;
}

static uint32_t key_edge_mask(uint32_t mask, uint32_t ev_mask,
                              uint32_t trig, uint32_t rep, uint32_t rel) {
    uint32_t ev = 0u;
    if ((ev_mask & S5_KEY_EV_PRESS)   && (trig & mask)) ev |= S5_KEY_EV_PRESS;
    if ((ev_mask & S5_KEY_EV_REPEAT)  && (rep  & mask)) ev |= S5_KEY_EV_REPEAT;
    if ((ev_mask & S5_KEY_EV_RELEASE) && (rel  & mask)) ev |= S5_KEY_EV_RELEASE;
    return ev;
}

static uint32_t key_match_desc(const S5KeyDesc *d, uint32_t ev_mask, const uint32_t *pkt) {
    switch (d->bank) {
    case S5_KEY_BANK_B0:
        return key_edge_mask(d->mask, ev_mask, pkt[1], pkt[2], pkt[3]);
    case S5_KEY_BANK_B1:
        return key_edge_mask(d->mask, ev_mask, pkt[5], pkt[6], pkt[7]);
    case S5_KEY_BANK_B2:
        return key_edge_mask(d->mask, ev_mask, pkt[9], pkt[10], pkt[11]);
    case S5_KEY_BANK_TOUCH:
        return ((ev_mask & S5_KEY_EV_PRESS) && (pkt[19] & d->mask)) ? S5_KEY_EV_PRESS : 0u;
    default:
        return 0u;
    }
}

int s5_key_dispatch_pkt(const uint32_t *pkt) {
    if (!pkt || !s5_key_has_active_hooks())
        return 0;

    uint32_t any_edge = pkt[1] | pkt[2] | pkt[3] |
                        pkt[5] | pkt[6] | pkt[7] |
                        pkt[9] | pkt[10] | pkt[11] |
                        pkt[19];
    if (any_edge == 0u)
        return 0;

    S5ScreenState scr;
    (void)s5_key_get_screen_state(&scr);

    /* Collect active hooks matching active screen scope, sorted by priority desc then order asc */
    uint8_t  order_idx[S5_KEY_MAX_HOOKS];
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < S5_KEY_MAX_HOOKS; ++i) {
        if (!s_slots[i].used || !s_slots[i].active || !s_slots[i].spec.on_key)
            continue;
        if ((s_slots[i].spec.scope_mask & scr.scope_mask) == 0u)
            continue;
        uint8_t slot_id = (uint8_t)i;
        uint32_t pos = cnt;
        while (pos > 0u) {
            uint8_t prev = order_idx[pos - 1u];
            int8_t  p_new  = s_slots[slot_id].spec.priority;
            int8_t  p_prev = s_slots[prev].spec.priority;
            if (p_new > p_prev || (p_new == p_prev && s_slots[slot_id].order < s_slots[prev].order)) {
                order_idx[pos] = prev;
                pos--;
            } else {
                break;
            }
        }
        order_idx[pos] = slot_id;
        cnt++;
    }
    if (cnt == 0u)
        return 0;

    for (uint32_t i = 0u; i < cnt; ++i) {
        uint8_t idx = order_idx[i];
        if (!s_slots[idx].used || !s_slots[idx].active || !s_slots[idx].spec.on_key)
            continue;

        const S5KeyHookSpec *sp = &s_slots[idx].spec;
        uint32_t matched_ev     = 0u;
        uint32_t matched_id     = S5_KEY_ID_ANY;
        uint32_t matched_ui_key = 0u;

        if (sp->key_id != S5_KEY_ID_ANY) {
            const S5KeyDesc *d = s5_key_get_desc(sp->key_id);
            if (!d)
                continue;
            matched_ev = key_match_desc(d, sp->ev_mask, pkt);
            if (matched_ev == 0u)
                continue;
            matched_id     = d->id;
            matched_ui_key = d->ui_key;
        } else {
            uint32_t b0m = sp->b0_mask;
            uint32_t b1m = sp->b1_mask;
            uint32_t b2m = sp->b2_mask;
            if (b0m == 0u && b1m == 0u && b2m == 0u) {
                b0m = 0xFFFFFFFFu;
                b1m = 0xFFFFFFFFu;
                b2m = 0xFFFFFFFFu;
                if ((sp->ev_mask & S5_KEY_EV_PRESS) && pkt[19] != 0u)
                    matched_ev |= S5_KEY_EV_PRESS;
            }
            matched_ev |= key_edge_mask(b0m, sp->ev_mask, pkt[1], pkt[2], pkt[3]);
            matched_ev |= key_edge_mask(b1m, sp->ev_mask, pkt[5], pkt[6], pkt[7]);
            matched_ev |= key_edge_mask(b2m, sp->ev_mask, pkt[9], pkt[10], pkt[11]);
            if (matched_ev == 0u)
                continue;

            /* Resolve primary matching key descriptor (shutter first via k_descs order) */
            for (uint32_t k = 0u; k < K_DESC_COUNT; ++k) {
                const S5KeyDesc *d = &k_descs[k];
                if (sp->b0_mask || sp->b1_mask || sp->b2_mask) {
                    if (d->bank == S5_KEY_BANK_B0 && !(sp->b0_mask & d->mask)) continue;
                    if (d->bank == S5_KEY_BANK_B1 && !(sp->b1_mask & d->mask)) continue;
                    if (d->bank == S5_KEY_BANK_B2 && !(sp->b2_mask & d->mask)) continue;
                    if (d->bank == S5_KEY_BANK_TOUCH) continue;
                }
                if (key_match_desc(d, sp->ev_mask, pkt) != 0u) {
                    matched_id     = d->id;
                    matched_ui_key = d->ui_key;
                    break;
                }
            }
        }

        S5KeyEvent ev;
        ev.key_id      = matched_id;
        ev.ui_key      = matched_ui_key;
        ev.ev_flags    = matched_ev;
        ev.screen_mask = scr.scope_mask;
        ev.screen_id   = scr.screen_id;
        ev.disp_mode   = scr.disp_mode;
        ev.pad         = 0u;
        ev.b0_held     = pkt[0];  ev.b0_trig = pkt[1];  ev.b0_rep = pkt[2];  ev.b0_rel = pkt[3];
        ev.b1_held     = pkt[4];  ev.b1_trig = pkt[5];  ev.b1_rep = pkt[6];  ev.b1_rel = pkt[7];
        ev.b2_held     = pkt[8];  ev.b2_trig = pkt[9];  ev.b2_rep = pkt[10]; ev.b2_rel = pkt[11];
        ev.touch_ev    = pkt[19];

        if (sp->on_key(sp->ctx, &ev) == S5_KEY_CONSUME)
            return 1;
    }

    return 0;
}
