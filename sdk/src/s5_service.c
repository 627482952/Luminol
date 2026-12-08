/* Luminol ABI v3 Modular Service Registry (s5_service.c) */
#include "s5_service_abi.h"
#include "s5_sdk.h"

typedef struct {
    uint8_t     used;
    int8_t      owner_slot; /* -1 = Core, 0..S5_PLUGIN_MAX_COUNT-1 = plugin */
    uint8_t     pad[2];
    uint32_t    fourcc;
    uint32_t    version;
    const void *vtable;
} S5ServiceEntry;

static S5ServiceEntry s_svcs[S5_SVC_MAX_COUNT];
static S5TaskMutex    s_svc_lock = S5_TASK_MUTEX_INIT;
static int32_t        s_svc_loading_owner = -1;

void s5_service_init(void) {
    s5_mutex_init(&s_svc_lock);
    s_svc_loading_owner = -1;
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        s_svcs[i].used       = 0u;
        s_svcs[i].owner_slot = -1;
        s_svcs[i].fourcc     = 0u;
        s_svcs[i].version    = 0u;
        s_svcs[i].vtable     = 0;
    }
}

void s5_service_shutdown(void) {
    s5_mutex_lock(&s_svc_lock);
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        s_svcs[i].used   = 0u;
        s_svcs[i].vtable = 0;
    }
    s5_mutex_unlock(&s_svc_lock);
}

void s5_service_set_loading_owner(int32_t owner_slot) {
    s5_mutex_lock(&s_svc_lock);
    s_svc_loading_owner = owner_slot;
    s5_mutex_unlock(&s_svc_lock);
}

uint32_t s5_service_release_owner(int32_t owner_slot) {
    if (owner_slot < 0) return 0u;
    uint32_t removed = 0u;
    s5_mutex_lock(&s_svc_lock);
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        if (s_svcs[i].used && (int32_t)s_svcs[i].owner_slot == owner_slot) {
            s_svcs[i].used   = 0u;
            s_svcs[i].vtable = 0;
            removed++;
        }
    }
    s5_mutex_unlock(&s_svc_lock);
    return removed;
}

int s5_service_register(uint32_t fourcc, uint32_t version, const void *vtable) {
    if (fourcc == 0u || version == 0u || !vtable)
        return S5_ERR_INVAL;
    s5_mutex_lock(&s_svc_lock);
    int32_t free_idx = -1;
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        if (s_svcs[i].used && s_svcs[i].fourcc == fourcc) {
            s5_mutex_unlock(&s_svc_lock);
            return S5_ERR_BUSY; /* Duplicate FourCC registration rejected */
        }
        if (!s_svcs[i].used && free_idx < 0)
            free_idx = (int32_t)i;
    }
    if (free_idx < 0) {
        s5_mutex_unlock(&s_svc_lock);
        return S5_ERR_BUSY;
    }
    s_svcs[free_idx].used       = 1u;
    s_svcs[free_idx].owner_slot = (int8_t)s_svc_loading_owner;
    s_svcs[free_idx].fourcc     = fourcc;
    s_svcs[free_idx].version    = version;
    s_svcs[free_idx].vtable     = vtable;
    s5_mutex_unlock(&s_svc_lock);
    return S5_OK;
}

int s5_service_unregister(uint32_t fourcc) {
    if (fourcc == 0u) return S5_ERR_INVAL;
    s5_mutex_lock(&s_svc_lock);
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        if (s_svcs[i].used && s_svcs[i].fourcc == fourcc) {
            /* Prevent plugins from unregistering Core (-1) services */
            if (s_svcs[i].owner_slot < 0 && s_svc_loading_owner >= 0) {
                s5_mutex_unlock(&s_svc_lock);
                return S5_ERR_INVAL;
            }
            s_svcs[i].used   = 0u;
            s_svcs[i].vtable = 0;
            s5_mutex_unlock(&s_svc_lock);
            return S5_OK;
        }
    }
    s5_mutex_unlock(&s_svc_lock);
    return S5_ERR_INVAL;
}

const void *s5_service_query(uint32_t fourcc, uint32_t min_version) {
    if (fourcc == 0u) return 0;
    s5_mutex_lock(&s_svc_lock);
    const void *res = 0;
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        if (s_svcs[i].used && s_svcs[i].fourcc == fourcc && s_svcs[i].version >= min_version) {
            res = s_svcs[i].vtable;
            break;
        }
    }
    s5_mutex_unlock(&s_svc_lock);
    return res;
}

uint32_t s5_service_count(void) {
    s5_mutex_lock(&s_svc_lock);
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < S5_SVC_MAX_COUNT; ++i) {
        if (s_svcs[i].used) cnt++;
    }
    s5_mutex_unlock(&s_svc_lock);
    return cnt;
}
