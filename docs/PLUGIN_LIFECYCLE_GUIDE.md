# Lumix DC-S5 (V2.90) DevKit 插件开发全生命周期指南

> **定位（唯一权威来源）**：编译环境配置、6 阶段插件开发流程、`my_mod.c` 完整实战模板、声明式 UI/弹窗/KV 用法、SD 卡目录与 `LIST.TXT` 规则、以及构建/加载错误码速查。  
> **文档路由**：总览见 [`README.md`](../README.md)，AI Agent 速查见 [`AGENTS.md`](../AGENTS.md)，ABI/vtable 见 [`FIRMWARE_FEATURES.md`](../FIRMWARE_FEATURES.md)，核心铁律与视频/LUT/CDU/NEON 实战见 [`DEVKIT_ENGINEERING_GUIDE.md`](DEVKIT_ENGINEERING_GUIDE.md)，新机刷机与救砖见 [`NEW_CAMERA_DEPLOY_GUIDE.md`](NEW_CAMERA_DEPLOY_GUIDE.md)。

---

## 一、编译与验证环境依赖

| 层级 | 依赖项 | 要求 / 用途 | 探测 / 安装 |
| :--- | :--- | :--- | :--- |
| **最小插件编译** | **ARM GNU Toolchain** (`arm-none-eabi-gcc`/`objcopy`) | GCC `14.2+`，编译 ARMv7-A Cortex-A7 Thumb-2 `.s5p` 插件与 `S5_DK.BIN` | 自动探测 `S5_ARM_BIN` / `PATH`（可用 `--arm-bin` 覆盖） |
| **最小插件编译** | **Python 3** + `capstone` / `pyelftools` | Python `3.10+`，构建脚本、反汇编审计（Zero-FPU / Zero-ARM-BLX / 8.3）与 `S5P1` 封装 | `pip install -r requirements.txt`（**零外部 TTF 字体依赖**，Core 文本直调相机原生 FDL 矢量字库） |
| **完整门禁与仿真** | **Node.js** (`>= 20.15`，零 npm 依赖) + 宿主 **`gcc`** | 5 轮 AES-128-CBC 拆包/打包、Safe-Updater v2.1 `--strict` 与 Gate 2 Host 单测 | 系统 `PATH` 中的 `node` / `gcc` |
| **完整门禁与仿真** | **QEMU ARM** (`qemu-system-arm` `8.2+`) + `Pillow`/`numpy`（可选） | L2 HLE 5 套件（46 项）及 L3 `pvc03v` 全启动链（`./qemu/build_qemu.sh`）；`Pillow`/`numpy` 仅用于可视化/LUT 测试 | 自动探测 `S5_QEMU` / `qemu/build/qemu-system-arm` / `PATH` |

**一键环境体检**：

```bash
python3 tools/doctor.py
```

---

## 二、插件全生命周期总览

```mermaid
flowchart LR
    S1["1. 规划与寻址<br/>查 s5_v29.json<br/>定 UI 形态/Hook 点"] --> S2["2. 编码实现<br/>plugins/my_mod.c<br/>纯 C + S5CoreApi"]
    S2 --> S3["3. 编译与静态审计<br/>8.3 / Zero-FPU / 栈<=1KB<br/>Reloc 白名单 -> .s5p"]
    S3 --> S4["4. 自动化验证<br/>Host 单测 + QEMU<br/>(L2 + L3)"]
    S4 --> S5["5. SD 卡部署<br/>deploy_sd.py 或手动拷入<br/>显式写入 LIST.TXT"]
    S5 --> S6["6. 维护与演进<br/>全局设置查状态 / 调序<br/>停用自动清理 KV"]
    S6 -.->|"日常迭代仅重编 .s5p<br/>0 次擦写 NAND"| S2
```

底座（`S5___V29_DEVKIT_BASE.bin`，47/48 分区与官方 0 字节差异）仅需刷一次；插件从开发、升级到卸载全程只读写 SD 卡，拔卡 100% 退回纯净原厂（菜单入口自动还原为原厂「在线使用手册」）。

---

## 三、阶段 1：规划 UI 形态、核查地址与资源预算

### 1. 自主决定插件 UI 形态

控制面板（机身入口：**「设置 → 其他 → Luminol」**）运行在全屏纯黑模式（`#000000`，可见区 `960×640`）：左侧为类官方一/二级纵向条，右侧主列表每页 `7` 行。插件在 `s5_plugin_init()` 中完全自主选择形态：

| 插件 UI 形态 | 注册方式 | 左侧纵向条表现 | 「全局设置 → 插件列表」可见？ |
| :--- | :--- | :--- | :---: |
| **无菜单（纯后台）** | 不调用 `ui_add_l1_tab` / `ui_register_item` | 不占任何槽位 | 是（按 `SET` 查基址与占用） |
| **仅一级菜单** | `l1 = ui_add_l1_tab("名称", FOURCC)` → 直接 `ui_register_item(l1, &item)` | 选中时自动隐藏二级条、展宽右侧区 | 是 |
| **一级 + 二级菜单** | `l1 = ui_add_l1_tab(...)` → `l2 = ui_add_l2_tab(l1, "子分类")` → `ui_register_item(l2, &item)` | 选中时自动展开二级纵向条 | 是 |
| **直挂根页（兼容）** | `ui_register_item(S5_UI_PAGE_ROOT, &item)` | 有条目时自动生成「插件功能」一级条 | 是 |
| **HUD / 模态弹窗** | `ui_register_hud()` / `ui_show_dialog()` | 弹窗带 72% 压暗遮罩居中浮层 | 是 |

框架会在左侧一级条末尾自动追加内置 **`全局设置`**，含 **`插件列表`**（按 `LIST.TXT` 顺序展示 `已启用` / `失败:<原因>`，按 `SET` 看代码/BSS/基址）与 **`配置管理`**（立即保存 / 恢复默认二次确认 / 已启用数）。

### 2. 核查目标地址与资源预算

- 查阅唯一真相源 [`registry/s5_v29.json`](../registry/s5_v29.json)（`65` 函数符号 + `8` RAM 变量 + `17` Hook 指纹；完整子系统地址见 [`S5_HARDWARE_AND_FIRMWARE_ARCH.md`](S5_HARDWARE_AND_FIRMWARE_ARCH.md)）。
- **Hook 双硬红线**：不得落入 **49 个运行时保护区**（47 固件保护区 + `0x070F8000` Safe-Updater v2.1 `5,224 B` + `0x070FA000` Stage-1 Loader，命中返 `-2`）；`hook_inline()` 目标前 4B 序言不得含 PC 相对加载/分支/`IT` 块（命中返 `-5`，请改对其调用点用 `hook_bl()`）。
- **关键预算**：单个 `.s5p` 链接上限 `256 KiB`；多插件共享 **`1,268 KiB` (`1.24 MiB`) 3 段 Best-Fit 竞技场**（`392K + 768K + 108K`，上限 `16` 插件）；单函数静态栈 `<= 1,024 B`（禁 VLA）；UI 全局上限 `24` 页 / `96` 条目 / `4` HUD；单插件 KV 配额 `4 KiB`（全局 `16 KiB` / `160` 条目）。

---

## 四、阶段 2：编写插件源码

### 1. 必须遵守的 7 条编码约束

1. **严格 FAT32 8.3 文件名**：`plugins/<stem>.c`、`<stem>.s5p` 及读写的所有 SD 路径段必须为 ASCII `[A-Za-z0-9_-]`，主名 `1..8`、扩展名 `0..3`（防止 `<= 32 GB` FAT32 卡返 `0xA402`）。
2. **零外部链接符号**：仅 `#include "s5_plugin_abi.h"`，全部能力经 `const S5CoreApi *api` 调用；字符串/内存辅助函数请写 `static`。
3. **默认 Zero-FPU（支持 Opt-in NEON）**：日常用整数或预编码 IEEE-754 位模式；重算力插件可在源文件前 1024 B 加 `/* S5_ALLOW_NEON */` 启用 `-mfpu=neon-vfpv4 -mfloat-abi=softfp`（严禁 `hard`）。
4. **零堆分配**：状态全部声明为 `static` 全局变量进 `.bss`（加载器自动清零）。
5. **零非对齐访问**：强制 `-mno-unaligned-access`，二进制反序列化逐字节拼装。
6. **持久化 `next_fn_slot`**：传给 `hook_bl`/`hook_inline` 的 `&s_next_fn` 必须为 `static` 全局变量，**严禁传栈局部变量**。
7. **安全 FS 与 Cache 同步**：SD 读写统一走 `api->file_read_all/write_all`；写共享 RAM / YUV 缓冲后必调 `api->dcache_clean(addr, len)`。

### 2. 完整实战模板（`plugins/my_mod.c`）

```c
#include "s5_plugin_abi.h"

#define VA_LV_STYLE_CALLSITE 0x066AE7C4u /* Live View 专属调用点（勿 inline 0x066A07F4） */
#define FOURCC_MYMOD         0x444F4D59u /* "YMOD" — 唯一 4 字节插件标识 */

typedef int (*lv_style_fn)(uint32_t style);

static const S5CoreApi *s_api        = 0;
static S5KvHandle       s_kv         = S5_KV_INVALID_HANDLE;
static lv_style_fn      s_next_style = 0;
static S5HookId         s_id_style   = S5_HOOK_INVALID_ID;

static int32_t          s_enabled    = 0;
static int32_t          s_strength   = 50;
static uint32_t         s_hit_count  = 0u;

/* 1. 链式 Hook：执行后传递给 s_next_style（LIST.TXT 下一插件或原厂） */
static int my_lv_style_gate(uint32_t style) {
    s_hit_count++;
    int ret = s_next_style ? s_next_style(style) : 0;
    if (s_enabled && ret == 0 && style == 0x20u)
        return 1;
    return ret;
}

/* 2. UI 控件回调 */
static int32_t my_get_i32(void *ctx) { return *(int32_t *)ctx; }
static void    my_set_bool(void *ctx, int32_t v) { *(int32_t *)ctx = v ? 1 : 0; }
static void    my_set_pct(void *ctx, int32_t v) {
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    *(int32_t *)ctx = v;
}
static int32_t my_hits_get(void *ctx) { (void)ctx; return (int32_t)s_hit_count; }

/* 3. 模态弹出框：btn_idx = 0(左) / 1(右) / -1(按 Q/PLAY/BACK 取消) */
static void my_reset_dialog_cb(void *ctx, int32_t btn_idx) {
    (void)ctx;
    if (!s_api) return;
    if (btn_idx == 1) {
        s_strength = 50;
        if (s_kv != S5_KV_INVALID_HANDLE) {
            (void)s_api->kv_set_i32(s_kv, "strength", s_strength);
            (void)s_api->kv_flush();
        }
        s_api->ui_toast("已重置为默认强度 50%", 1500u);
    } else {
        s_api->ui_toast("已取消重置", 1200u);
    }
}

static void my_open_reset_dialog(void *ctx) {
    (void)ctx;
    if (!s_api) return;
    static const S5UiDialogSpec dlg = {
        .title       = "重置参数确认",
        .message     = "确定将插件强度重置为 50% 吗？\n左右键切换按钮，SET 确认，Q 取消。",
        .btn_left    = "取消",
        .btn_right   = "确认",
        .default_btn = 0u,
        .on_result   = my_reset_dialog_cb,
    };
    (void)s_api->ui_show_dialog(&dlg);
}

/* 4. 插件唯一入口：必须放 .text.s5_plugin_init 段；返回非 0 自动回滚已注册 UI */
__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;

    s_kv = api->kv_open_self();
    if (s_kv != S5_KV_INVALID_HANDLE) {
        int32_t saved_str = 50;
        if (api->kv_get_i32(s_kv, "strength", &saved_str) == S5_KV_OK)
            s_strength = saved_str;
    }

    if (api->hook_bl(VA_LV_STYLE_CALLSITE, (void *)my_lv_style_gate,
                     &s_id_style, (void **)&s_next_style) != S5_HOOK_OK) {
        return -2;
    }

    S5UiHandle l1_my  = api->ui_add_l1_tab("示例插件", FOURCC_MYMOD);
    if (l1_my < 0) return -3;
    S5UiHandle l2_ctl = api->ui_add_l2_tab(l1_my, "常用设置");
    S5UiHandle l2_adv = api->ui_add_l2_tab(l1_my, "进阶参数");
    if (l2_ctl < 0 || l2_adv < 0) return -4;

    static const S5UiItemSpec item_sw = {
        .plugin_fourcc = FOURCC_MYMOD, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "示例解锁开关",
        .ctx = &s_enabled, .get_val = my_get_i32, .set_val = my_set_bool,
    };
    static const S5UiItemSpec item_pct = {
        .plugin_fourcc = FOURCC_MYMOD, .item_id = 10u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "效果强度",
        .int_min = 0, .int_max = 100, .int_step = 5, .int_fast_step = 20, .int_unit = "%",
        .ctx = &s_strength, .get_val = my_get_i32, .set_val = my_set_pct,
    };
    static const S5UiItemSpec item_live = {
        .plugin_fourcc = FOURCC_MYMOD, .item_id = 11u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .label = "命中计数", .refresh_ms = 100u,
        .get_val = my_hits_get,
    };
    static const S5UiItemSpec item_rst = {
        .plugin_fourcc = FOURCC_MYMOD, .item_id = 12u, .kind = S5_UI_ACTION,
        .label = "重置为默认值", .on_action = my_open_reset_dialog,
    };
    if (api->ui_register_item(l2_ctl, &item_sw) < 0)   return -5;
    if (api->ui_register_item(l2_ctl, &item_pct) < 0)  return -6;
    if (api->ui_register_item(l2_adv, &item_live) < 0) return -7;
    if (api->ui_register_item(l2_adv, &item_rst) < 0)  return -8;

    api->log_str("[my_mod] initialized\n");
    return 0;
}
```

### 3. UI 交互、原生 FDL 矢量字库与 KV 持久存储要点

- **弹窗 & Toast**：`ui_toast(msg, ms)` 轻量不夺焦点；`ui_show_dialog(&spec)` 支持单/双按钮（`btn_right=NULL` 为单按钮）、`\n` 最多 3 行（单行建议 `<= 22` 全角字），显示期间自动 72% 压暗遮罩并独占全部物理按键。
- **3 级刷新**：L1（按键事件驱动，空闲 0 开销）、L2（后台改态后调 `api->ui_invalidate()`，内置 50ms 防抖）、L3（`S5_UI_FLAG_LIVE` + `refresh_ms` 默认 100ms / 最快 50ms，FNV-1a 文本哈希未变不重绘）。
- **物理按键语义**：上/下/拨轮移光标，左/右在 `一级条 ↔ 二级条 ↔ 右侧列表` 间切列，前后拨盘在列表内 `-1/+1`，`SET`/`AF-ON`/摇杆中键确认，`Q.MENU`/`PLAY`/`BACK` 关弹窗或保存退出，`DISP.` 恢复默认。
- **原生官方 FDL 矢量字库（无需补字、零 TTF 依赖）**：`S5_DK.BIN` 直接调用相机 `05_postboot1` 原生 FDL 矢量字库引擎，复用 `2,411` 基础/ASCII/全角标点字形 + `20_osdover` 内置 `21,107` 简中字形（含 **`20,902/20,902` 全部 Unicode 基本汉字 `U+4E00..U+9FA5`**，100% 覆盖 GB2312 一二级汉字）。插件文案可任意使用中英文与标点，**永远不需要重新生成字库或重编 `S5_DK.BIN`**。
- **统一 A/B 乒乓 KV 存储（`A:\S5_UD_A.BIN` / `B.BIN`）**：`api->kv_open_self()` 按规范化插件名自动隔离；支持 `i32/u32/i64/str/blob`（单值 `<= 1024 B`）及 `S5_UI_FLAG_PERSIST` 控件托管；`api->kv_flush()` 同步交替写旧槽防断电；从 `LIST.TXT` 移除的插件会在下次开机按 **策略 A** 自动清零磁盘残留（临时加载失败/CRC 错的插件数据会被保留）。

---

## 五、阶段 3 & 4：编译、静态审计与验证

```bash
# 日常插件迭代：重编 S5_DK.BIN + 全部 plugins/*.c -> out/mods/*.s5p + 静态安全审计
python3 tools/build_devkit.py --mod-only

# 构建并跑全部 L2 + L3 QEMU 自动化测试（7 套件详解见 TESTING_AND_QEMU_GUIDE.md）
python3 tools/build_devkit.py --mod-only --all-tests
```

`build_devkit.py` 为每个 `plugins/<stem>.c` 使用 `-mword-relocations` + 零基址链接脚本 `s5_plugin.ld` (`-Wl,--emit-relocs`) 编译封装为 `S5P1` v2（二进制结构见 [`FIRMWARE_FEATURES.md`](../FIRMWARE_FEATURES.md)），并强制通过 **5 项静态门禁**：FAT32 8.3 文件名、Zero-FPU（除非 `/* S5_ALLOW_NEON */`）、Zero-ARM-BLX、单函数栈 `<= 1024 B`、重定位白名单（仅 PC 相对 + 4B 对齐 `R_ARM_ABS32`/`R_ARM_TARGET1`，零未定义外部符号）。

### 常见构建与加载错误码速查

| 阶段 / 错误码 | 含义 | 常见原因与修复 |
| :--- | :--- | :--- |
| `FAT32 8.3 Gate FAILED` | 文件名超出 8.3 上限 | 将 `plugins/<stem>.c` 缩至 `<= 8` ASCII 字符，防止实机 FAT32 返 `0xA402` |
| `Zero-FPU Gate FAILED` | 检测到 VFP/NEON 指令 | 误写 `float`/`double` 或浮点除法，改为整数运算（或显式加 `/* S5_ALLOW_NEON */`） |
| `Stack Gate FAILED` | 单函数栈 `> 1024 B` 或 VLA | 大数组改为 `static` 全局变量，禁用 VLA |
| `Reloc Gate FAILED: undefined external symbol` | 引用未定义外部符号 | 误调 `memcpy`/`strlen`/`s5_fw_*`，改走 `api->*` 或写 `static` 实现 |
| `Reloc Gate FAILED: unsupported ARM reloc` | 非白名单重定位（如 `MOVW/MOVT`） | 检查编译参数是否保留 `-mword-relocations` |
| `S5_PLG_ERR_OPEN (1)` / `FS 0xA402` | 找不到文件或违反 8.3 命名 | 核对 `LIST.TXT` 与 `A:\MODS\` 拼写，确保所有目录与文件名符合 ASCII 8.3 |
| `S5_PLG_ERR_HDR (2)` | 魔数或 ABI 版本不匹配 | 用匹配当前 `S5_PLUGIN_ABI_MAJOR (2)` 的 SDK 重编插件 |
| `S5_PLG_ERR_CRC (3)` | SD 卡文件损坏 | 重新同步 `.s5p` 并安全弹出 SD 卡 |
| `S5_PLG_ERR_OOM (4)` | 3 段竞技场（`1,268 KiB`）不足 | 缩减 `.bss` 静态数组或减少并发重型插件 |
| `S5_PLG_ERR_INIT (6)` | `s5_plugin_init()` 返回非 0 | 在「全局设置 → 插件列表」按 `SET` 查 `init_rc`（UI 已自动回滚），查 Hook 错误码 |
| `S5_HOOK_ERR_PROTECTED (-2)` | 命中 49 区间运行时防火墙 | 严禁 Hook 保护区/门禁/Stage-1；改挂保护区外的上游/下游调用点 |
| `S5_HOOK_ERR_UNSAFE_PROLOGUE (-5)` | 函数序言含 PC 相对指令 | 改用 `api->hook_bl()` 挂接其调用点 |
| `S5_HOOK_ERR_CONFLICT (-7)` | 同址混用 BL/Inline 或字节重叠 | 统一挂接方式或调整 Hook 地址 |

---

## 六、阶段 5 & 6：SD 卡部署、诊断与版本演进

### 1. SD 卡标准目录结构（支持 `A:\` 优先、缺失回退 `B:\`，严格 FAT32 8.3）

```text
SD 卡根目录 (A:\ 或 B:\)
├── S5_DK.BIN              # Stage-2 核心运行时 (out/S5_DK.BIN，~31 KB)
├── S5_UD_A.BIN            # 自动生成的统一 KV A/B 持久槽 A
├── S5_UD_B.BIN            # 自动生成的统一 KV A/B 持久槽 B
├── S5_DK.LOG              # 核心启动自检日志
└── MODS\
    ├── LIST.TXT           # 严格显式启用清单（行序 = init 序 = Hook 链序 = UI 序）
    ├── lut17.s5p          # 默认启用：17³ 直出 JPEG LUT + 实时监看同步 + 时间水印
    ├── v_patch.s5p        # 默认启用：视频不限时 + 5.4K/5.9K/ALL-I/码率解锁
    ├── sfx.s5p            # 可选（deploy_sd.py sync-mods --enable-sfx）：自定义开关机/菜单提示音
    ├── neontst.s5p        # 可选自检（默认注释）：SMP + NEON 硬件自检
    └── my_mod.s5p         # 只有显式写入 LIST.TXT 且满足 8.3 才会加载！
```

### 2. `LIST.TXT` 规则与一键热同步

```text
# 以 # 开头的行为注释，忽略空行、UTF-8 BOM、前后空白与重复项（大小写不敏感）
lut17.s5p
v_patch.s5p
# sfx.s5p
# neontst.s5p
```

推荐使用一键同步脚本（保留现有 KV/LUT/DCIM 并写后校验）：

```bash
python3 tools/deploy_sd.py sync-mods --target /path/to/sd_card
```

### 3. 实机激活、机内诊断与演进规则

1. **开机激活**：开机按任意实体键触发 Stage-1 加载 `S5_DK.BIN` 与 `LIST.TXT` 插件；进入机身 **「设置 → 其他 → Luminol」** 打开控制面板。
2. **机内诊断与熔断**：在「全局设置 → 插件列表」查看各插件状态与加载基址；插回电脑读 `A:\S5_DK.LOG` 查启动字段。若新插件导致连续异常重启达 `2` 次，Stage-1 自动进入 `safe_mode` 退回原厂（拔卡或注释 `LIST.TXT` 即可恢复）。
3. **停用 / 调序 / 兼容**：在 `LIST.TXT` 加 `#` 注释即停用且下次开机按策略 A 自动清 KV；调整行序即改 Hook/UI 优先级（免重编）；修改持久化配置语义时请换新 `item_id` 或 KV key。
4. **首刷底座与通道 4 应急救砖**：完整步骤见 [`NEW_CAMERA_DEPLOY_GUIDE.md`](NEW_CAMERA_DEPLOY_GUIDE.md)。
