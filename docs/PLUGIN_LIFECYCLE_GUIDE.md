# Lumix DC-S5 (V2.9) DevKit 插件开发全生命周期指南

> **适用版本**：`lumix-s5-devkit`（Stage-1 ABI v3 + `"S5P1"` 可重定位插件 + `S5CoreApi` v2 全屏纯黑动态 UI / 模态弹出框 / 链式 Hook / 统一 A/B KV 存储体系）  
> **定位**：快速上手与 6 阶段端到端构建/部署教程，适合首次编写 `.S5P` 插件的开发者。  
> **配套文档体系**：  
> - **新手入门与构建流水线（本文）**：[PLUGIN_LIFECYCLE_GUIDE.md](PLUGIN_LIFECYCLE_GUIDE.md)  
> - **核心工程与专项实战**：[DEVKIT_ENGINEERING_GUIDE.md](DEVKIT_ENGINEERING_GUIDE.md)（15 条实机铁律、休眠/关机生命周期、视频/Open Gate/LUT/直出 JPEG/NEON 实战与 16 条历史踩坑总录）  
> - **硬件特性与原生固件架构**：[S5_HARDWARE_AND_FIRMWARE_ARCH.md](S5_HARDWARE_AND_FIRMWARE_ARCH.md)（SoC、MMU、外设 MMIO、UPD-v2 48 分区、启动链与原生子系统）  
> - **测试工作流与双层 QEMU 仿真**：[TESTING_AND_QEMU_GUIDE.md](TESTING_AND_QEMU_GUIDE.md)（L0 `doctor` / `check_docs`、L2 HLE vs L3 `pvc03v` 与失败取证排障）  
> - **安全刷机规范**：[safe-updater/docs/SPEC.md](../safe-updater/docs/SPEC.md)

---

## 一、编译与验证环境依赖清单

`lumix-s5-devkit` 将依赖清晰划分为 **「最小插件编译依赖」** 与 **「完整 5 门禁构建/仿真验证依赖」** 两层，方便不同角色按需配置：

### 1. 最小依赖（仅编译与静态审计 `.S5P` 插件）

如果你已经刷好底座固件且已有现成的 `S5_DK.BIN`，仅开发/编译自己的 `.s5p` 插件，只需以下 2 项：

| 依赖项 | 要求 / 已验证版本 | 用途 | 探测方式 / 安装方式 |
| :--- | :--- | :--- | :--- |
| **ARM GNU Toolchain** (`arm-none-eabi-gcc` / `objcopy`) | `14.2.Rel1` (GCC 14.2.1) | 将插件 C 源码交叉编译为 ARMv7-A Cortex-A7 Thumb-2 零浮点目标码并链接生成 ELF/BIN | 自动探测 `S5_ARM_BIN` / 系统 `PATH`（构建时可用 `--arm-bin` 覆盖） |
| **Python 3** + 依赖包 | Python `3.13+`<br/>`capstone` / `pyelftools` | 运行构建脚本、反汇编审计 **Zero-FPU / Zero-ARM-BLX / FAT32 8.3**、解析 ELF 重定位表生成 `"S5P1"` 头部与 IEEE CRC32 | `pip install -r requirements.txt` |

### 2. 完整依赖（全量构建 `S5_DK.BIN`、底座固件与强制 5 门禁验证）

在最小依赖基础上，运行 `tools/build_devkit.py`（或 `--mod-only`）完整闭环还需以下组件：

| 依赖项 | 要求 / 已验证版本 | 用途 | 探测方式 / 安装方式 |
| :--- | :--- | :--- | :--- |
| **Pillow** (`PIL`) + **numpy** + **思源黑体 / Noto Sans SC** | `Pillow 11+` / `numpy 1.26+`<br/>`NotoSansSC-VF.ttf` 或 `SourceHanSansSC-Regular.otf` | 重编 `S5_DK.BIN` 内置 3,755+ 常用汉字（GB2312 一级全覆盖 + 源码扫描补充）2-bit 抗锯齿字库 (`tools/gen_font_pack.py`) 及 QEMU OpenVG 像素级验证 | `pip install -r requirements.txt`；字体自动探测系统字体目录 / `S5_FONT_PATH`（可用 `--font` 覆盖） |
| **Node.js**（零外部 npm 依赖） | `>= 20.15.0`（内置 `zlib.crc32`） | 运行 5 轮 AES-128-CBC 拆包/打包器 (`tools/pack_from_safe_updater.mjs`) 与内置 `safe-updater/` 强制 `--strict` 防变砖校验 | 系统 `PATH` 中的 `node` |
| **宿主 C 编译器** (`gcc`) | GCC / MinGW | 编译并运行 Gate 2 Host 单元测试 (`tests/host_mock_test.c`) | 系统 `PATH` 中的 `gcc` |
| **QEMU ARM** (`qemu-system-arm`) | `8.2.2+` / `11.1.0` | 运行 Gate 5 真实 Cortex-A7 14 场景仿真测试套件 (`tools/verify_qemu.py`)，验证链式 Hook、UI/弹窗 OpenVG 渲染、KV A/B 持久存储、休眠/热启与机内门禁；通过 `./qemu/build_qemu.sh` 编译后还可运行 L3 `pvc03v` 全启动链仿真 | 自动探测 `S5_QEMU` / `qemu/build/qemu-system-arm` / 系统 `PATH`（可用 `--qemu` 覆盖） |
| **Safe-Updater 基线包** | `S5___V29_SAFE_UPDATER_V2.bin` | 由内置 [safe-updater/](../safe-updater/README.md) 从官方 `S5___V29.bin` 生成的防变砖 V2.9 基线镜像（用于拆出纯净 `03_program` / `05_postboot1` / `07_postboot3` 校验符号与打包） | `build/S5___V29_SAFE_UPDATER_V2.bin`（首次构建可传 `--official <S5___V29.bin>` 自动生成，或用 `--safe-updater` 覆盖） |

### 环境一键自检

```bash
arm-none-eabi-gcc --version | head -n 1
python -c "import capstone, elftools, PIL, numpy; print('Python deps OK')"
node --version
gcc --version | head -n 1
qemu-system-arm --version | head -n 1
```

---

## 二、插件全生命周期总览

```mermaid
flowchart LR
    S1["1. 规划与寻址<br/>查 s5_v29.json<br/>定形态/菜单层级/Hook 点"] --> S2["2. 编码实现<br/>plugins/my_mod.c<br/>纯 C + S5CoreApi"]
    S2 --> S3["3. 编译与静态门禁<br/>8.3 / Zero-FPU / 栈<=1KB<br/>Reloc 白名单 -> .s5p"]
    S3 --> S4["4. 自动化验证<br/>Host 单测 + Safe-Updater<br/>+ QEMU 14 场景仿真"]
    S4 --> S5["5. SD 卡部署与灰度<br/>拷入 A:\MODS\<br/>显式写入 LIST.TXT"]
    S5 --> S6["6. 维护与演进<br/>全局设置查状态 / 改顺序<br/>停用自动清理 KV"]
    S6 -.->|"迭代仅重编 .s5p<br/>0 次擦写 NAND"| S2
```

核心工程理念：**机身 NAND 只刷一次底座（`S5___V29_DEVKIT_BASE.bin`，47/48 分区与官方 V2.9 0 字节差异，`20_osdover.bin` 0 字节改动）**，插件从开发、调试、升级到卸载全程只需读写 SD 卡的 `A:\S5_DK.BIN`、`A:\MODS\*.s5p` 与 `A:\MODS\LIST.TXT`，拔卡即可 100% 退回纯净原厂系统（菜单项也会自动还原为原厂「在线使用手册」）。

---

## 三、阶段 1：规划、菜单自主权与固件地址核查

动手写代码前，先完成 3 项核查：

### 1. 自主决定插件 UI 形态（左侧一/二级纵向条完全由插件自行控制）

控制面板固定运行在 **全屏纯黑模式（`#000000`）**：左侧为类官方风格的**真实一/二级纵向菜单条**（不含模拟原厂图标，也不含底部按键提示栏，右侧主列表区每页可容纳 **7 行**）。

每个插件在 `s5_plugin_init(const S5CoreApi *api)` 中可**完全自主决定**是否使用左侧一级、二级纵向条：

| 插件 UI 形态 | 适用场景 | 注册方式 | 左侧纵向条表现 | 在「全局设置 → 插件列表」可见？ |
| :--- | :--- | :--- | :--- | :--- |
| **无菜单（纯后台插件）** | 纯底层补丁 / 后台 Hook / 自动逻辑 | 不调用 `ui_add_l1_tab` / `ui_register_item` | 不占任何纵向条槽位 | **是**（显示 `已启用`，按 `SET` 查内存与基址） |
| **仅一级菜单（单纵向条）** | 仅 1 组参数，无需二级分类 | `l1 = api->ui_add_l1_tab("插件名", FOURCC)`，再直接 `api->ui_register_item(l1, &item)` | 选中该项时**自动隐藏二级纵向条**，右侧内容区展宽 | **是** |
| **一级 + 二级菜单（双纵向条）** | 选项丰富，需要多个子分类（参考 [v_patch.c](../plugins/v_patch.c)） | `l1 = api->ui_add_l1_tab("插件名", FOURCC)` → `l2 = api->ui_add_l2_tab(l1, "子分类")` → `api->ui_register_item(l2, &item)` | 选中该一级项时**自动展开左侧二级纵向条** | **是** |
| **兼容旧式直挂根页** | 早期直接往 `S5_UI_PAGE_ROOT` 注册的插件 | `api->ui_register_item(S5_UI_PAGE_ROOT, &item)` | 仅当有条目直挂根页时自动生成 `插件功能` 一级条；否则不显示 | **是** |
| **附加取景 HUD / 模态弹窗** | 取景器叠加、危险操作二次确认、状态详情提示 | `api->ui_register_hud()` / `api->ui_show_dialog()` | 弹窗带 72% 压暗遮罩，居中浮于纯黑界面或取景画面之上 | **是** |

> **内置「全局设置」纵向菜单**：所有插件初始化完成后，框架自动在左侧一级纵向条末尾追加 **`全局设置`**，并展开 2 个二级纵向条：
> 1. **`插件列表`**：按 `MODS\LIST.TXT` 顺序在右侧逐行列出当前所有插件及其状态（`已启用` / `失败:CRC错` / `失败:未找到` / `失败:初始化` 等）；选中任意插件按 `SET` 弹出详情模态框查看代码大小、BSS 数据大小与加载基址；
> 2. **`配置管理`**：提供 `保存当前配置`（立即落盘 + Toast 反馈）、`恢复默认设置`（二次确认弹窗）与 `已启用插件数`。

### 2. 核查目标固件地址与安全红线

- 先查阅单一真相源 [registry/s5_v29.json](../registry/s5_v29.json) 中已验证的 60 个函数符号、8 个 RAM 状态变量与 17 个 Hook 点（完整硬件与原生子系统地址见 [S5_HARDWARE_AND_FIRMWARE_ARCH.md](S5_HARDWARE_AND_FIRMWARE_ARCH.md)）。
- 若要 Hook 新地址，必须满足两条硬红线（运行时也会由 `s5_hook` 强制拦截）：
  - **不得落入 49 个硬件保护区间**（47 个 Safe-Updater v2 核心受保护区 + `0x070F8000` 5,144 B 机内刷前门禁 v2 + `0x070FA000` Stage-1 引导器），否则返回 `S5_HOOK_ERR_PROTECTED (-2)`；
  - 若使用 `hook_inline()`，目标函数前 4 字节序言**不得包含 PC 相对加载（`ldr [pc]`/`adr`）、分支（`b`/`bl`/`cbz`/`tbb`）或 `IT` 块**，否则返回 `S5_HOOK_ERR_UNSAFE_PROLOGUE (-5)`；若序言不安全，优先改为对其调用点使用 `hook_bl()`。

### 3. 核对系统与 UI 资源预算

| 资源项 | 当前上限 | 说明 |
| :--- | :--- | :--- |
| 单个 `.s5p` 链接上限 | `256 KB` | `sdk/include/generated/s5_plugin.ld`（由 `tools/sdkgen.py` 自动生成） |
| 多插件共享竞技场 | **`1,268 KB`（`1.24 MiB`）RWX**（3 段 Best-Fit：`0x07205000` 392K + `0x07140000` 768K + `0x070DD000` 108K） | 最多同时加载 `S5_PLUGIN_MAX_COUNT = 16` 个插件，零重刷 NAND |
| 单函数静态栈帧 | `<= 1024 B`（禁止 VLA） | RTOS 任务栈约 `4 KB`，Gate 3 强制审计 |
| 全局 UI 槽位上限 | 分类/页面 `24` / 条目 `96` / HUD `4` / 每页 `7` 行 | `S5_UI_MAX_PAGES`、`S5_UI_MAX_ITEMS`、`S5_UI_MAX_HUDS`、`S5_UI_ROWS_PER_PAGE` |
| 单插件 KV 存储配额 | `4 KB`（全局池 `16 KB`，最多 `160` 条目） | 详见第四章第 5 节 KV 用户数据服务 |

---

## 四、阶段 2：编写插件源码

### 1. 铁律与约束（编译期 + 运行期双门禁强制执行）

| 约束 | 原因 | 正确做法 |
| :--- | :--- | :--- |
| **严格 FAT32 8.3 文件名** | 松下 FAT32 驱动 `0x067DBF38 -> 0x06678908` **不支持 VFAT 长文件名 (LFN)**：`cmp r4, #8` 与 `cmp r3, #4` 对任意主名 `> 8` 或扩展名 `> 3` 的路径段直接返回 **`0xA402`**（所有 `<= 32 GB` FAT32 SDHC 卡必触发） | `plugins/<stem>.c`、输出 `<stem>.s5p` 及插件读写的所有 SD 目录/文件名**必须严格符合 ASCII 8.3**（主名 `1..8` 字符、扩展名 `<= 3` 字符、仅 `[A-Za-z0-9_-]`，严禁空格与中文）；Gate 3 与 QEMU `fs_open` 均强制拦截 |
| **零外部链接符号** | `.s5p` 独立编译（`-nostdlib`），链接期不依赖任何固件符号或 libc | 仅 `#include "s5_plugin_abi.h"`，全部能力经 `const S5CoreApi *api` 调用；需要字符串/内存拷贝时写轻量 `static` 辅助函数 |
| **默认零 FPU / NEON（支持显式 Opt-in）** | 默认保持零浮点以降低栈压与中断风险；经实机验证 RTOS 完整保存 VFPv4-D32 (`d0..d31` + `FPSCR`) | 日常插件全部使用定点数或预编码 IEEE-754 位模式；重算力图像插件可在源文件前 1024 B 加入 `/* S5_ALLOW_NEON */` 按需启用 `-mfpu=neon-vfpv4 -mfloat-abi=softfp`（详见 [DEVKIT_ENGINEERING_GUIDE.md](DEVKIT_ENGINEERING_GUIDE.md)） |
| **零堆分配 (`malloc`)** | 裸机无通用堆管理器，防止内存碎片与泄漏 | 状态全部声明为 `static` 全局变量（自动放入 `.bss`，加载器保证清零） |
| **零非对齐访问** | ARMv7 Device/严格对齐域会直接触发 Data Abort | 编译参数强制 `-mno-unaligned-access`，反序列化字节流逐字节拼装 |
| **持久化 `next_fn_slot`** | 链式 Hook 引擎会在后续插件挂载/卸载时动态改写 `*next_fn_slot` | 传入 `hook_bl` / `hook_inline` 的 `&s_next_fn` **必须是 `static` 全局变量地址，严禁传栈局部变量地址** |
| **DMA 与多核缓存同步** | Cortex-A7 4 核 + ISP/SDMMC DMA 非一致性 | SD 卡读写统一走 `api->file_read_all/write_all`（已内置只读 `0x0001`、32B 对齐与写前 `FS_SEEK(fd,0,1)`）；写入共享 RAM / YUV 缓冲后必须调 `api->dcache_clean(addr, len)` |

### 2. 完整实战模板（链式 Hook + 自主一二级菜单 + 模态弹出框 + KV 持久存储）

在 `plugins/` 目录下新建 `my_mod.c`（主名 `<= 8` 个 ASCII 字符）：

```c
#include "s5_plugin_abi.h"

#define VA_LV_STYLE_GATE   0x066A07F4u
#define FOURCC_MYMOD       0x444F4D59u /* "YMOD" — 唯一 4 字节插件标识 */

typedef int (*lv_style_fn)(uint32_t style);

/* 所有跨回调状态与 next 指针必须为 static，切勿放在栈上！ */
static const S5CoreApi *s_api        = 0;
static S5KvHandle       s_kv         = S5_KV_INVALID_HANDLE;
static lv_style_fn      s_next_style = 0;
static S5HookId         s_id_style   = S5_HOOK_INVALID_ID;

static int32_t          s_enabled    = 0;
static int32_t          s_strength   = 50;
static uint32_t         s_hit_count  = 0u;

/* 1. 链式 Hook：执行完自身逻辑后务必传递给 s_next_style（LIST.TXT 下一插件或原厂） */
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

/* 3. 模态弹出框回调：btn_idx = 0(左键) / 1(右键) / -1(按 Q 或 PLAY 取消) */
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

/* 4. 插件唯一入口：必须放入 .text.s5_plugin_init 段；返回非 0 将自动回滚本插件已注册 UI */
__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    if (!api || api->abi_major != S5_PLUGIN_ABI_MAJOR)
        return -1;
    s_api = api;

    /* (可选) 打开本插件专属 KV 命名空间并读取自定义持久化数据 */
    s_kv = api->kv_open_self();
    if (s_kv != S5_KV_INVALID_HANDLE) {
        int32_t saved_str = 50;
        if (api->kv_get_i32(s_kv, "strength", &saved_str) == S5_KV_OK)
            s_strength = saved_str;
    }

    /* 挂载动态链式 Hook（注：此处仅演示 hook_inline 语法；真实 LUT 业务插件请改用 hook_bl(0x066AE7C4) 避免污染回放/测光，详见 DEVKIT_ENGINEERING_GUIDE.md） */
    if (api->hook_inline(VA_LV_STYLE_GATE, (void *)my_lv_style_gate,
                         &s_id_style, (void **)&s_next_style) != S5_HOOK_OK) {
        return -2;
    }

    /* 方式 A（双纵向条：一级 + 二级菜单）：若只需一级菜单，直接把控件注册到 l1_my 而不建 l2 即可！ */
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

> 若你的插件**只需要一级菜单**，仅调用 `l1 = api->ui_add_l1_tab("插件名", FOURCC)` 并直接把控件注册到 `l1`（不调用 `ui_add_l2_tab`），选中时左侧会自动隐藏二级纵向条并展宽内容区；若为**纯后台插件**，完全不调用 `ui_*` 即可（仍可在「全局设置 → 插件列表」查看）。

### 3. 模态弹出框（Modal Dialog）与 Toast 用法

- **Toast 轻量提示**：`api->ui_toast("操作成功", 1500u)`，显示在底栏上方且不打断焦点，到期自动消失。
- **模态弹出框**：`api->ui_show_dialog(&spec)` / `api->ui_close_dialog()`：
  - **单按钮提示框**：将 `spec.btn_right = NULL`（`btn_left` 默认 `"确定"`）；
  - **双按钮确认框**：同时提供 `btn_left`（默认 `"取消"`）与 `btn_right`（如 `"确认"`），并通过 `default_btn`（`0` 或 `1`）指定默认焦点；
  - **多行正文**：`spec.message` 支持 `\n` 换行（最多显示 3 行，单行建议 `<= 22` 个全角中文字符）；
  - **严格按键独占**：弹窗显示期间自动铺设 72% 压暗遮罩并拦截全部物理按键（左右/上下切换按钮，`SET` 触发 `on_result(ctx, 0|1)`，`Q`/`PLAY`/`BACK` 触发 `on_result(ctx, -1)`），底层菜单光标不会漂移，也不会穿透到相机原厂系统。

### 4. 动态刷新机制、物理按键与 3,755+ 中文字库

- **3 级动态刷新策略**：
  - **L1（事件驱动，默认）**：用户操作按键时立即重绘，空闲 0% CPU/GPU 开销；
  - **L2（插件推送）**：后台 Hook 修改状态后调用 `api->ui_invalidate()`（内置 `50ms` 节流防抖）或 `api->ui_toast()`；
  - **L3（周期动态监控）**：控件勾选 `S5_UI_FLAG_LIVE` 并设 `refresh_ms`（默认 `100ms` = 10 Hz，最快允许 `50ms` = 20 Hz）；框架对格式化文本计算 FNV-1a 哈希，**内容不变时直接跳过 GPU 绘制**。
- **实机验证物理按键映射**（直接截获 `0x06642F5C` 轮询包 + 四路防穿透，类官方三列焦点切换）：
  - **上 / 下**：方向键上/下、摇杆上/下、后拨轮逆/顺时针（在当前聚焦列上下移动）；
  - **左（`LEFT`）**：焦点向左切列（`右侧列表 → 左侧二级纵向条 → 左侧一级纵向条`）；
  - **右（`RIGHT`）**：焦点向右切列（`一级纵向条 → 二级纵向条 → 右侧列表`）；在右侧列表时步进 `+1`；
  - **前 / 后顶拨盘（`DIAL_L` / `DIAL_R`）**：在右侧列表内直接 `-1` / `+1` 调节数值或枚举，在纵向条内切换上下分类；
  - **确认（`SET` / `AF-ON` / 摇杆中键）**：在纵向条中向右进入列表；在列表中翻转开关、步进数值或触发动作/弹出框；
  - **退出（`Q.MENU` / `PLAY` / `DELETE/BACK`）**：有弹窗或子页时先关闭/返回，否则自动保存脏配置并关闭控制面板；
  - **恢复默认**：`DISP.`。
- **3,755+ 内置常用中文抗锯齿字库**：
  - `S5_DK.BIN` 已内置全部 **3,755 个 GB2312 一级常用汉字** + ASCII + 常用中文标点 + 繁体界面字符（2-bit 4 级抗锯齿，单张 128 字节对齐零拷贝动态字形缓存，严格满足实机 DMP OpenVG `vgCreateImageStandardDataDMP` 128B 对齐硬件约束）。
  - **日常开发编写绝大多数中文菜单时无需重编 `S5_DK.BIN`**；仅当插件文案包含生僻字（GB2312 二级字或特殊符号）时，运行一次 `build_devkit.py --mod-only` 让 `tools/gen_font_pack.py` 自动扫描 `plugins/*.c` 补字并同步更新 SD 卡上的 `S5_DK.BIN` 即可。

### 5. 统一 KV 用户数据持久化服务（A/B 乒乓双槽防断电）

除了 UI 控件勾选 `S5_UI_FLAG_PERSIST` 自动持久化外，插件还可通过 `S5CoreApi` 直接读写隔离的 KV 存储（落盘至 `A:\S5_UD_A.BIN` & `A:\S5_UD_B.BIN`，严格 FAT32 8.3，带单调递增版本号与 IEEE CRC32）：

- **获取隔离句柄**：在 `s5_plugin_init()` 内调用 `S5KvHandle h = api->kv_open_self();`（自动绑定到本插件规范化名称，如 `my_mod`，跨插件零越权）。
- **支持 5 种类型**：`kv_get/set_i32`、`kv_get/set_u32`、`kv_get/set_i64`、`kv_get/set_str`（UTF-8 字符串）、`kv_get/set_blob`（二进制块，单值上限 `1024 B`），以及 `kv_exists`、`kv_del`、`kv_clear_self`。
- **同步落盘**：调用 `api->kv_flush()` 自动交替写入较旧的 A/B 槽位（断电破坏新槽时，下次开机自动无损回退旧槽）；用户在控制面板按 `Q` 退出或点击「全局设置 → 保存当前配置」时也会自动 flush。
- **停用自动清理（Strategy A）**：当某个插件被从 `A:\MODS\LIST.TXT` 移除或注释后，下次开机核心会自动从内存与 A/B 双槽彻底清理该插件的残留数据（列表里存在但仅临时加载失败/CRC 损坏的插件数据会被保留，不会误删）。

---

## 五、阶段 3：编译、静态审计与 `.S5P` 封装

### 1. 常用构建命令

```bash
# 首次从官方 S5___V29.bin 一键构建 Safe-Updater v2 基线 + 底座固件 + Core + 全部 .S5P 插件
python tools/build_devkit.py --official <path/to/S5___V29.bin>

# 日常插件开发迭代（推荐）：重编 S5_DK.BIN + 全部 plugins/*.c -> out/mods/*.s5p，并强制跑全量验证
python tools/build_devkit.py --mod-only

# 全量构建（含 Stage-1 引导器与 90MB 底座固件 S5___V29_DEVKIT_BASE.bin，47/48 分区 0 字节差异）
python tools/build_devkit.py

# 仅复核现有产物（Safe-Updater v2 --strict + QEMU 14 场景）
python tools/build_devkit.py --verify-only
```

### 2. `.S5P` 编译参数与二进制结构揭秘

`build_devkit.py` 为每个 `plugins/<stem>.c` 执行以下严格流水线：

1. **编译**：
   ```text
   arm-none-eabi-gcc -mcpu=cortex-a7+nofp -mthumb -mfloat-abi=soft -mno-unaligned-access \
     -mword-relocations -ffreestanding -fno-builtin -fno-stack-protector \
     -ffunction-sections -fdata-sections -fstack-usage -Wall -Wextra -Werror -Os
   ```
   > 关键参数 `-mword-relocations` 强制 GCC 将所有绝对地址常量放入 32 位字池（产生 `R_ARM_ABS32`），避免产生拆分的 `MOVW/MOVT` 立即数重定位。
2. **零基址链接**：使用 `sdk/include/generated/s5_plugin.ld`（`ORIGIN = 0x00000000`）并开启 `-Wl,--emit-relocs` 保留完整重定位节。
3. **5 道自动化静态安全审计**：
   - **FAT32 8.3 文件名门禁**：校验 `plugins/<stem>.c` 主干 `len(stem) <= 8` 且仅含 ASCII `[A-Za-z0-9_-]`，防止松下 FAT32 解析器 (`0x06678908`) 在实机报 `0xA402` 拒载；
   - **Zero-FPU 门禁**：Capstone 反汇编整个 `.text`，发现任何 VFP/NEON 指令立即中止构建（若插件前 1024 B 显式声明 `/* S5_ALLOW_NEON */`，则自动切至 `-mfpu=neon-vfpv4 -mfloat-abi=softfp` 放行，绝不允许 `-mfloat-abi=hard`）；
   - **Zero-ARM-BLX 门禁**：禁止任何立即数 `blx #...`（防止误切 ARM 模式）；
   - **栈预算门禁**：解析 `.su` 文件，任何函数栈 `> 1024 B` 或存在动态栈分配立即失败；
   - **重定位白名单门禁**：校验 ELF 所有重定位条目——**零未定义外部符号**，仅允许 PC 相对重定位与 4 字节对齐的 `R_ARM_ABS32 (2)` / `R_ARM_TARGET1 (38)`。
4. **封装 `"S5P1"` 文件**（`out/mods/<stem>.s5p`）：
   ```text
   +-----------------------------------+  0x00 (32 B S5PluginHeader)
   | magic        = "S5P1" (0x31503553)|
   | abi_major    = 2                  |
   | entry_off    = s5_plugin_init | 1 |
   | payload_size = 4B-padded progbits |
   | bss_size     = .bss bytes to zero |
   | reloc_count  = N                  |
   | crc32        = IEEE CRC32(P || R) |
   | flags        = 0                  |
   +-----------------------------------+  0x20 (payload_size B)
   | Payload (.text + .rodata + .data) |
   +-----------------------------------+  0x20 + payload_size (N * 4 B)
   | Reloc Table (uint32_t offsets[])  |
   +-----------------------------------+
   ```

---

## 六、阶段 4：自动化测试与双层 QEMU（14 场景 HLE + `pvc03v` 全启动链）仿真验证

每次构建均自动串联 5 道门禁，任何一道失败均阻止发布：

```mermaid
flowchart LR
    G1["Gate 1<br/>SSOT 注册表核验<br/>+ 3,755+ 中文字库"] --> G2["Gate 2<br/>Host 单元测试<br/>Hook + UI + 弹窗 + KV"]
    G2 --> G3["Gate 3<br/>ARMv7 交叉编译<br/>+ 5 项静态安全审计"]
    G3 --> G4["Gate 4<br/>Safe-Updater v2<br/>--strict 防变砖校验"]
    G4 --> G5["Gate 5<br/>QEMU Cortex-A7<br/>14 场景实测"]
```

其中 Gate 5（`tools/verify_qemu.py`）覆盖 **14 组真实 ARMv7 仿真场景**，包括无卡直通、热插卡加载、双卡槽 CRC 容灾、连续崩溃熔断、显式 `LIST.TXT` 隔离、正/反序链式 Hook 与原子卸载、机内刷前门禁实时跑通、**OpenVG 960×640 全屏纯黑/全局设置/模态弹窗/3,755+ 汉字实机级出图校验（含 128B 对齐与 VG 状态零污染断言）**、统一 KV A/B 断电回滚与策略 A 自动清理、休眠/唤醒 EGL 上下文拆毁重建、1024×768/NEON 实机保真以及 `dram_sleep` 免拔电池热启自清理。此外可通过 `tools/doctor.py` 做 `< 1s` 环境/产物/文档预检，或通过 `tools/run_qemu_suite.py` 串联 3 个插件专项套件与 L3 `pvc03v` 全启动链硬件级仿真（见 [qemu/README.md](../qemu/README.md)）。

### 常见构建与加载错误码速查

| 阶段 / 错误码 | 含义 | 常见原因与修复 |
| :--- | :--- | :--- |
| `FAT32 8.3 Gate FAILED` | 插件文件名超出 FAT32 8.3 上限 | 将 `plugins/<stem>.c` 缩短至 `<= 8` ASCII 字符（如 `my_long_mod.c` -> `my_mod.c`），否则实机 FAT32 `0x06678908` 必返 `0xA402` |
| `Zero-FPU Gate FAILED` | 检测到 VFP/NEON 指令 | 代码中误写了 `float`/`double` 或隐式浮点除法，改为整数运算 |
| `Stack Gate FAILED` | 单函数栈帧 `> 1024 B` 或动态栈 | 把大数组（如缓冲/结构体数组）改为 `static` 全局变量，禁用 VLA |
| `Reloc Gate FAILED: undefined external symbol` | 引用了未定义外部符号 | 误调了 `memcpy`/`strlen`/`s5_fw_*` 等外部函数，改走 `api->*` 或写 `static` 实现 |
| `Reloc Gate FAILED: unsupported ARM reloc type` | 出现非白名单重定位（如 `MOVW/MOVT`） | 检查编译参数是否保留 `-mword-relocations` |
| `S5_PLG_ERR_OPEN (1)` / `FS 0xA402` | 找不到插件文件或违反 FAT32 8.3 命名 | 检查 `LIST.TXT` 拼写与 `A:\MODS\` 文件名是否一致，并确认目录名与文件名均满足主名 `<= 8`、扩展名 `<= 3` 的 ASCII 8.3 规范 |
| `S5_PLG_ERR_HDR (2)` | 头部或 ABI 版本不匹配 | 重新用匹配当前 `S5_PLUGIN_ABI_MAJOR` 的 SDK 编译插件 |
| `S5_PLG_ERR_CRC (3)` | SD 卡文件损坏 | 重新拷贝 `.s5p` 文件并安全弹出 SD 卡 |
| `S5_PLG_ERR_OOM (4)` | 3 段式插件竞技场（1,268 KiB：`392K + 768K + 108K`）剩余空间不足 | 缩减 `.bss` 静态数组或减少同时启用的重型插件 |
| `S5_PLG_ERR_INIT (6)` | `s5_plugin_init()` 返回非 0 | 查看「全局设置」插件详情弹窗中的返回码（UI 项已自动回滚），检查目标 Hook 是否返回 `-2/-5/-7` |
| `S5_HOOK_ERR_PROTECTED (-2)` | 命中 49 区间硬件红线 | 严禁 Hook 47 个 Safe-Updater v2 核心保护区 / Safe-To-Flash 门禁 / Stage-1 引导器区间 |
| `S5_HOOK_ERR_UNSAFE_PROLOGUE (-5)` | 函数序言含 PC 相对指令 | 改用 `api->hook_bl()` 挂接该函数的调用点 |
| `S5_HOOK_ERR_CONFLICT (-7)` | 同一地址混用 BL/Inline 或字节重叠 | 统一挂接方式或调整 Hook 地址 |

---

## 七、阶段 5：SD 卡部署、实机运行与排障

### 1. SD 卡标准目录结构（支持卡槽 1 `A:\`，缺失时自动回退卡槽 2 `B:\`，全部遵循严格 FAT32 8.3）

```text
SD 卡根目录 (A:\ 或 B:\)
├── S5_DK.BIN              # Stage-2 核心运行时 (out/S5_DK.BIN)
├── S5_UD_A.BIN            # 自动生成的统一 KV A/B 持久数据槽 A（无需手动创建）
├── S5_UD_B.BIN            # 自动生成的统一 KV A/B 持久数据槽 B（无需手动创建）
├── S5_DK.LOG              # 核心启动自检日志（无需手动创建）
└── MODS\
    ├── LIST.TXT           # 严格显式启用清单（默认启用 lut17.s5p 与 v_patch.s5p）
    ├── lut17.s5p          # 默认启用：17³ 直出 JPEG LUT + 实时监看同步 + 时间水印
    ├── v_patch.s5p        # 默认启用：视频不限时 + 5.4K/5.9K/ALL-I/码率解锁
    ├── neontst.s5p        # 可选自检（默认注释）：NEON/VFPv4 硬件自检
    └── my_mod.s5p         # 只有写入 LIST.TXT 且符合 8.3 规范才会被加载！
```

### 2. `LIST.TXT` 语法与语义规则

```text
# 以 # 开头的行为注释，自动忽略空行、UTF-8 BOM、前后空白与重复项（大小写不敏感）
# 自上而下决定：1) 插件 init 顺序  2) 同目标链式 Hook 执行顺序  3) 控制面板 UI 排列顺序
# 所有插件文件名必须符合 FAT32 8.3（主名 <= 8 ASCII 字符，扩展名 .s5p）
lut17.s5p
v_patch.s5p
# neontst.s5p
```

- **严格显式白名单**：目录里未写入 `LIST.TXT` 的 `.s5p` **绝不会被加载**；没有 `LIST.TXT` 则加载 0 个插件（但仍可打开控制面板进入「全局设置」）。
- **单插件故障隔离**：若某一行对应的 `.s5p` 缺失、CRC 错误或 `init` 返回非 0，加载器会记录错误并自动跳过，不影响其余合法插件正常加载，并可在「全局设置」二级页直接查看错误详情。

### 3. 实机加载时序与排查路径

1. **首次刷机底座（仅需一次）**：使用满电官方电池刷入通过 `lumix-s5-safe-updater v2 --strict` 的 `out/S5___V29_DEVKIT_BASE.bin`。
2. **开机激活**：按任意实体键触发 Stage-1 极简引导器，热加载 `S5_DK.BIN` 及 `LIST.TXT` 插件（并自动动态改名 `05_postboot1` 菜单文案，支持异步加载自愈）；进入机身 **「设置 → 其他 → 自定义控制面板」** 即可看到全屏纯黑界面与各插件注册的菜单。
3. **机内诊断**：
   - 在一级菜单末尾打开 **「全局设置」** 二级页，可直接查看 `LIST.TXT` 中当前开启的所有插件状态（`已启用` 或 `失败:<原因>`），选中任意插件按 `SET` 弹出模态详情框查看代码/数据占用与加载基址；
   - 将 SD 卡插回电脑查看 `A:\S5_DK.LOG` 确认核心运行时正常启动（含 `drv/plg/hk/ui/pb1/om` 诊断字段）；若在 FAT32 卡上未生成日志，优先核查文件名是否满足严格 8.3（`S5_DK.BIN`，非 `S5_DEVKIT.BIN`）；
   - **连续崩溃熔断保护**：若新插件导致开机异常，连续失败达到 `S5_BOOT_GUARD_MAX_FAILS (2)` 次时 Stage-1 自动进入 `safe_mode` 退回纯净原厂；直接拔卡或从 `LIST.TXT` 删除问题插件即可恢复。
4. **终极救砖兜底**：通道 4 救砖核 100% 受硬件红线与机内门禁保护；如遇任何极端异常，将官方 `MC801.upd`（**严禁使用 `MC801e.upd`**）放入卡槽 1 根目录，自拍拨盘 + `AF-ON` + `PLAY` 开机即可无痛盲刷恢复。

---

## 八、阶段 6：卸载、回滚与版本演进

- **临时停用 / 卸载单个插件**：只需在 `A:\MODS\LIST.TXT` 中给对应行加 `#` 注释或删掉该行，重启相机即可彻底停用，无需删除 `.s5p` 文件；其 KV 持久数据也会在下次开机按策略 A 自动从 A/B 双槽清理。
- **调整插件优先级**：直接调换 `LIST.TXT` 中的行序，下次开机立即按新顺序执行链式 Hook 与排列 UI，**无需重新编译任何文件**。
- **配置隔离与向前兼容**：统一 KV 存储以规范化插件名隔离命名空间，UI 持久化控件以 `ui_<item_id>` 键名存入对应插件空间。修改某个配置项的语义或取值范围时，请分配新的 `item_id` 或 KV key 以避免读取旧值。
- **ABI 版本演进**：插件入口强制校验 `api->abi_major == S5_PLUGIN_ABI_MAJOR`；当 Core 升级主 ABI 版本时，旧版 `.s5p` 会被安全拒绝（`S5_PLG_ERR_HDR`）而非带病崩溃，只需用新头文件重新编译即可升级。

> **进阶开发必读**：编写涉及**视频码率/Open Gate**、**ISP LUT / 静态直出 JPEG (CDU)**、**自定义 OpenVG HUD / 休眠与关机生命周期**、**3 核 SMP + NEON 加速**或**无串口实机排障**的插件前，请务必阅读 [DEVKIT_ENGINEERING_GUIDE.md](DEVKIT_ENGINEERING_GUIDE.md) 与 [S5_HARDWARE_AND_FIRMWARE_ARCH.md](S5_HARDWARE_AND_FIRMWARE_ARCH.md)。
