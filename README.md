# lumix-s5-devkit (ABI v3 — Clean-Slate Chained Dynamic Hook + Explicit `LIST.TXT` Plugin System)

基于内置 [safe-updater/](safe-updater/README.md)（机内 Safe-To-Flash 硬门禁 v2 与防变砖校验器）从零干净构建的 **Panasonic Lumix DC-S5 (MC801) V2.9** 现代 C 开发套件。

## 文档导航

| 文档 | 定位与核心内容 |
| :--- | :--- |
| [docs/PLUGIN_LIFECYCLE_GUIDE.md](docs/PLUGIN_LIFECYCLE_GUIDE.md) | **新手入门与全生命周期构建手册**：依赖安装、插件代码模板、5 门禁构建命令、SD 卡部署与卸载演进 |
| [docs/NEW_CAMERA_DEPLOY_GUIDE.md](docs/NEW_CAMERA_DEPLOY_GUIDE.md) | **全新 DC-S5 新机部署与应急救砖指南**：跨平台 USB 服务模式 EEPROM 备份、纯 RAM 首次解锁（3.0 外壳 `S5___V30.BIN` → 2.0 实装机身）、SD 卡防呆配卡/热更新与通道 4 救砖 |
| [docs/DEVKIT_ENGINEERING_GUIDE.md](docs/DEVKIT_ENGINEERING_GUIDE.md) | **核心工程开发手册**：15 条实机铁律、休眠/关机生命周期、视频/Open Gate、ISP LUT/CDU 直出 JPEG、NEON Opt-in 与 16 条历史踩坑总录 |
| [docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md](docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md) | **DC-S5 硬件特性与原生固件架构参考**：SoC/多核/协处理器、MMU、外设 MMIO、UPD-v2 48 分区、启动链与原生子系统实现 |
| [docs/TESTING_AND_QEMU_GUIDE.md](docs/TESTING_AND_QEMU_GUIDE.md) | **测试工作流与双层 QEMU 仿真指南（L0～L3）**：`doctor` / `check_docs`、L2 HLE vs L3 `pvc03v` 互补分工、命令速查与失败取证排障 |
| [docs/DEVLINK_USB_PTP.md](docs/DEVLINK_USB_PTP.md) | **USB-C PTP 零拔卡热加载与实时调试手册（DevLink）**：`PC (Tether)` 联机配置、Linux udev 免 `sudo` 规则、`s5_dev.py` 命令速查与 `0x9D01..0x9D0B` 协议规范 |
| [FIRMWARE_FEATURES.md](FIRMWARE_FEATURES.md) | DevKit 分层内存映射、Hook/插件/KV 基础设施功能定义 |
| [qemu/README.md](qemu/README.md) | **L3 全启动链硬件级 QEMU (`pvc03v`)**：QEMU 8.2.2 编译补丁、零私有 dump 镜像构建与 VNC/QMP 交互手册 |
| [safe-updater/docs/SPEC.md](safe-updater/docs/SPEC.md) | Safe-Updater v2 防变砖校验、23 硬锁分区与 47 保护区规范 |

## 核心架构

1. **NAND 底座（刷机一次，永不重刷，`47/48` 分区与官方 V2.9 0 字节差异）**
   - `0x070F8000..0x070F9FFF` (8 KB)：**完全锁定**的 [Safe-Updater v2](safe-updater/docs/SPEC.md) 机内 Safe-To-Flash 刷前硬门禁（5,144 B，原封不动；通道 4 与附件 UPD v2 自动直通）。
   - `0x070FA000..0x070FBFFF` (8 KB)：**984 B 极简 Stage-1 引导器**（纯 C 零内联汇编、零硬编码业务 Hook），仅在 `03_program.bin` 中放置 2 个透明触发点（`0x064759C6` 与 `0x06642F5C`），负责带 CRC32 校验与 `0x07202000` 连续崩溃熔断地热加载 `A:\S5_DK.BIN`（或 `B:\S5_DK.BIN`）。
   - `07_postboot3.bin`、`05_postboot1.bin`、`20_osdover.bin` 在 NAND 中 **0 字节改动**，跨地址域 Hook 与菜单改名均在运行时动态挂载。

2. **SD 卡 Stage-2 核心运行时 (`A:\S5_DK.BIN` @ `0x07100000`)**
   - **尾插双向链表动态链式 Hook 引擎 (`sdk/src/s5_hook.c`)**：
     - 同一目标地址（无论是 `s5_hook_inline` 还是 `s5_hook_bl`，含跨地址域 `07_postboot3`）支持多个插件依次链式挂载。
     - 采用 **尾插法 (Tail-Append)**：先启动的 Mod 位于链头，后启动的 Mod 追加到链尾，链尾指向原厂蹦床/原函数。
     - 执行顺序严格保证：`目标函数 -> Mod 1 -> Mod 2 -> ... -> 原厂实现`（完全等价于 `LIST.TXT` 行序）。
     - 支持 O(1) 摘除任意节点（链头 / 链中 / 链尾）；当链清空时，自动原位恢复 100% 原厂机器码并释放蹦床槽位。
     - 内置 **49 区间硬件红线防火墙**（47 个 Safe-Updater v2 核心保护区 + `0x070F8000` 刷前门禁 + `0x070FA000` 引导器）和 **Thumb-16/32 PC 相对指令安全分析器**。
   - **严格显式 `LIST.TXT` 可重定位插件加载器 (`sdk/src/s5_plugin_mgr.c`)**：
     - 仅读取 `A:\MODS\LIST.TXT`（回退 `B:\MODS\LIST.TXT`），支持 UTF-8 BOM、`#` 注释、空白裁剪、去重、路径穿越拦截。
     - **严禁目录自动扫描**：未在 `LIST.TXT` 中显式列出的 `.s5p` 文件**绝不加载**；不存在 `LIST.TXT` 时加载 0 个插件。
     - 单个插件损坏（如 CRC32 失败）会记录错误并跳过，不阻塞后续合法插件加载。

3. **独立可重定位插件 (`A:\MODS\*.s5p`, `"S5P1"` 格式)**
   - 链接基址 `0x00000000`，通过 `-mword-relocations -Wl,--emit-relocs` 编译并自动审计全量重定位表（仅允许 PC 相对重定位和 `R_ARM_ABS32` / `R_ARM_TARGET1`）。
   - 加载器将其载入 **3 段合计 `1,012 KB` RWX 插件竞技场**（`0x07205000` 392K + `0x07140000` 512K + `0x070DD000` 108K，Best-Fit 自动排布；另保留 `0x071C0000` 256K 作为 DevLink USB-C PTP 暂存区），逐项完成 IEEE CRC32 校验、基址重定位、`bss` 清零、4 核 I-Cache 同步（`ICIALLUIS`），并按 `LIST.TXT` 顺序调用 `s5_plugin_init(const S5CoreApi *api)`。

## SD 卡部署结构（⚠️ 强制 FAT32 严格 8.3 文件名规范）

> **[!IMPORTANT] 松下 FAT32 严格 8.3 文件名硬规范（实机反汇编实证）**  
> 松下 V2.9 固件的 `s5_fw_fs_open`（`0x067DC0D4`）在 **FAT32** SD 卡（包含所有 `<= 32 GB` SDHC 卡）上会进入 FAT32 分支 `0x067DBF38` 并调用短文件名校验器 **`0x06678908`**（**不支持 VFAT 长文件名 LFN**）：
> - `0x0667891C: cmp r4, #8` → **主文件名 `> 8` 字符**直接返回错误码 **`0xA402`**；
> - `0x06678922: cmp r3, #4` → **扩展名 `> 3` 字符**直接返回错误码 **`0xA402`**；
> - 仅 **exFAT**（`>= 64 GB` SDXC，`0x067DC15C -> 0x067DB28A`）允许长文件名。
>
> **铁律**：本项目所有经相机文件系统访问的目录名与文件名（运行时、配置、日志、插件 `.s5p` 及插件读写的数据文件）**必须严格满足 ASCII 8.3 规范**（主名 `1..8` 字符，扩展名 `<= 3` 字符，仅限 `[A-Za-z0-9_-]`，严禁中文与空格）。`tools/build_devkit.py` Gate 3 与 `tools/verify_qemu.py` 均已强制拦截超长文件名。

```text
SD 卡根目录 (槽 1: A:\ 或 槽 2: B:\)
├── S5_DK.BIN              # Stage-2 核心运行时 (out/S5_DK.BIN)
├── S5_UD_A.BIN            # 自动生成的统一 KV A/B 持久数据槽 A（8.3 规范）
├── S5_UD_B.BIN            # 自动生成的统一 KV A/B 持久数据槽 B（8.3 规范）
├── S5_DK.LOG              # 自动生成的启动诊断日志（8.3 规范）
└── MODS\
    ├── LIST.TXT           # 严格显式启动顺序与链式 Hook 顺序 (out/mods/LIST.TXT)
    ├── lut17.s5p          # [默认启用] 17³ 直出 JPEG LUT + 监看同步 + 时间水印
    ├── v_patch.s5p        # [默认启用] 视频不限时 + 5.4K/5.9K/ALL-I/码率解锁
    ├── sfx.s5p            # [可选] 28 槽自定义 WAV 提示音 + DMA-Safe 对焦静音（默认注释）
    └── neontst.s5p        # [可选] NEON/VFPv4 硬件自检（默认在 LIST.TXT 注释）
```

`LIST.TXT` 示例（自上而下决定启动顺序与链式 Hook 执行顺序）：

```text
# 仅此处显式列出的插件会被加载，且 Hook 执行顺序严格按行序自上而下
lut17.s5p
v_patch.s5p
# neontst.s5p
```

## 常用构建与强制 5 门禁验证命令

```bash
# 安装 Python 依赖（capstone / pyelftools / Pillow / numpy）
pip install -r requirements.txt

# 首次从官方原厂 S5___V29.bin 一键构建 Safe-Updater v2 基线 + DevKit 底座 + Core + 全部 .S5P 插件并跑完 5 道门禁
python tools/build_devkit.py --official <path/to/S5___V29.bin>

# 已有 build/S5___V29_SAFE_UPDATER_V2.bin 时，全量构建底座固件 + Core 运行时 + 全部 .S5P 插件，并自动跑完 5 道门禁 + QEMU 14 场景验证
python tools/build_devkit.py

# 构建并同时跑完 L2 插件专项 QEMU 套件（或用 --all-tests 额外串联 L3 pvc03v）
python tools/build_devkit.py --with-plugin-tests
python tools/build_devkit.py --all-tests

# 日常迭代（不重打 90MB NAND 固件，仅重编 S5_DK.BIN 与 plugins/*.c -> *.s5p，仍强制跑全量验证）
python tools/build_devkit.py --mod-only

# 仅复核现有产物（Safe-Updater v2 --strict + QEMU 14 场景仿真）
python tools/build_devkit.py --verify-only

# L0 极速预检 & 多层级 QEMU 编排（详细工作流与取证排障见 docs/TESTING_AND_QEMU_GUIDE.md）
python tools/doctor.py
python tools/run_qemu_suite.py --list
python tools/run_qemu_suite.py --tier l2       # 快速 HLE 全套 (core + neon + vpatch + lut17 + sfx)
python tools/run_qemu_suite.py                 # L2 + L3 pvc03v 全量编排（失败自动打包取证）

# 新机首次部署 & SD 卡运维（完整 4 步说明见 docs/NEW_CAMERA_DEPLOY_GUIDE.md）
python tools/s5_usb_deploy.py backup-eeprom --out-dir ./my_s5_backup
python tools/deploy_sd.py stage-first-flash --target <SD_ROOT>
python tools/s5_usb_deploy.py unlock-flash --backup-dir ./my_s5_backup --confirm UNLOCK_S5_V29
python tools/deploy_sd.py sync-mods --target <SD_ROOT>
python tools/deploy_sd.py make-rescue --official <S5___V29.bin> --target <RESCUE_SD_ROOT>
python tools/deploy_sd.py audit --target <SD_ROOT>

# 单独使用内置 Safe-Updater v2 工具链（构建纯净防变砖固件 / 校验任意固件 / 生成单 bit 拦截测试包）
node safe-updater/tools/build_s5_v29_safe_updater.mjs --official <S5___V29.bin> --out build/S5___V29_SAFE_UPDATER_V2.bin
node safe-updater/tools/verify_s5_v29_flash_safety.mjs out/S5___V29_DEVKIT_BASE.bin --strict
node safe-updater/tools/make_1bit_reject_test.mjs --in build/S5___V29_SAFE_UPDATER_V2.bin --out build/S5___V29_TEST_CH4_1BIT_REJECT.bin
```

> 工具链路径默认按 `环境变量 (S5_ARM_BIN / S5_QEMU / S5_FONT_PATH) -> 系统 PATH -> 常见默认目录` 自动探测，也可通过 `--arm-bin`、`--qemu`、`--font` 参数显式覆盖。

内置 Safe-Updater v2 详细用法与硬件安全规范请参阅 [safe-updater/README.md](safe-updater/README.md) 与 [safe-updater/docs/SPEC.md](safe-updater/docs/SPEC.md)。

## 编写新插件

在 `plugins/` 目录下新建 `my_mod.c`（⚠️ 文件名主干长度必须 **`<= 8` ASCII 字符**，例如 `my_mod.c` -> `my_mod.s5p`），仅需 `#include "s5_plugin_abi.h"` 并实现 `s5_plugin_init(const S5CoreApi *api)`：

```c
#include "s5_plugin_abi.h"

typedef uint32_t (*egl_swap_fn)(uint32_t dpy, uint32_t surf);
static const S5CoreApi *s_api = 0;
static egl_swap_fn      s_next_egl = 0;
static S5HookId         s_hook_id = S5_HOOK_INVALID_ID;

static uint32_t my_egl_swap(uint32_t dpy, uint32_t surf) {
    /* 前置逻辑... */
    return s_next_egl ? s_next_egl(dpy, surf) : 0u; /* 传递给 LIST.TXT 下一插件或原厂 */
}

__attribute__((section(".text.s5_plugin_init")))
int s5_plugin_init(const S5CoreApi *api) {
    s_api = api;
    return api->hook_inline(0x064C3CDAu, (void *)my_egl_swap, &s_hook_id, (void **)&s_next_egl);
}
```

运行 `python tools\build_devkit.py --mod-only` 即可自动生成 `out/mods/my_mod.s5p` 并通过 FAT32 8.3 文件名门禁、零 FPU、零 ARM-BLX、栈预算、重定位表白名单与 QEMU 全套验证；最后将其文件名加入 SD 卡的 `A:\MODS\LIST.TXT` 即可按指定顺序生效。
