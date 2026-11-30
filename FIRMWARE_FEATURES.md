# Panasonic Lumix DC-S5 (MC801 V2.9) DevKit 固件完整功能定义

> **目标机型**：Panasonic Lumix DC-S5 (`MC801`) 官方 V2.9 固件  
> **安全底座**：内置 [safe-updater/](safe-updater/README.md)（`S5___V29_SAFE_UPDATER_V2.bin`，47 核心保护区 + 23 硬锁分区 + 5,144 B 机内门禁 v2）  
> **当前 ABI 版本**：DevKit ABI v3（`S5DK`） + 可重定位插件 ABI v2（`S5P1`）  
> **核心定位**：防变砖 NAND 底座 + SD 热加载核心运行时 + 尾插双向链表动态链式 Hook 引擎 + 全屏纯黑动态 UI / 统一 A/B KV 存储 + 严格显式 `LIST.TXT` 多插件体系 + 强制 5 门禁自动化验证管线。  
> **配套文档**：入门构建见 [docs/PLUGIN_LIFECYCLE_GUIDE.md](docs/PLUGIN_LIFECYCLE_GUIDE.md)；工程铁律与专项插件实战见 [docs/DEVKIT_ENGINEERING_GUIDE.md](docs/DEVKIT_ENGINEERING_GUIDE.md)；硬件特性与原生固件实现见 [docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md](docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md)。

---

## 1. 系统总体分层与地址空间布局

系统划分为 **NAND 底座（刷机一次，永不重刷）**、**SD 卡 Stage-2 核心运行时** 与 **SD 卡独立可重定位插件（`.S5P`）** 三层。

### 1.1 非冲突内存映射（`03_program.bin` / `07_postboot3.bin` / 持久 RAM）

| 虚拟地址区间 | 大小 | 所属域 / 归属 | 功能说明 |
|---|---|---|---|
| `0x070DD000..0x070F7FFF` | 108 KB | `03_program.bin`（插件区 Arena 2） | `.S5P` 插件竞技场副段 2（门禁前全 `0xFF` 尾洞，Best-Fit 分配） |
| `0x070F8000..0x070F9FFF` | 8 KB | `03_program.bin`（**LOCKED**） | `lumix-s5-safe-updater` v2.1 机内 Safe-To-Flash 刷前硬门禁（5,224 B，严禁修改） |
| `0x070FA000..0x070FBFFF` | 8 KB | `03_program.bin`（DevKit） | Stage-1 极简引导器（984 B，`bss=0`，纯 C 零汇编，零硬编码业务 Hook） |
| `0x070FC000..0x070FFFFF` | 16 KB | `03_program.bin`（共享） | `S5BootstrapEnv`（`+0x0000`）、原子自旋锁（`+0x0100`）、4 KB 32B 对齐 DMA 缓冲（`+0x0400`） |
| `0x07100000..0x0713FFFF` | 256 KB | `03_program.bin`（SD 运行时） | Stage-2 核心运行时 `A:\S5_DK.BIN`（或 `B:\`，严格 8.3）加载区（RWX，调用官方 `05_postboot1` FDL 矢量字库，载荷仅 ~30 KB，含 `.bss` 实占 ~120 KB） |
| `0x07140000..0x071BFFFF` | 512 KB | `03_program.bin`（插件区 Arena 1） | `.S5P` 插件竞技场副段 1（回收原 1 MB Core 槽空间，Best-Fit 分配，零重刷 NAND） |
| `0x071C0000..0x071FFFFF` | 256 KB | `03_program.bin`（DevLink 暂存） | USB-C PTP DevLink 专用暂存区（`.s5p` 热加载 / 流式 SD 文件分块缓冲，详见 [docs/DEVLINK_USB_PTP.md](docs/DEVLINK_USB_PTP.md)） |
| `0x07200000..0x07201FFF` | 8 KB | `03_program.bin`（SD 运行时） | 共享运行时状态区 |
| `0x07202000..0x07203FFF` | 8 KB | `03_program.bin`（持久暂存区） | `S5BootGuard` 连续崩溃熔断器（`+0x0000`, `"S5BG"`）与 4 KB 持久环形诊断日志（`+0x0040`, `"S5LG"`）<br/>⚠️ 已从历史 `0x0F300000` 迁出（`0x0F300000` 为 `20_osdover` 英文指针表，严禁写入） |
| `0x07204000..0x07204FFF` | 4 KB | `03_program.bin`（Hook 引擎） | Low-VA 动态 Hook 蹦床池（128 × 32 B 槽，2× 节点上限，服务 `03_program.bin` / `05_postboot1.bin`） |
| `0x07205000..0x07266FFF` | 392 KB | `03_program.bin`（插件区 Arena 0） | `.S5P` 插件竞技场主段（与 Arena 1/2 合计 **1,012 KiB RWX**，按 32 B 对齐 Best-Fit 分配） |
| `0x879F7900..0x879FB8FF` | 16 KB | `07_postboot3.bin`（Hook 引擎） | High-VA 动态 Hook 蹦床池（32 B/槽，直接复用运行时 RWX 尾洞，**NAND 中 0 字节改动**） |

---

## 2. 第一层：防变砖固件底座（NAND 常驻）

- **输出文件**：`out/S5___V29_DEVKIT_BASE.bin`（90,238,464 B，容器 BCD 版本 `0x0300`，外层 CRC32 `0x2C9EABAA`）
- **最小侵入原则**：全部 48 个组件中 **47/48 与官方 V2.9 0 字节差异**（含 `loader1~3`、休眠/校准/`zboot` 及 `07_postboot3.bin`），仅改动 `[3]program`。

### 2.1 继承自 `safe-updater/` v2 的硬件防砖能力（100% 完整保留）
1. **机内 Safe-To-Flash 刷前硬门禁 v2（`0x068C7274 -> 0x070F8000`，5,144 B）**：机身执行常规菜单固件更新写入 NAND 前，自动校验 48 分区元数据、23 个硬锁分区（含外部 STM32 `[32] usbcharge` 与全部校准/持久库）、9 项运行期头魔数与全部 **47 个核心保护区（1,965,682 B）** 的 SHA-256，任意 1 bit 篡改即刻中止刷写（跳转 `0x068C7236`），确保 0 字节落盘；同时通过两级栈帧精确直通**通道 4 应急盲刷**（`LR=0x063CA895`）与**附件 UPD v2 更新**（`LR=0x068C749B`）。
2. **安全刷机策略补丁**：
   - `0x068C704E = 0xE023`：关闭 ECDSA 签名拦截，同时强制保留逐组件 SHA-256 完整性校验。
   - `0x0681E9A2 = 0xBF00`：服务模式更新按钮防变灰（恒亮可点）。
   - `0x06867D12 = 0xBF00`：放行自由升降级与同版重刷，同时保留 `MC801` 机型强校验。
3. **47/47 核心保护区 + 23/23 硬锁分区 0 字节改动**：覆盖早启动、RTOS 内核/IRQ/驱动、TID 254 与通道 4 盲刷、Phase C 校准保活、NAND/SD/FS、加解密与硬重启链路完整无损。

### 2.2 Stage-1 极简 SD 热加载引导器（`loader/s5_devkit_loader.c`，996 B）
1. **极简双触发点（100% 原厂透传）**：
   - 软键分发触发点 `0x064759C6`（`ldr_soft_key_boot`，透明转发原 `0x06643680`）。
   - 实体按键门控触发点 `0x06642F5C`（`ldr_phys_key_boot`，透明转发原 `0x066BFD22`）。
   - 无 SD 卡、未放置运行时或处于安全模式时，仅透传原厂函数，不改动任何业务路径。
2. **双卡槽自动探测与热插卡重试**：优先尝试 `A:\S5_DK.BIN`，不存在或校验失败自动回退 `B:\S5_DK.BIN`（严格遵循松下 FAT32 8.3 命名，规避 `0x06678908` 报 `0xA402`）；支持开机无卡进入系统后热插卡并按键重试加载。
3. **严格完整性校验与多核同步**：
   - 校验 32 B `S5DevKitHeader`（魔数 `"S5DK"`、ABI v3、`load_addr == 0x07100000`、载荷与 `.bss` 上界 `<= 1 MB`、Thumb 入口合法性）。
   - 使用 32B 对齐 4 KB DMA 弹跳缓冲读取（遵循实机读标志 `0x0001` 与 D-Cache 清洗/失效），校验全量载荷 IEEE 802.3 CRC32。
   - 清零 `.bss` 后执行 4 核 `ICIALLUIS` + `ICIALLU` + `BPIALL` + `DSB/ISB` 指令缓存同步。
4. **并发与防死循环保护**：
   - 原子自旋锁（`0x070FC100`）防止多核/重入并发加载。
   - `S5BootGuard`（`0x07202000`）：调用 Core 入口前将 `consecutive_fail++` 并落入持久 RAM，入口返回 `0` 后清零；若连续异常重启达 **2 次**，自动进入 `safe_mode = 1`（返回码 `S5_LOAD_ERR_SAFE_MODE = 5`）并彻底回退至 100% 原厂行为。

---

## 3. 第二层：Stage-2 核心运行时（SD 卡 `A:\S5_DK.BIN`）

- **加载地址**：`0x07100000`（`payload = 4,960 B`，`bss = 6,764 B`，总文件 `4,992 B`，最大单函数栈 `216 B`）
- **源码组成**：`core/core_main.c`、`sdk/src/s5_hook.c`、`sdk/src/s5_plugin_mgr.c`、`sdk/src/s5_sdk_core.c`

### 3.1 尾插双向链表动态链式 Hook 引擎（`sdk/include/s5_hook.h` / `sdk/src/s5_hook.c`）

1. **Hook 类型与容量**
   - `s5_hook_inline(func_addr, replacement, &out_id, &next_fn_slot)`：函数序言内联 Hook。
   - `s5_hook_bl(callsite_addr, replacement, &out_id, &next_fn_slot)`：32-bit Thumb-2 `BL` 调用点 Hook。
   - 静态容量上限：最多 `32` 个独立固件目标站点（`S5_HOOK_MAX_SITES`）、`64` 个链式 Hook 节点（`S5_HOOK_MAX_NODES`）、高低地址域各 `64` 个活跃蹦床槽位（32 B/槽）。
2. **尾插法链式顺序（严格匹配 `LIST.TXT` 行序）**
   - 首个插件挂载目标 `T` 时：
     - 内联 Hook 搬移 `4` 或 `6` 字节安全序言指令至蹦床槽位 Entry B（`slot + 8`）并追加绝对跳转回 `T + patch_len`，将 `*next_fn_slot` 设为可调用原函数跳板 `(slot + 8) | 1`。
     - `BL` Hook 解码原 `BL` 目标地址并写入 `*next_fn_slot`。
     - 目标处写入 4 字节 `B.W` / `BL`（若超出 ±16 MiB 跳转范围，则自动经同域蹦床 Entry A `slot + 0` 的 `ldr.w pc, [pc, #0]` 远跳中继）。
   - 后续插件挂载同一目标 `T` 时：**无需重改目标指令**，直接尾插新节点——将新尾节点的 `*next_fn_slot` 设为原厂入口，并带 `dmb sy` 内存屏障原子更新原尾节点的 `*next_fn_slot = new_replacement`。
   - 最终执行流恒为：`固件目标 T -> Mod 1 -> Mod 2 -> ... -> Mod N -> 原厂函数`。
3. **动态摘除与原子恢复**
   - `s5_hook_remove(id)`：支持 O(1) 摘除链头（重定向目标/中继到新链头）、链中或链尾（将前驱指向后继或原厂）；当站点链清空时，原位逐半字写回原厂指令、执行 4 核 `ICIALLUIS` 并释放蹦床槽位。
   - `s5_hook_remove_all()` / `core_shutdown()`：一键清空全部 Hook 并 100% 恢复原厂代码字节。
4. **安全错误码与防护机制**

| 错误码 | 值 | 含义 |
|---|---|---|
| `S5_HOOK_OK` | `0` | 安装或移除成功 |
| `S5_HOOK_ERR_INVAL` | `-1` | 空指针、奇数调用点或非法 Hook ID |
| `S5_HOOK_ERR_PROTECTED` | `-2` | 命中 **49 区间硬件红线防火墙**（47 个 Safe-Updater v2 核心保护区 + `0x070F8000` 门禁 + `0x070FA000` 引导器） |
| `S5_HOOK_ERR_NOT_BL` | `-3` | `s5_hook_bl` 目标处不是 32-bit Thumb-2 `BL` 指令 |
| `S5_HOOK_ERR_RANGE` | `-4` | 超出 ±16 MiB 跳转范围且同域蹦床不可达 |
| `S5_HOOK_ERR_UNSAFE_PROLOGUE` | `-5` | 序言包含 PC 相对/分支/`IT`/`POP {PC}`/`TBB`/`TBH` 等不可重定位指令 |
| `S5_HOOK_ERR_FULL` | `-6` | 站点表、节点表或蹦床池耗尽 |
| `S5_HOOK_ERR_CONFLICT` | `-7` | 同地址 `BL` 与 `Inline` 混用，或与其他已 Hook 区间存在局部字节重叠 |

### 3.2 严格显式 `LIST.TXT` 可重定位插件管理器（`sdk/include/s5_plugin_abi.h` / `sdk/src/s5_plugin_mgr.c`）

1. **显式白名单加载规则**
   - 仅读取 `A:\MODS\LIST.TXT`（不存在时回退 `B:\MODS\LIST.TXT`）。
   - **严禁目录扫描**：无 `LIST.TXT` 时加载 `0` 个插件；磁盘上任何未写入 `LIST.TXT` 的 `.s5p` 文件**绝对不会加载或执行**。
   - 解析特性：自动跳过 UTF-8 BOM（`EF BB BF`）、兼容 `\r\n` 与 `\n`、忽略空行与 `#` 注释行、裁剪首尾空格/制表符、拦截 `/ \ : ..` 路径穿越、大小写无关去重，单次最多管理 `16` 个插件。
2. **`"S5P1"` 可重定位二进制格式**
   - 文件布局：`[S5PluginHeader (32 B)] [payload (4B 对齐)] [relocs (reloc_count * 4 B)]`。
   - 校验与装载流程：
     1. 检查魔数 `"S5P1"`（`0x31503553`）、`abi_major == 1`、4B 对齐、`entry_off` Thumb 有效位及 `reloc_count <= 1024`。
     2. 在 3 段式插件竞技场（Arena 0 `0x07205000` 392K / Arena 1 `0x07140000` 512K / Arena 2 `0x070DD000` 108K，合计 1,012 KiB）中按 Best-Fit + 32B 对齐分配内存并检查峰值空间（防 OOM）。
     3. 对 `[payload || relocs]` 计算 IEEE CRC32，校验不通过立即中止（`S5_PLG_ERR_CRC = 3`）。
     4. 逐项检查偏移 4B 对齐与边界并执行 `*(uint32_t *)(load_base + r_off) += load_base`（`R_ARM_ABS32` 重定位）。
     5. 清零 `.bss`（同时擦除临时重定位表），执行 4 核 `ICIALLUIS` 缓存同步。
     6. 按 `LIST.TXT` 行序调用 `s5_plugin_init(&g_core_api)`。
3. **故障隔离与运行台账（`g_plugin_ledger`）**
   - 每个列表项独立记录文件名、加载基址、大小、CRC32、初始化返回值及状态码（`OK=0 / OPEN=1 / HDR=2 / CRC=3 / OOM=4 / RELOC=5 / INIT=6`）。
   - 单个插件失败仅累加 `failed_count` 并跳过，不影响后续插件正常加载。
   - 提供 `trace_buf[64]` 与 `s5_plugin_trace_push` / `s5_plugin_trace_clear`，用于记录启动顺序与运行时链式调用轨迹。

### 3.3 插件标准接口表 `S5CoreApi` 与底层 SDK（`sdk/src/s5_sdk_core.c`）

插件不直接链接任何原厂地址，全部通过 Core 传入的 `const S5CoreApi *api` 访问系统能力：

| 类别 | API 函数 | 功能定义 |
|---|---|---|
| **链式 Hook** | `hook_bl` / `hook_inline` / `hook_remove` / `hook_active_count` | 动态链式挂接、按 ID 摘除、查询活跃节点数 |
| **Cache 与 RTOS** | `dcache_clean` / `dcache_clean_inv` / `icache_sync_smp` / `yield_ms` | ARMv7 32B 缓存行清洗/失效、4 核 I-Cache 同步、RTOS 毫秒级休眠（`dly_tsk`） |
| **安全文件系统** | `file_read_all` / `file_write_all` | 强制使用实机合法读标志 `0x0001`，写入前自动 `FS_SEEK(fd, 0, 1)`，内置 32B 对齐 DMA 弹跳缓冲与 Cache 维护，避免 `0xA403` 与 DMA 脏数据；**所有路径段必须遵循 FAT32 严格 8.3 文件名规范（主名 `<= 8`、扩展名 `<= 3` ASCII，规避 `0x06678908` 返回 `0xA402`）** |
| **零 FPU 图形与 UI** | `gfx_rect_rgba8` / `fw_egl_query_surface` / `fw_commit_ui` | 纯整数 IEEE-754 归一化色值换算（零 VFP/NEON 指令）驱动 OpenVG 矩形叠加、查询 EGL 画布尺寸、提交 UI 刷新 |
| **日志与追踪** | `log_str` / `trace_push` | 写入 `0x07202040` 4 KB 诊断环形日志（`S5LG`），以及确定性顺序追踪字符写入 |

此外，Core 运行时启动时执行两项内置动作：
- **安全自检**：在 `g_core_state` 中验证 `0x06832924`（`cbz` -> `-5`）、`0x063C8BE2`（Ch4 -> `-2`）、`0x070F8000`（Safe Gate -> `-2`）均被正确拦截。
- **就绪日志**：向持久环形日志写入 `[core_v3+ui] ready\n`，并向 SD 卡写入 `A:\S5_DK.LOG`（`S5_CORE_V3_UI_OK\n`）。

---

## 4. 第三层：内置正式插件（`plugins/` -> `out/mods/*.s5p`）

| 插件文件 | 编译特性 / 重定位 | 默认 `LIST.TXT` | 已实现钩子与功能 |
|---|---|---|---|
| `lut17.s5p` | NEON Opt-in (`softfp`) / `R_ARM_ABS32` | **默认启用（第 1 位）** | 1. BL Hook `0x066AE7C4`（Live View 格调门控）：全格调解锁取景 LUT；<br>2. BL Hook `0x0677A6E6` / `0x06890D38`（CDU 硬件 JPEG 编码器 Site A/B）：17³ Direct-YCbCr 高精度直出 LUT + 2×2 Bayer 防断层 + 3 核 SMP/NEON 加速 + 胶片时间水印（直读 RTC `0x08AA047A`） |
| `v_patch.s5p` | Zero-FPU / `R_ARM_ABS32` | **默认启用（第 2 位）** | 7 处全在 `03_program` 的安全 Hook（`0x06826102` / `0x067E6DA4` / `0x0646287E` / `0x06693104` / `0x065AF25C` / `0x065A6742` / `0x0656DDAA`）：解除录制时长、5.4K 片门全开 (PAL) / 5.9K 16:9 / 400M ALL-I (NTSC) / 4K-A / C4K60 与高码率控制 |
| `neontst.s5p` | NEON Opt-in (`softfp`) / `R_ARM_ABS32` | 默认注释（可选） | Cortex-A7 NEON/VFPv4-D32 15 项硬件自检套件（写入 `A:\NEON.LOG`），取消 `LIST.TXT` 注释即可在面板运行 |

---

## 5. 固件符号真源与工程化构建验证能力（`registry/` & `tools/`）

### 5.1 单一真源符号注册表（`registry/s5_v29.json` + `tools/sdkgen.py`）
- 维护 **60 个已核验原厂 Thumb-2 函数符号**（文件系统 7 个、EGL/OpenVG/DMP/UI 34 个、OSD 3 个、输入/按键 6 个、ISP/RTOS/音频/休眠/加密 10 个）、**8 个关键 RAM 状态变量**（Photo Style、LUT 槽位与指针表、LCD/HDMI 开关、驱动拨盘 ADC、28 槽提示音表与对焦提示音长度）以及 **17 个目标 Hook 字节指纹**（完整扩展符号见 [docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md](docs/S5_HARDWARE_AND_FIRMWARE_ARCH.md)）。
- 自动生成：`s5_fw_api.h`、`s5_redlines.h`（49 区间防火墙）、`s5_fw_syms.S`（带 `STT_FUNC` 类型声明，防止 GNU `ld` 错误生成 ARM 模式 `BLX`）、三套链接脚本（`s5_loader.ld` / `s5_mod.ld` / `s5_plugin.ld`）以及 `s5_ida9_sync.py`（IDA Pro 9.3 符号与原型同步脚本）。

### 5.2 强制 5 门禁构建与自动化验证管线（`tools/build_devkit.py`）
每次执行构建（全量 / `--mod-only` / `--verify-only`）均强制串联以下 5 道门禁：
1. **Gate 1（基线解包与真源指纹核验）**：解包 `S5___V29_SAFE_UPDATER.bin`，校验内存零重叠、`0x070F8000` 门禁 SHA-256 完好，以及全部 23 个函数符号与 7 个 Hook 指纹。
2. **Gate 2（Host 原生单元测试，`tests/host_mock_test.c`）**：验证 19/19 Thumb-16/32 PC 相对分类器、3 节点真实函数链（`ABC* -> AC* -> C* -> 空` 链头/链中/链尾移除）、`-7` 冲突检测与 `-2` 16 区间防火墙。
3. **Gate 3（ARMv7 Cortex-A7 编译与二进制安全审计）**：编译 Core、全部 `.S5P` 插件及 Loader，逐一强制通过 **FAT32 严格 8.3 文件名门禁（`len(stem) <= 8` ASCII）**、**零 FPU/NEON 指令**、**零立即数 ARM-`BLX`**、**单函数静态栈 `<= 1024 B`（零动态栈）** 以及 **ELF 重定位白名单（仅允许 PC 相对与 `R_ARM_ABS32`/`R_ARM_TARGET1`）** 审计，并保证载荷严格填充至 `__s5_bss_start`（0 字节 `.bss` 漂移）。
4. **Gate 4（AES-5 打包与 `lumix-s5-safe-updater v2 --strict` 硬拦截）**：通过零依赖 5 轮 AES-128-CBC 重打包 `S5___V29_DEVKIT_BASE.bin.tmp`，经 `--strict` 全通过（`FAIL=0, WARN=0`）后才原子发布为最终固件。
5. **Gate 5（真实 QEMU 11.1.0 Cortex-A7 端到端验证，`tools/verify_qemu.py`）**：直接从最终发布固件反向解密出 `03_program.bin` 与原厂 `07_postboot3.bin`，开启 ARMv7 1:1 MMU，并在 `fs_open` 桩中**严格复现松下 FAT32 `0x06678908` 8.3 文件名校验（超长即返 `0xA402`）**，实跑全部完整场景：
   - Test 1：无 SD 卡 -> 100% 原厂透传，0 Hook 安装
   - Test 2：损坏 `A:\S5_DK.BIN` -> CRC32 拒绝（`err=3`）并自动回退 `B:\`
   - Test 3：开机无卡后热插卡 -> 实体按键（`0x06642F5C`）触发自动加载
   - Test 4：`0x07202000` 连续失败 2 次 -> 自动触发 `safe_mode=1` 熔断
   - Test 5A / 5B：无 `LIST.TXT` 时 3 个 `.s5p` 均不加载；有 `LIST.TXT`（含 BOM/注释/重复/路径穿越）时仅加载显式项 `[lut17.s5p, v_patch.s5p]`，未列出的 `neontst.s5p` 绝不运行
   - Test 6：正向加载 `[lut17.s5p, v_patch.s5p]`、核验 10 处业务 Hook 全激活 + `core_shutdown()` 逐字节原子恢复原厂
   - Test 7：翻转 `LIST.TXT` 为 `[v_patch.s5p, lut17.s5p]` -> 无需重编译，台账加载顺序同步翻转
   - Test 8：篡改 `lut17.s5p` 1 bit -> 记录 `CRC err=3` 并跳过，`v_patch.s5p` 正常加载运行
   - Test 9：实跑机内 Safe-To-Flash v2 门禁（`0x068C7274 -> 0x070F8000`）-> 合法固件放行 `0x068C7278`，篡改通道 4 区 1 bit 立即中止 `0x068C7236`
   - Test 10–14：默认 `LIST.TXT` 全屏 OpenVG `960×640` 渲染与弹窗、`05_postboot1` 动态改名与自愈、统一 A/B KV 断电回滚与策略 A 自动清理、休眠/唤醒 EGL 上下文重建、真实 `1024×768` + `neontst.s5p` 15/15 NEON 实测、以及 `0x0644F9BE` (`dram_sleep`) 免拔电池开关机热重载

---

## 6. SD 卡部署清单与构建命令速查

### SD 卡目录结构（卡槽 1 `A:\` 或卡槽 2 `B:\`，⚠️ 全路径必须遵守 FAT32 严格 8.3 规范）

> **松下 FAT32 硬限制**：实机 `0x067DC0D4 -> 0x067DBF38 -> 0x06678908` 在 FAT32 SD 卡（含所有 `<= 32 GB` SDHC 卡）上严格禁止 VFAT 长文件名：`base_len > 8`（`0x0667891C: cmp r4, #8`）或 `ext_len > 3`（`0x06678922: cmp r3, #4`）一律返回 **`0xA402`**。所有部署与运行时文件必须为严格 8.3 ASCII 名称。

```text
SD 卡根目录
├── S5_DK.BIN              # 来自 out/S5_DK.BIN（Stage-2 核心运行时）
├── S5_UD_A.BIN            # 自动生成的统一 KV A/B 持久数据槽 A
├── S5_UD_B.BIN            # 自动生成的统一 KV A/B 持久数据槽 B
├── S5_DK.LOG              # 自动生成的启动自检日志
└── MODS\
    ├── LIST.TXT           # 来自 out/mods/LIST.TXT（默认启用 lut17.s5p 与 v_patch.s5p）
    ├── lut17.s5p          # [默认启用] 17³ 直出 JPEG LUT + 实时监看同步 + 时间水印
    ├── v_patch.s5p        # [默认启用] 视频不限时 + 5.4K/5.9K/ALL-I/码率解锁
    └── neontst.s5p        # [可选] NEON/VFPv4 硬件自检（默认注释）
```

### 常用命令
```bash
# 1. 首次从官方原厂 S5___V29.bin 一键构建（Safe-Updater v2 基线 + 底座固件 + Core + 全部 .S5P 插件 + 5 门禁验证）
python tools/build_devkit.py --official <path/to/S5___V29.bin>

# 2. 全量构建（底座固件 + Core + 全部 .S5P 插件 + 5 门禁 11 场景验证）
python tools/build_devkit.py

# 3. 日常插件/Core 快速迭代（不重打 90MB NAND 固件，仍跑全量验证）
python tools/build_devkit.py --mod-only

# 4. 仅复核现有产物（Safe-Updater --strict + 11 场景 QEMU）
python tools/build_devkit.py --verify-only
```
