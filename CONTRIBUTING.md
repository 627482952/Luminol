# 为 Luminol (`lumix-s5-devkit`) 贡献代码指南

欢迎并感谢你为 **Luminol（Panasonic LUMIX DC-S5 / DC-S5D V2.90 扩展固件与热插拔插件套件）** 贡献力量！  
由于本项目直接运行在真机裸机 ARMv7 RTOS 与硬件外设之上，每一处改动都关系到机身稳定性、存储安全与实拍体验。**在准备代码和提交 Pull Request（PR）前，请花几分钟阅读本指南。**

> 首次接触项目源码的开发者，建议先阅读 [`AGENTS.md`](AGENTS.md)（架构总览与文档路由），再按需查阅对应的单一权威文档。

---

## 一、硬件与固件安全准则

安全是本项目的第一优先级。以下规则均来自实机与反汇编验证（详参 [`docs/DEVKIT_ENGINEERING_GUIDE.md`](docs/DEVKIT_ENGINEERING_GUIDE.md)），开发时请务必留意：

1. **守住保护区与刷机红线**：
   - 请勿 Hook 或写入 **49 个运行时保护区间**（含 47 个固件核心保护区、Safe-Updater v2.1 门禁与 Stage-1 引导器）。
   - 请勿写入 **`0x0F000000..0x0F9FFFFF`**（该区域为 `20_osdover` 原厂字库与英文字符串表，写入会破坏机内显示）。
   - **切勿**在任何代码、脚本或文档中引导创建名为 **`MC801e.upd`** 的文件——该文件名会触发工厂模式并跳过校准保护，可能导致永久擦除机身唯一的 `eep_adj` 出厂校准数据。
2. **保持 FAT32 8.3 短文件名兼容**：
   - 松下原生 FAT32 解析器（`0x06678908`）不支持 VFAT 长文件名，在 `<= 32 GB` 的 FAT32 SDHC 卡上，任何超长目录名或文件名都会返回错误码 `0xA402`。
   - 所有 `plugins/<stem>.c`、生成的 `.s5p` 以及代码访问的 SD 卡目录/文件名，请统一使用纯 ASCII `[A-Za-z0-9_-]`，主名 `1..8` 字符、扩展名 `0..3` 字符（避免中文、空格或 `.cube` 这类 4 字符后缀）。
3. **遵循安全文件 I/O 与热路径约定**：
   - 只读打开 SD 卡文件请传入 `mode = 0x0001`（避免使用会报 `0xA403` 的 `0x0401`）；插件请优先调用 `api->file_read_all` / `api->file_write_all`。
   - 请勿在渲染（`eglSwapBuffers`）、拍照编码（CDU）、中断或关机（`dram_sleep`）热路径中执行阻塞 SD 卡写盘，以免引发文件系统死锁或卡死。
4. **新固件地址需有验证依据，高风险功能做好分级**：
   - 引入新的固件函数地址或 RAM 偏移时，请在 PR 中补充反汇编依据或实机/QEMU 验证日志，避免盲写未经核验的地址。
   - 尚未完成实机联调的高风险插件，请参照 `lidareye` 的做法明确标注 `[不稳定测试版]`，并在默认 `LIST.TXT` 中保持注释关闭状态。

---

## 二、代码规范与 PR 提交原则

### 1. 非必要不改动 SDK / Core / Loader / Safe-Updater 层
Luminol 采用**三层解耦架构（底座一次刷写、Core 稳定收敛、业务功能尽量下沉到 `.s5p` 插件）**：
- **优先在 `plugins/` 层实现**：凡是能够通过现有 `S5CoreApi`（Hook、UI/HUD、KV、动态堆、文件 I/O）完成的功能，请尽量不要改动 `sdk/`、`core/`、`loader/`、`safe-updater/` 与 `registry/`。
- **避免将单个插件的私有需求带入全局 SDK**：请不要为了某个插件的局部效果去修改全局字号、弹窗尺寸、配色或通用按键映射，以免影响其他插件的排版与交互一致性。
- **确实需要调整 SDK / Core / 注册表时**：
  1. 建议先开 Issue 讨论方案，对齐必要性与接口设计；
  2. 将底层改动拆分为独立、极简的 PR，不要与业务插件代码混在一起；
  3. 保持 **ABI 向前兼容**：`S5CoreApi` 仅在结构体**尾部追加**新成员，调用前核查 `api->struct_size`，避免破坏已有常量、函数签名或既有行为；
  4. 请勿手动编辑 `sdk/include/generated/*`：如需新增固件符号或调整内存区间，请修改 [`registry/s5_v29.json`](registry/s5_v29.json) 后运行 `python3 tools/sdkgen.py` 重新生成；
  5. `loader/` 与 `safe-updater/` 直接关系机身刷机与救砖安全，非核心安全修复请勿触碰；如确需改动，须附完整反汇编证据、Safe-Updater `--strict` 与 L3 `pvc03v` 全启动链验证。

### 2. 保持 PR 单一职责与干净基线
- **一个 PR 聚焦一件事**：修复 Bug、新增插件、底层重构或文档修订建议拆开提交，避免把多项不相关的改动打包在同一个大型 PR 中，方便评审与回滚。
- **基于最新 `main` 开发**：提交前请先同步或 `rebase` 最新 `main` 分支（留意近期合入的动态堆与生命周期机制），并避免引入无关的格式化改动。

### 3. 不上传非必须的资源文件与二进制资产
为了保持仓库轻量、Diff 清晰并规避版权与隐私风险，代码库仅保留**源码、跨平台转换/构建工具与最小测试逻辑**，请勿提交以下文件：
- **示例或个性化媒体资源**：LUT 文件（`.cube` / `.vlt` / `.S5L`）、提示音音频（`.wav` / `.pcm`）、菜单壁纸（`.S5B` / `.png` / `.jpg`）等；这类资源建议通过仓库工具（如 `tools/bake_s5l.py`、`tools/make_bg.py`）由用户本地生成，或在 Release / 社区讨论区分享。
- **官方专有文件与个人隐私数据**：松下官方固件包（`*.bin` / `*.upd`）、机身 EEPROM 备份、实机运行日志（`*.LOG`）、实拍照片，或含个人路径/设备序列号的文件。
- **编译与临时产物**：`build/`、`out/`、`*.s5p`、`*.o`、`*.elf`、`*.su`、`sdk/include/generated/*` 等。
- **平台绑定杂项脚本**：尽量避免提交仅限单一系统的中文批处理脚本（如 `转换LUT.bat`）；跨平台辅助脚本请统一使用 Python 3 编写并置于 `tools/`。

> 如果自动化测试需要样本数据，建议在测试脚本中以代码程序化生成最小测试向量，避免提交大体积静态文件。

### 4. 不上传重复文件、重复文档与孤立文档
本仓库采用 **SSOT（单一权威源）文档体系**，并通过 `tools/check_docs.py` 自动检查断链与内容漂移：
- **避免新建与现有文档重叠的副本**：例如刷机与热更新统一维护在 [`docs/NEW_CAMERA_DEPLOY_GUIDE.md`](docs/NEW_CAMERA_DEPLOY_GUIDE.md)，插件开发在 [`docs/PLUGIN_LIFECYCLE_GUIDE.md`](docs/PLUGIN_LIFECYCLE_GUIDE.md)，工程规范在 [`docs/DEVKIT_ENGINEERING_GUIDE.md`](docs/DEVKIT_ENGINEERING_GUIDE.md)，测试流程在 [`docs/TESTING_AND_QEMU_GUIDE.md`](docs/TESTING_AND_QEMU_GUIDE.md)。请直接修订对应的权威文档，不必另起 `*_ZH.md`、`读我.txt` 等重复文件。
- **变更说明放在 PR 描述中**：与上游的差异对比、阶段性改造说明建议写在 PR Description 或 Commit Message 中，无需作为永久文档入库。
- **同步文档索引**：若确实需要新增 `docs/*.md`，请同步在 [`README.md`](README.md) 与 [`AGENTS.md`](AGENTS.md) 中登记入口，并确保 `python3 tools/check_docs.py` 通过。

### 5. 裸机 C 代码基本约定
- **编译零告警**：所有 C 代码需在 `-Wall -Wextra -Werror` 下无告警通过。
- **默认 Zero-FPU（按需 Opt-in NEON）**：普通代码请使用整数或定点数，避免隐式引入 `float`/`double`；重算力图像/DSP 插件可在源文件前 `1,024 B` 内添加 `/* S5_ALLOW_NEON */` 启用 `-mfloat-abi=softfp`（请勿使用 `hard`）。
- **严格对齐与零外部符号**：编译强制 `-mno-unaligned-access`，二进制解析请逐字节小端拼装；插件不链接 libc 或裸固件符号，通用功能请调用 `S5CoreApi` 或编写轻量 `static` 辅助函数。
- **持久化 `next_fn_slot`**：传给 `hook_bl` / `hook_inline` 的 `&s_next` 需为 `static` 全局变量地址，避免传入栈局部变量；同时优先挂接调用点 `hook_bl`，减少对全局函数的副作用。

---

## 三、UI 美观度与易用性要求

Luminol 面向真实的相机日常使用场景，**项目对界面的美观度、克制感与操作易用性有一定要求**。我们希望每一位涉及前端展示的贡献者都能在意 UI 设计细节：

1. **尊重整体视觉统一与原生美学**：
   - 请遵循 Luminol 现有的纯黑高对比风格、字号层级、配色克制与留白比例，优先使用框架提供的声明式 UI 组件（一/二级纵向条、开关/数值/枚举控件、模态弹窗、Toast），让不同插件在同一面板内保持一致的原生观感。
   - 避免使用突兀的超大字号、杂乱高饱和色块或堆砌过多装饰元素，更不要为单个界面修改全局字号与弹窗基线。
2. **注意视口边界与排版可读性**：
   - 相机后屏实际可见区为 **`960×640`**（不同于 `1024×768` 的显存对齐尺寸），所有菜单、弹窗与 HUD 元素请严格约束在可见区内。
   - 注意左右留白、图文对齐与文案长度控制（弹窗正文单行建议 `<= 22` 个全角字符），避免文字截断失真、元素重叠或大面积遮挡取景构图。
3. **打造符合相机直觉的交互体验**：
   - 交互逻辑请贴合机身按键与前后拨盘的既有习惯（方向键/摇杆导航、前后拨盘微调、`SET` 确认、`Q.MENU`/`BACK` 返回），确保焦点流转清晰、按键不穿透到底层原厂菜单。
   - 尽量精简菜单层级与操作步骤；涉及重置或高风险开关的操作请提供清晰的二次确认弹窗，并搭配简洁的 Toast 反馈让用户明确操作结果。
4. **界面改动请附带预览截图**：
   - 凡涉及菜单结构、HUD 悬浮条或弹窗样式的 PR，建议在 PR 描述中附上 QEMU 渲染截图、DevLink 截屏（`s5_dev.py screen`）或真机实拍对比图，便于大家直观评估视觉与交互体验。

---

## 四、内存管理、缓存对齐与防泄漏检查

基于 Luminol 的三层内存体系（`1,012 KiB` 3 段可合并插件竞技场 + `16 MiB` Core 托管动态 DRAM 堆 + `<= 1,024 B` 栈预算），编写与评审代码时请重点把关以下几点：

### 1. 分层内存放置：小态进 `.bss`，大缓冲走 `api->heap_alloc`
- **栈空间（Tier 2）**：单函数静态栈帧需控制在 **`<= 1,024 B`** 以内，避免使用 VLA（变长数组）和大栈局部数组（Gate 3 会自动检查 `.su` 栈报告）。
- **静态 `.bss`（Tier 0）**：适合存放控制状态与 `< 16 KiB` 的小型缓冲；单个 `.s5p` 插件建议将总 `.bss` 控制在 `<= 64 KiB`（超出时构建会给出优化提示），把宝贵的 `1,012 KiB` 插件竞技场留给多插件共存。
- **大缓冲区（Tier 1）**：`>= 16 KiB` 的数据缓冲（如 LUT 表、音频 PCM、壁纸/图像帧缓冲、大日志缓存等），请统一使用 `api->heap_alloc(size, align)` 按需申请，并在不再使用时通过 `api->heap_free(ptr)` 释放（调用前检查 `api->struct_size`）。
- **避免绕过托管堆**：请勿在插件中硬编码 `07_postboot3` 尾洞地址（如写死 `0x079FC000`），也不要直接裸调官方分配器 `0x067E2E80`（会绕过 Core 的 Bank-0 校验、热重启防泄漏守卫与自动回收机制）。

### 2. 缓存行对齐与多核一致性
- **DMA 缓冲 64B 对齐**：参与 SDMMC、音频或外设 DMA 的静态缓冲请标注 `__attribute__((aligned(64)))`（匹配 Cortex-A7 L1 D-Cache 行宽），避免 `dcache_clean_inv` 误伤相邻变量。
- **GPU / 音频特殊对齐**：传给 DMP OpenVG `vgCreateImageStandardDataDMP` 的图像纹理及特定音频 DMA 缓冲需保证 **`128 B` 对齐**（`aligned(128)` 或 `heap_alloc(size, 128u)`）。
- **Cache 同步与地址域**：向共享 RAM、YUV 帧缓冲、音频 DMA 缓冲写入后请调用 `api->dcache_clean(addr, len)`；修改可执行代码后请同步 4 核 I-Cache（`api->icache_sync_smp`）；访问物理地址 `>= 0x40000000`（Bank 1）需走 `+0x80000000`（Uncached High-VA）并配合 `dsb sy`。

### 3. 生命周期善后与泄漏自查
凡是申请了动态堆内存、创建了 RTOS 工作线程、修改了固件指针表（如 ISP LUT 槽、音效表、原地 RAM 补丁）或维护了全局硬件状态的插件，请在 `s5_plugin_init()` 中注册 **`api->register_deinit(on_deinit)`**。

`on_deinit()` 推荐按如下顺序完成拆卸（注意 `dram_sleep` 关机路径中文件系统已卸载，请勿在 `on_deinit()` 内执行阻塞 SD 卡 I/O）：
1. **停标与排空**：置停止标志，等待在途回调（如 CDU 编码、渲染帧）结束，优雅退出所有自建 SMP/uITRON 工作线程至 `DORMANT`（并配超时兜底）；
2. **还原现场**：恢复被修改的固件指针表与原地内存补丁，必要时主动摘除 Hook；
3. **释放内存并置空指针**：对动态申请的缓冲逐一调用 `api->heap_free(ptr)` 并将静态指针置为 `NULL`，防止悬空指针（UAF）或重复释放（Double-Free）。

**提交前的防泄漏自检项**：
- [ ] **初始化失败回滚**：`s5_plugin_init()` 中途返回非 0 时，不会遗留后台线程、未还原的原地补丁或泄漏堆块。
- [ ] **多轮热加载/卸载验证**：连续执行「热加载 → 使用功能 → 热卸载」（DevLink 或 QEMU）多轮后，经 `api->heap_get_stats()` 确认 `used_bytes` 与 `alloc_count` 归零，插件 Arena 无残留空洞。
- [ ] **休眠唤醒与关机热启**：休眠重建 EGL 上下文后无旧 GPU 句柄失效崩溃；拨电源开关关机再开机（`dram_sleep`）后能干净完成自清理。
- [ ] **并发与重入安全**：共享状态、日志缓冲与 Hook 链访问具备原子操作或自旋锁保护，无数据竞争或死锁风险。

---

## 五、自测与自动化校验流程

Luminol 内置 **L0–L3 四层验证体系**与 **5 道构建门禁**（详参 [`docs/TESTING_AND_QEMU_GUIDE.md`](docs/TESTING_AND_QEMU_GUIDE.md)）。提交 PR 前请在本地跑通以下命令：

```bash
# 1. L0 极速预检（工具链、MOD_CODE 256 KiB 余量、8.3 命名、文档完整性）
python3 tools/doctor.py

# 2. 文档断链、孤立文档与事实防漂移检查
python3 tools/check_docs.py

# 3. 若修改了 registry/s5_v29.json，先重新生成 SDK 头文件
python3 tools/sdkgen.py

# 4. 日常插件/Core 构建 + 静态审计 + L1 Host 单测 + L2/L3 全量 QEMU 回归
python3 tools/build_devkit.py --mod-only --all-tests

# 5. 若改动涉及底座 / Loader / Safe-Updater，请额外通过完整底座构建与 --strict 校验
python3 tools/build_devkit.py --official <path/to/S5___V29.bin> --all-tests
node safe-updater/tools/verify_s5_v29_flash_safety.mjs out/S5___V29_DEVKIT_BASE.bin --strict
```

### 补充测试与真机边界说明
- **新增插件**：建议配套在 `tools/` 中增加 L2 QEMU 回归脚本（覆盖加载、核心功能、边界异常、热卸载与零泄漏验证），并接入 `tools/run_qemu_suite.py`。
- **修复 Bug**：建议补充能复现原问题的 Host 单测（`tests/host_mock_test.c`）或 QEMU 断言；涉及硬件/固件契约的测试桩请对照原厂反汇编逻辑建模，避免“自写 Mock 验证自写代码”的循环自证。
- **如实标注真机验证范围**：QEMU 无法完全替代真实 Sensor/ISP、实卡 FAT32/exFAT 时序与电源休眠硬件表现，请在 PR 描述中清楚写明哪些已过 QEMU、哪些已完成真机实测（附卡格式与固件版本）。

---

## 六、PR 标题风格与提交前清单

### 1. Commit 与 PR 标题建议
推荐使用 Conventional Commits 风格，清晰标明作用域：
- `feat(lut17): ...` / `fix(v_patch): ...` / `refactor(sdk): ...` / `test(qemu): ...` / `docs(deploy): ...`

### 2. 提交前自检清单（请复制到 PR 描述中）
- [ ] **硬件安全与 8.3 兼容**：全部路径与文件名符合 FAT32 8.3；未触碰 49 保护区与 `0x0F000000`；热路径无阻塞 SD 写盘；未引导创建 `MC801e.upd`。
- [ ] **代码与分层边界**：PR 职责单一；非必要未改动 `sdk/` / `core/` / `loader/` / `safe-updater/`；如确需改动已先说明原因、拆分独立 PR 并保持 ABI 向前兼容。
- [ ] **仓库与文档卫生**：未提交非必须资源文件（LUT、音频、壁纸、日志、固件、构建产物）；未提交重复或孤立文档，且 `tools/check_docs.py` 通过。
- [ ] **UI 美观度与易用性**（如涉及界面）：符合整体视觉风格与 `960×640` 视口规范，按键交互顺手无穿透，并已附上截图或实拍对比。
- [ ] **内存管理与防泄漏**：单函数栈 `<= 1,024 B`；`>= 16 KiB` 缓冲已走 `api->heap_alloc/free`；DMA 缓冲满足 `64 B`（纹理 `128 B`）对齐；已实现 `register_deinit` 且多轮热卸载无泄漏。
- [ ] **自测结果**：
  - `python3 tools/doctor.py`：PASS / 备注
  - `python3 tools/build_devkit.py --mod-only --all-tests`：PASS / 备注
  - 真机实测（如有）：机型、SD 卡格式（FAT32 `<= 32 GB` / exFAT）、验证场景（若尚未真机测试请如实说明）
