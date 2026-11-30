# 测试工作流与双层 QEMU 仿真指南（L0 ～ L3）

> **定位**：`lumix-s5-devkit` 全链路自动化验证、双层 QEMU 仿真（L2 快速 HLE + L3 `pvc03v` 全启动链硬件模型）与失败取证排障的统一参考手册。  
> **配套文档体系**：  
> - **新手入门与构建流水线**：[PLUGIN_LIFECYCLE_GUIDE.md](PLUGIN_LIFECYCLE_GUIDE.md)  
> - **全新 DC-S5 新机部署与应急救砖**：[NEW_CAMERA_DEPLOY_GUIDE.md](NEW_CAMERA_DEPLOY_GUIDE.md)  
> - **核心工程与专项实战**：[DEVKIT_ENGINEERING_GUIDE.md](DEVKIT_ENGINEERING_GUIDE.md)  
> - **硬件特性与原生固件架构**：[S5_HARDWARE_AND_FIRMWARE_ARCH.md](S5_HARDWARE_AND_FIRMWARE_ARCH.md)  
> - **`pvc03v` 硬件模型构建与交互手册**：[qemu/README.md](../qemu/README.md)  
> - **安全刷机规范**：[safe-updater/docs/SPEC.md](../safe-updater/docs/SPEC.md)

---

## 一、四层测试金字塔

本仓库采用 **4 层互补验证体系**，把秒级静态预检、Host 逻辑回归、快速 Cortex-A7 HLE 仿真与完整硬件级冷启动仿真串联为同一套原生工作流：

```mermaid
flowchart TB
    L0["L0 极速预检 (< 1s)<br/>tools/doctor.py + tools/check_docs.py<br/>工具链 / QEMU 能力 / TTC 字体风险 / MOD_CODE 余量 / 8.3 / 文档防漂移"]
    L1["L1 Host 原生单测 (< 1s)<br/>tests/host_mock_test.c (Gate 2)<br/>19/19 链式 Hook / UI / KV A-B 逻辑回归"]
    L2["L2 快速 Cortex-A7 HLE (~45s)<br/>-M none -cpu cortex-a7<br/>core (14 场景) + neon (15 项) + vpatch (6 项) + lut17 (5 项) + sfx (5 项)"]
    L3["L3 全启动链硬件级仿真 (~15s cached)<br/>-M pvc03v -smp 4<br/>loader1->loader2->loader3->program->287 RTOS 任务<br/>+ DMP 960x640 原厂 GUI + 活体 DRAM 锚点 + NAND PROGRAM=0"]
    L0 --> L1 --> L2 --> L3
```

---

## 二、按场景选择最丝滑的命令（一页速查）

| 你正在做什么 | 推荐命令 | 预计耗时 |
| :--- | :--- | :---: |
| **首次配置环境 / 排查环境异常** | `python3 tools/doctor.py` | `< 1s` |
| **查看全部套件与当前 QEMU 层级支持** | `python3 tools/run_qemu_suite.py --list` | `< 1s` |
| **日常迭代单个 `.s5p` 插件** | `python3 tools/build_devkit.py --mod-only` | `~25s` |
| **只复跑某 1～2 个 QEMU 套件** | `python3 tools/run_qemu_suite.py --only lut17,vpatch` | `~20s` |
| **只跑 L2 快速 HLE 全套（5 套件 / 45 项）** | `python3 tools/run_qemu_suite.py --tier l2` | `~45s` |
| **只跑 L3 `pvc03v` 全启动链 + 部署 SVC 冒烟** | `python3 tools/run_qemu_suite.py --tier l3 --require-pvc03v` | `~30s`（命中缓存） |
| **单独演练新机部署（离线 SD + 活体 `pvc03v` SVC）** | `python3 tools/run_qemu_suite.py --only deploy --require-pvc03v` | `~16s` |
| **构建 + 顺带跑全部 L2 插件套件** | `python3 tools/build_devkit.py --mod-only --with-plugin-tests` | `~50s` |
| **发版 / 提 PR 前四层全量闭环** | `python3 tools/build_devkit.py --all-tests` 或 `python3 tools/run_qemu_suite.py --require-pvc03v` | `~55s` |
| **仅检查文档链接与事实防漂移** | `python3 tools/check_docs.py` | `< 1s` |
| **VNC 实时查看 960×640 原厂界面并按键交互** | `PVC03V_VNC=:1 ./qemu/run_full.sh /tmp/s5.uart`（配合 `./qemu/keys.py` / `./qemu/screen.py`） | 交互式 |

---

## 三、L2 HLE 与 L3 `pvc03v` 的分工与互补边界

两套 QEMU 仿真解决**完全不同层次**的风险，**互不可替代**：

| 对比维度 | L2 快速 HLE (`verify_qemu.py` / `test_*_qemu.py`) | L3 全启动链硬件级 (`qemu/pvc03v.c` + `test_pvc03v_fullchain.py`) |
| :--- | :--- | :--- |
| **QEMU 机型** | `-M none -cpu cortex-a7`（上游原版 QEMU 即可运行） | `-M pvc03v -smp 4`（由 `./qemu/build_qemu.sh` 编译，同时兼容 `-M none`） |
| **固件加载方式** | 直接加载解密出的 `03_program`/`05_postboot1`/`07_postboot3` + Python HLE 桩 | 零私有 dump 合成 132 MiB 物理 NAND 镜像，真实运行 `loader1 → loader2 → loader3 → 03_program` |
| **任务与外设模型** | 单核片段执行；Python 精确模拟 FAT32 8.3 (`0xA402`)、OpenVG 2D 画布、CDU YCbCr、Safe-Gate v2 | 4 核 SMP + GICv2 + SP804 + 真实 287 μITRON 任务 + 软件 DMP SMAPH-H GPU 光栅化 + ADC/GPIO 物理按键矩阵 + NAND 控制器 |
| **最擅长抓出的 Bug** | Hook 链顺序/摘除/还原、KV A/B 断电回滚、休眠 EGL 句柄崩溃、17³ LUT RMSE、6K/sanitizer 回归、NEON 15/15 | 底座 `S5___V29_DEVKIT_BASE.bin` 冷启动崩溃、`scatter-load`/`postboot` 覆写 Stage-1/门禁 DRAM、原厂 GUI 与物理按键管线异常、意外 NAND `PROGRAM` 写盘 |
| **未装 `pvc03v` 时的行为** | 强制运行 | 自动输出 `[SKIP]` 并返回 `0`（不阻塞上游标准 QEMU 用户；传 `--require-pvc03v` 可设为强检） |

> [!TIP]
> 只要编译一次 `./qemu/build_qemu.sh`，生成的 `qemu/build/qemu-system-arm` 会被 `tools/qemu_common.py` **自动发现**，一套二进制即可同时驱动 L2 与 L3 全部 7 个套件。

---

## 四、统一基础设施架构与加速机制

所有工具共享 [tools/qemu_common.py](../tools/qemu_common.py) 单一真相源，消除路径与 QMP 协议重复实现：

1. **统一 QEMU 自动发现优先级**：
   `--qemu <path>` → 环境变量 `S5_QEMU` / `QEMU_ARM` → 仓库本地 `qemu/build/qemu-system-arm` → 系统 `PATH` → 常见默认目录。
2. **零私有 dump + SHA-256 缓存复用（L3 提速核心）**：
   - `qemu/mk_flash_from_upd.py` 直接调用 `tools/pack_from_safe_updater.mjs` 解包 48 分区，合成完整的 132 MiB `pvc03v` NAND 镜像，无需任何实机私有 NAND dump；
   - `ensure_pvc03v_flash()` 在 `build/pvc03v/.upd_sha256` 记录源 UPD 的 SHA-256，镜像未变时 L3 测试直接**只读挂载**缓存（`PVC03V_FLASH_ALLOW_WRITE` 强制关闭），单次全启动链验证压缩至 **~15 秒**。
3. **活体 DRAM 完整性校验（L3）**：
   - 完整 287 任务与 960×640 原厂界面启动稳定后，`test_pvc03v_fullchain.py` 通过 `QmpUnixClient.read_phys_u32()` 校验物理 DRAM 中的 Safe-Updater v2 门禁 (`0x070F8000`)、Stage-1 引导器 (`0x070FA000`) 及两处触发 BL (`0x064759C6` / `0x06642F5C`) 与 `03_program.bin` 逐字一致，确认冷启动全过程零覆写。
4. **字体选面与 1 MiB `MOD_CODE` 水位预警**：
   - `tools/gen_font_pack.py` 加载 `.ttc`/`.otc` 集合字体时自动定位 `SC` 简体字面（修复默认落入日文 `index=0` 的问题），并在 `.rodata` 超出安全线（`~542 KB`）时提前 `[WARN]` 推荐可变字体 `NotoSansSC-VF.ttf`；
   - `tools/build_devkit.py` 与 `tools/doctor.py` 均显式汇报 `S5_DK.BIN` 距 1 MiB 上限的精确剩余字节，并在 `< 16 KB` 时给出告警。

---

## 五、失败自动取证与排障工作流

1. **`QemuBox`（L2）早退自救**：
   - `pick_port_pair()` 同时绑定双端口杜绝 QMP/GDB 撞端口；
   - 启动或握手异常时自动清理 QEMU 子进程，并把 `qemu-stderr.log` 尾部直接附入异常堆栈。
2. **编排器自动取证包（`tools/run_qemu_suite.py`）**：
   - 任意套件失败时，自动生成自包含目录 `build/qemu_failures/<YYYYMMDD_HHMMSS>_<suite>/`，内含：
     - `stdout.log` / `stderr.log`（完整输出）
     - `summary.json`（退出码、耗时、`git HEAD/status`、5 项核心产物 SHA-256 及**一键最小复现命令 `repro_cmd`**）
     - `mod_manifest.json` 与 `screenshots/*.png` 快照
   - 终端直接打印 `Forensics bundle` 与 `Repro command`，可直接复制单跑定位。
3. **实机边界声明**：
   - QEMU（包括 L2 与 L3）用于回归代码逻辑、内存布局、OpenVG 渲染、启动链稳定性与防变砖红线，**不能替代真机实测**（例如真实 Sensor/ISP、实际 SD 卡时序、电池供电与休眠唤醒硬件细节仍以真机验证为准）。
