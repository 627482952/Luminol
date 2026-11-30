# Lumix S5 (MC801) V2.9 Safe Updater & Anti-Brick Gate (v2.1)

一套面向 **Panasonic Lumix DC-S5 (`MC801`) 官方 V2.9 固件** 的**零外部依赖**防变砖、防机身校准破坏工具链（已同步集成至 `Lumix_Tool`）：

1. **PC 端强安全核验器（[verify_s5_v29_flash_safety.mjs](tools/verify_s5_v29_flash_safety.mjs)）**：基于官方 V2.9 基线完成容器头全字段与校准标志硬锁（`hdr[0x20..0x23] === 0x00010004`、`fmt_ver === 0x200`、`count === 48`）、全 48 分区元数据硬锁（`name[12]` / `rel_off` / `size` / `flash_addr` / `enc` / `rsv`）、5 轮 AES-128-CBC 解密与 SHA-256、**23 个不可解锁硬锁分区**（含 `usbcharge` 外部 STM32 充电 MCU、`storage` 布局锚点、全部 EEPROM 校准与 6 个持久化数据库）、**24 个受限分区默认严格锁定**、9 项运行期头魔数强检、**48 个 `03_program.bin` 核心保护区（`1,965,678 B`，在 `0x063B0000/02` 豁免 4 B 机身显示版本并强检 `<= 0x0290`）**、以及机内硬门禁指纹与开关校验。
2. **机内 Safe-To-Flash 硬门禁 v2.1 构建器（[build_s5_v29_safe_updater.mjs](tools/build_s5_v29_safe_updater.mjs)）**：严格从官方原厂 `S5___V29.bin` 出发，在 `0x070F8000` 保留槽植入 **5,224 B** 机内硬门禁 v2.1（其余 47/48 分区 0 字节差异）。**常规菜单/服务模式更新**由相机 CPU 亲自校验全部安全红线（允许移除或升级门禁，同时防误损共享钩子）；**通道 4 应急盲刷 (`MC801.upd`) 与附件 UPD v2 解包器自动直通跳过本门禁**，支持纯离线随时刷回 100% 官方原厂 `S5___V29.bin` 或应急救砖包。
3. **实机单 bit 拒刷验证包生成器（[make_1bit_reject_test.mjs](tools/make_1bit_reject_test.mjs)）**：生成一个仅在救砖保护区翻转 1 bit 且合法重算 CRC32/SHA-256 的无害测试包，用于**通过常规菜单更新（拔掉 USB 线）**实机验证机内门禁是否生效（注意：通道 4 已设计为无限制直通，切勿用通道 4 测试拦截）。

---

## 快速上手

### 1. 构建机内自带硬门禁 v2 的纯净底座固件

```bash
node tools/build_s5_v29_safe_updater.mjs \
  --official S5___V29.bin \
  --out S5___V29_SAFE_UPDATER.bin \
  --version-bcd 0x0300
```

默认版（`--version-bcd 0x0300`，v2.1 门禁）预期确定性校验值：
- 机内门禁 v2.1 (`0x070F8000`, `5,224 B`) SHA-256：`592421bf06e434da079623a1dba3c44259d3acd6ccdf3c3a1016778d7d9f5668`
- 修改后 `03_program.bin` SHA-256：`72e4a3662907e2cbc751945ca952e7b39ce3448613cd3a6fc881e6b5ecc9e755`
- 外层 CRC32：`0x3585E685`
- 整包 SHA-256：`d54c3f20926f48d07a0ebc9d6f5655ae5722ac595bc90438032d81a826d3c0c9`

### 2. 校验任意待刷入固件包

```bash
# 默认严格校验（锁死全部 47 个非 program 分区，要求合法机内门禁）
node tools/verify_s5_v29_flash_safety.mjs <固件.bin>

# 严格模式（任何 WARN 也阻断）
node tools/verify_s5_v29_flash_safety.mjs <固件.bin> --strict

# 显式放行未安装机内门禁的原厂直通指令 (41 98 64 23)
node tools/verify_s5_v29_flash_safety.mjs <固件.bin> --allow-no-gate

# 显式白名单放行指定的非硬锁分区（例如 DevKit 改动了 postboot3 与 osdover；仍强制校验 LOAD / FDL Font 头）
node tools/verify_s5_v29_flash_safety.mjs <固件.bin> --allow-partition postboot3,osdover
```

> **说明**：23 个不可解锁硬锁分区（`loader1~3`、`storage`、`postboot2/4`、`dram_sleep`、`eep_*`、`history`、`lens_hist`、`fileinfo`、`ninsho_db`、`koutei_kao`、`wifi_info`、`menu_save`、`zboot`、`dtb`、`usbcharge`）严禁通过 `--allow-partition` 解锁。

### 3. 生成并实机验证单 bit 拦截测试包

```bash
node tools/make_1bit_reject_test.mjs \
  --in S5___V29_SAFE_UPDATER.bin \
  --out S5___V29_TEST_CH4_1BIT_REJECT.bin

node tools/verify_s5_v29_flash_safety.mjs S5___V29_TEST_CH4_1BIT_REJECT.bin
```

默认 v2 单 bit 测试包预期校验值：
- 外层 CRC32：`0x63C086EE`
- 整包 SHA-256：`5c112144236376bb26391833ae1b2fe5c99b7efa6d7a299baf2f1ed5ed1f9a4b`

> **实机测试提醒**：通道 4 盲刷已设计为无限制直通（用于纯离线恢复原厂 `S5___V29.bin` 或应急救砖）；验证上述单 bit 测试包的拦截效果时，请通过**常规菜单固件更新**刷入。

详细规范、地址表与实机铁律请参阅 [docs/SPEC.md](docs/SPEC.md)。
