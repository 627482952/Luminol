# LumiMod DC-S5 (MC801 V2.9) 跨核 Wi-Fi 网络层（`s5_net`）与手写 SSH-2.0 插件技术与安全白皮书

> **适用机型与基线**：Panasonic Lumix DC-S5（`MC801` / `V2.9`），基准底包 `S5___V29_DEVKIT_BASE.bin` → 网络扩展底包 [S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin)（`SHA-256: 735c2b5d267ded4791ac3f5b58606681cd1d9540ad92abe0ba62cb4f00b1a7a3`，`CRC32: 0x0D8318F7`）。  
> **验证等级标注**：本文所有硬件地址、内核机制、协议行为均显式标注证据等级——`[反汇编]`（基于原厂 V2.9 固件/驱动静态反汇编实证）、`[QEMU]`（Cortex-A7 QEMU 11.1.0 + 真实 Windows OpenSSH 端到端实测）、`[Host+OpenSSH]`（宿主机原生 + RFC 向量 + 对抗攻击实测）、`[实机待测]`（尚未在真实机身完成物理通电实测的边界）。

---

## 一、设计背景与核心目标

Panasonic Lumix DC-S5 采用非对称 **3+1 核 ARMv7-A Cortex-A7 (`panasonic,pvc03v`)** 架构 `[反汇编]`：
- **CPU0～CPU2**：运行松下原生 μITRON RTOS（`03_program.bin`），独占双 SD 卡槽、硬件复位控制器、ISP、按键与 OpenVG 控制中心（Luminol UI），但**没有 Wi-Fi 驱动与 TCP/IP 协议栈**。
- **CPU3（`MPIDR=3`）**：独立运行 **ARM Linux 3.18.18 SMP**（`29_zimage.bin` + `[30] rootfs1` 3 MiB + `[31] rootfs2` 10 MiB LZO SquashFS 4.0），独占 **MT6630 Wi-Fi/BT (`wlan_gen3.ko`)** 与完整 Linux TCP/IP 栈（且无 `iptables` 防火墙拦截），但**无法直接访问 RTOS 独占的 SD 卡与机身控制逻辑**。

为此，本方案确立了四项硬约束：
1. **一次性超薄底包 + SD 卡热插拔业务**：仅向 `[30] rootfs1` 一次性注入一个 **9.8 KB 零 glibc 的跨核 TCP 桥接守护进程 `s5netd`**，所有 SSH 协议、命令逻辑、UI 以及未来其他网络插件全部驻留 SD 卡（`S5_DK.BIN` + `A:\MODS\*.s5p`），无需重刷固件即可热更新。
2. **显式关闭时严格零开销**：网络层默认关闭；关闭状态下 RTOS 侧零 ICC 通信、零共享内存访问，CPU3 Linux 侧 `s5netd` 阻塞睡眠在内核 `read(/dev/icc2)`，0% CPU、0 个打开的 socket、0 个 `/dev/mem` 映射。
3. **无 Dropbear，纯 C 手写标准 SSH-2.0**：完整实现 RFC 4251–4254 服务端（`curve25519-sha256` + `ssh-ed25519` + `chacha20-poly1305@openssh.com` + `password` 认证），直接兼容桌面端标准 OpenSSH `ssh` 客户端，整包插件仅 **20.5 KB**（`.s5p` 文件）。
4. **通用网络底座复用**：`s5_net` 作为 `S5CoreApi` 一等公民暴露标准事件驱动 TCP 接口（`net_tcp_listen / unlisten / connect / send / close / get_status`），未来任何 DevKit 插件（HTTP 文件服务、图传预览、无线遥控、NTP 对时等）均可直接复用，无需再动 Linux 侧或固件底包。

---

## 二、系统架构与实现详解

### 2.1 跨核全景数据流

```mermaid
flowchart LR
    PC["PC / 手机<br/>标准 OpenSSH 客户端<br/>ssh -p 2222 root@IP"] <-->|"Wi-Fi TCP/IP<br/>(原厂 MT6630 热点/STA)"| LNX

    subgraph C3["CPU3 — ARM Linux 3.18.18 (47 MiB RAM)"]
        LNX["Linux TCP/IP 栈<br/>(wlan0 / ap0 / p2p0)"] <-->|"poll() + MSG_NOSIGNAL<br/>RX/TX 双端背压"| S5NETD["/usr/pvc/bin/s5netd<br/>9,852 B 零 glibc 静态 ELF<br/>空闲时阻塞在 read(/dev/icc2)"]
        URAND["/dev/urandom"] -->|"开启时注入 32B 硬件熵"| S5NETD
    end

    S5NETD <-->|"门铃控制: /dev/icc2 (0xC002, SGI14)<br/>原厂未使用通道"| ICC["cpu_iccdrv.ko<br/>0x80121000"]
    S5NETD <-->|"数据面: /dev/mem (O_SYNC 非缓存)<br/>128 KiB 共享双环 @ 0x87A00000"| SHM["0x87A00000..0x87A1FFFF<br/>4K 头 + 4K 暂存 + 56K TX + 64K RX"]

    subgraph C0["CPU0~2 — μITRON RTOS (S5_DK.BIN + .s5p)"]
        ICC <-->|"0x068DA728 s5_fw_icc_write"| S5NET["sdk/src/s5_net.c<br/>通用跨核网络层 (S5CoreApi)"]
        SHM <-->|"0x00011C02 非缓存直访 + dmb sy"| S5NET
        S5NET <-->|"事件回调: ACCEPT / DATA / CLOSED / TICK"| SSH["mods/netssh.s5p (20.5 KB)<br/>纯 C 手写 SSH-2.0 + Luminol UI"]
        S5NET -.->|"可复用同一网络底座"| OTHER["其他 DevKit 插件<br/>(HTTP / 远程控制 / 同步等)"]
        SSH -->|"流式 FAT32 8.3 DMA API"| SD["A:\ / B:\ SD 卡"]
        SSH -->|"KV 落盘 -> 停网 -> 清 0x70029CF4"| REB["0x06878F74 硬件冷重启"]
    end
```

### 2.2 关键硬件逆向实证（实现前提）

| 子系统 | 逆向实证结果 | 验证等级 |
| :--- | :--- | :---: |
| **ICC 跨核通道冲突检查** | 遍历 `[30] rootfs1` 与 `[31] rootfs2` 全部二进制，仅 `/usr/pvc/bin/nwa` 链接 `libicc.so` 且仅在 `0x120CC` 打开 `0xC001`（`/dev/icc1`）；RTOS 侧 `03_program.bin` 唯一调用点 `0x068D8C14` 亦仅使用 `0xC001`，而底层分发 `0x064ABE78` 允许全部 `0xC001..0xC00F`。因此 **`0xC002`（`/dev/icc2`，设备节点 `c 123,2`）为完全空闲的合法通道**。 | `[反汇编]` |
| **`cpu_iccdrv.ko` 驱动语义** | 反汇编确认：`iccdrv_open` (`0x1470`) 将次设备号 2 映射到 `0xC002`；`iccdrv_ioctl` (`0x16B4`) 命令 `0x5C01` 设置读超时（`-1` 永久阻塞、`0` 非阻塞）；`iccdrv_read_wait` (`0x1AF8`) 使用 `prepare_to_wait_event + schedule()` 实现 0% CPU 真睡眠；`iccdrv_poll` (`0x18AC`) 完整实现 `poll_wait` 返回 `POLLIN`；`icc_core_read` (`0x1370`) 剥离 12 B 内部头，直接向用户态返回精确 16 B `S5NetIccDoorbell`。 | `[反汇编]` |
| **Linux `/dev/mem` 权限** | 解压 `29_zimage.bin`（`vmlinux` 4,851,232 B）确认 `CONFIG_STRICT_DEVMEM` 未开启（无 `devmem_is_allowed`，存在 `phys_mem_access_prot`），`O_RDWR | O_SYNC` 可直接以 `pgprot_noncached` 映射物理地址 `0x87A00000`。 | `[反汇编]` |
| **RTOS MMU 非缓存别名与空洞安全性** | `02_loader3.bin`（`0x04B0..0x10CC`）将 `0x80000000..0xFFFFFFFF` 映射为 `0x00011C02`（Normal Inner/Outer Non-Cacheable Shareable），与 Linux `O_SYNC` 非缓存属性严格匹配。`07_postboot3.bin` 有效载荷止于 `0x079F78E7`，且其加载函数 `0x06549440` 全固件仅有开机阶段单一调用点 `0x06549032`（**运行期绝不重载**），`0x87A00000..0x87A1FFFF`（128 KiB）位于 `high_tramp_pool`（`0x879F7900..0x879FB8FF`）之后的纯净全 `0xFF` 空洞。 | `[反汇编]` |
| **RTOS 关键符号地址** | `s5_fw_icc_write` @ `0x068DA728`（Thumb-2 4 参 → `0x064ABE78`）、`s5_fw_icc_reg_cb` @ `0x068DA7B0`（Thumb-2 2 参 → `0x064A8D74`）、`s5_fw_hw_reboot` @ `0x06878F74`（写 `0x7C0151F0..5200` 复位控制器）；`02_loader3.bin` `0x01F0..0x020C` 实证清零片上 SRAM `0x70029CF4 = 0` 可强制从 NAND 全冷启。 | `[反汇编]` |

### 2.3 四层代码实现拆解

#### 1. 共享协议 ABI：[sdk/include/s5_net_abi.h](../sdk/include/s5_net_abi.h)
- **128 KiB 共享内存布局（`0x87A00000..0x87A1FFFF`）**：
  - `+0x0000..0x0FFF`（4 KiB）：`S5NetShmHdr` 控制块（魔数 `"S5NT"`、版本、使能/就绪标志、Wi-Fi 接口名与 IPv4、SPSC 双环读写指针、分离的 `rtos_drops`/`linux_drops` 诊断计数、32 B Linux `/dev/urandom` 熵槽 `entropy[32]`）。
  - `+0x1000..0x1FFF`（4 KiB）：RTOS `s5_net_poll()` 接收帧暂存区（置于共享内存内，**为紧张的 `S5_DK.BIN` 1 MiB 预算净省 4 KiB `.bss`**）。
  - `+0x2000..0xFFFF`（56 KiB）：RTOS → Linux 单生产者单消费者（SPSC）TX 环形缓冲。
  - `+0x10000..0x1FFFF`（64 KiB）：Linux → RTOS 单生产者单消费者（SPSC）RX 环形缓冲。
- **连接 ID 所有权硬分区（防跨核脑裂）**：
  - 入站连接（CPU3 Linux `accept` 分配）：固定使用 `0..3`（`S5_NET_INBOUND_MAX = 4`）。
  - 出站连接（CPU0 RTOS `s5_net_tcp_connect` 分配）：固定使用 `4..7`（`S5_NET_OUTBOUND_BASE = 4`）。

#### 2. CPU3 Linux 零 glibc 桥接守护进程：[linux/arm_nolibc.h](../linux/arm_nolibc.h)、[linux/s5netd.c](../linux/s5netd.c)、[linux/S99-s5netd](../linux/S99-s5netd)
- **零 glibc 静态编译**：直接使用工作区现有 `arm-none-eabi-gcc -mcpu=cortex-a7 -marm -mfloat-abi=soft -nostdlib -static`，通过 `svc #0` 内联封装 19 个 Linux 3.18 ARM EABI 系统调用（`open/read/write/close/ioctl/fcntl64/poll/mmap2/munmap/nanosleep/socket/bind/connect/listen/accept/send/setsockopt/getsockopt/exit`），产出仅 **9,852 B** 的静态 ELF（`e_flags=0x05000200`，与原厂 `nwa`/`bash` 完全一致，0 VFP/NEON 指令、0 Thumb 指令）。
- **状态机生命周期**：
  - **休眠态（默认）**：`ioctl(icc_fd, 0x5C01, -1)` 设置阻塞读 → 阻塞在 `read(/dev/icc2, &db, 16)`；不打开 `/dev/mem`，不创建任何 socket。
  - **激活态**：收到 `S5_NET_ICC_ENABLE` 且校验 `shm_phys == 0x87A00000 && shm_size == 0x20000` 后，映射 `/dev/mem (O_RDWR | O_SYNC)`，切换 `icc_fd` 为 `timeout=0` 非阻塞，读取 32 B `/dev/urandom` 写入 `hdr->entropy`，置 `hdr->linux_ready = 1`，进入单线程 `poll()` 循环。
  - **双端背压与抗异常**：
    - 发送使用 `sys_send(..., MSG_NOSIGNAL)`，杜绝对端突断触发 `SIGPIPE` 杀进程。
    - 接收侧当 RX 环空闲 `< 帧头 + 4096 + 64 B` 时自动摘除对应连接 `POLLIN`，交由 Linux 内核 TCP 滑动窗口自然限速，**杜绝大文件上传丢字节导致密文流失步**。
    - 发送侧当任意连接缓冲（16 KiB）接近满载时暂停继续弹出 TX 环，等待 `POLLOUT` 排空，**杜绝弱 Wi-Fi 下大文件下载断链**。
    - 严格按 `POLLOUT`（含 `SO_ERROR` 校验）→ `POLLIN` → `POLLERR|POLLHUP` 顺序处理，确保对端发完尾包即 `FIN` 时不丢尾部字节。
  - **退出态**：收到 `S5_NET_ICC_DISABLE` 或 `hdr->rtos_enabled == 0` 时，关闭所有监听与连接 socket，清 `linux_ready = 0`，`munmap` 并关闭 `/dev/mem`，恢复 `icc_fd` `timeout=-1` 回到 0% CPU 休眠。
- **底包自动化构建：[tools/build_net_firmware.py](../tools/build_net_firmware.py)**：
  - 通过 WSL `unsquashfs` / `mksquashfs -comp lzo -b 131072 -noI -no-xattrs` 解包并重打包 `[30] rootfs1`（已用 `2,547,712 / 3,145,728 B`，余 `598,016 B`，尾部全 `0xFF` 填充），随后执行全量 `unsquashfs -ll` 逐行对比门禁，硬断言**仅新增 `/usr/pvc/bin/s5netd` 与 `/etc/init.d/S99-s5netd` 两个文件、0 个原有文件/权限/符号链接/`/dev/*` 节点被改写**，最后调用 `pack_from_safe_updater.mjs --rootfs1` 触发 `safe-updater --strict --allow-partition rootfs1` 并原子发布 [out/S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin)。

#### 3. RTOS 核心运行时扩展：[sdk/src/s5_net.c](../sdk/src/s5_net.c)、[sdk/src/s5_sdk_core.c](../sdk/src/s5_sdk_core.c)、[core/core_main.c](../core/core_main.c)
- **`s5_net.c`（~3 KB `.text`，~132 B `.bss`）**：
  - `s5_net_poll()` 挂入 `s5_ui_on_poll_tick()`，关闭时首行 `if (!s_net.enabled) return 0;` 立即返回。
  - 开启时先对低 VA 缓存别名 `0x07A00000..0x07A1FFFF` 执行防御性 `s5_dcache_clean_inv()`，再按 `tx_cap/rx_cap/version -> dmb -> magic/rtos_enabled -> dmb` 顺序发布共享头，随后发 `S5_NET_ICC_ENABLE`。
  - **冷启动抗竞态**：若 KV 持久化了 `net_en=1` 且开机时 CPU3 尚未完成 `modprobe cpu_iccdrv`，`s5_net_poll()` 每 ~1s 自动重发 `S5_NET_ICC_ENABLE` 直到 `hdr->linux_ready == 1`。
  - **门铃聚合与整包原子发送**：仅在 TX 环由空变非空时发 `S5_NET_ICC_KICK`，避免高频触发 `/dev/icc2` 队列阻塞；`s5_net_tcp_send()` 预先校验完整发送所需 TX 环余量，不足时直接返回 `S5_NET_ERR_FULL` 而不切碎加密包。
- **流式 FAT32 8.3 文件 API（`s5_sdk_core.c`）**：
  - `s5_file_validate_83()` 严格强制大写盘符 `A:\` 或 `B:\`、仅反斜杠 `\`、目录无扩展名、主名 `1..8`、扩展名 `1..3`（拒绝尾点如 `A:\FOO.`、拒绝 `..`/`.`/非 ASCII）。
  - `s5_file_open/read/write/close` 严格遵守 `AGENTS.md` 铁律：只读强制 `mode = 0x0001`、写打开强制 `s5_fw_fs_seek(fd, 0, 1)`、静态 32B 对齐 DMA 缓冲 + 读写前后 `s5_dcache_clean_inv`/`s5_dcache_clean`、I/O 错误不伪装为正常 EOF。
- **安全冷重启（`core_cold_reboot` @ `core/core_main.c`）**：
  - 按序执行：`s5_kv_flush()`（KV 落盘）→ `s5_net_shutdown()`（通知 CPU3 断开全部 socket 并退出共享内存）→ `s5_ui_shutdown()` → `s5_hook_remove_all()` → `*(volatile uint8_t *)0x70029CF4 = 0; dsb sy;`（清除热启标志）→ `s5_fw_hw_reboot()`（`0x06878F74`）。
  - 同时在 `core_hook_power_off()`（`0x0644F9BE` 休眠/关机前）也挂入了 `s5_net_shutdown()`，确保相机正常关机或进入休眠前清理所有网络状态。

#### 4. 纯 C 手写 SSH-2.0 与扩展指令引擎：[s5_ssh_crypto.h](../plugins/netssh_inc/s5_ssh_crypto.h)、[s5_ssh_proto.h](../plugins/netssh_inc/s5_ssh_proto.h)、[s5_ssh_cmds.h](../plugins/netssh_inc/s5_ssh_cmds.h)、[netssh.c](../plugins/netssh.c)
- **自包含零 FPU 密码学库（`s5_ssh_crypto.h`）**：纯整数实现 SHA-256、SHA-512、ChaCha20、Poly1305、Curve25519 (X25519)、Ed25519 及恒定时间比较 `ssh_ct_eq()`，**已通过 11/11 项 FIPS 180-4 / RFC 7748 / RFC 8032 / RFC 8439 标准测试向量验证**。
- **标准 SSH-2.0 状态机（`s5_ssh_proto.h`）**：
  - 完整实现 Banner 交换（校验 `SSH-2.0-` 前缀）、`KEXINIT`（2048 B 缓冲 + 正确处理 `first_kex_packet_follows`）、`KEX_ECDH_INIT/REPLY`（含 RFC 8731 §3.1 全零共享密钥拦截）、`NEWKEYS`、`chacha20-poly1305@openssh.com`（`K_1` 加密 4 B 长度头、`K_2` block0 派生 Poly1305 密钥、block1+ 加密载荷、64-bit 大端序列号 nonce）、`ssh-userauth` 密码认证、以及 `session` 通道 `exec` / 交互式 `shell`。
  - KEX 临时密码结构放入静态 `.bss`（`SshKexScratch`）并标记 `noinline`，将 `netssh.s5p` 最大单函数栈深压降至 **`504 B`**。
- **可扩展相机调试指令集（`s5_ssh_cmds.h`，全量驻留 `.s5p`，0 B 占用 `S5_DK.BIN` 与 NAND 底包）**：
  - **系统与文件**：`status`、`reboot`、`get_file`、`send_file`、`sha256`（流式计算 SD 文件 SHA-256 + CRC32 + 精确字节数）。
  - **相机参数与控制**：`cam_info`（固件 BCD、RTOS 运行时间、RTC 时钟、照片格调、实时 LUT 槽位/LCD/HDMI 辅助、系统频率、驱动拨盘 ADC、语言与更新菜单门控）、`cam_set`（实时调整 `photo_style / lut_slot / va_lcd / va_hdmi / sys_freq`）、`toast`（在相机 LCD 弹出金色提示条）、`ui`（查询/打开/关闭 Luminol 控制中心）、`beep`（触发原生 0..27 提示音）、`kv_flush`（立刻落盘 A/B KV 存储）。
  - **内存读取与红线保护热补丁**：`mem_read`（别名 `hexdump`，1..4096 B 十六进制+ASCII 转储）、`peek`（8/16/32 位对齐单值读取）、`mem_dump`（1 B..1 MiB 原始二进制流式导出至 stdout）、`patch` / `poke`（支持 1..64 B 写入，强制经由 **49 区间 Safe-Updater/Ch4 硬件红线防火墙**，同时规范化 High-VA `0x86..` 别名防绕过，并硬拦截 BootEnv / BootGuard / 活体 `s5_net` SHM / `20_osdover`；写入前自动备份原字节至 32 槽回滚表，写后自动维护 `dcache_clean` + High-VA 低别名 `dcache_clean_inv` + 代码区 `icache_sync_smp`）、`patch_list`、`patch_undo <id|all>`（逆序原子恢复并同步缓存）。
  - **日志诊断**：`log`（别名 `dmesg`，自动识别回绕并按时间顺序输出 `0x07202040` 4 KiB 暖启持久环形日志，支持 `[tail_bytes]`）、`log_clear`、`log_file [dk|ui|lut|neon]`（快捷读取 SD 卡诊断日志，自动 `A:\ -> B:\` 回退）。
- **Luminol UI 控制中心（`netssh.c`）**：注册一级标签页「网络SSH」，提供「网络层总开关」「SSH 服务」「SSH 端口 (22..9999)」「连接地址（实时 IP:Port）」「认证与统计（口令脱敏状态 + 会话/命令计数）」「相机冷重启（带模态二次确认弹窗）」。全部界面字符串严格限定在 GB2312 一级汉字与 ASCII 内，**字库体积增量为 0 B**（`536,204 B`）。

### 2.4 其他插件如何复用 `s5_net` 通用网络层

任意 `.s5p` 插件均可直接通过 `S5CoreApi` 复用同一跨核 TCP 栈（无需修改底包或 `s5netd`）：

```c
#include "s5_plugin_abi.h"

static const S5CoreApi *s_api = 0;

static void on_client_ev(void *ctx, int32_t cid, uint32_t ev, const uint8_t *data, uint32_t len) {
    (void)ctx;
    if (ev == S5_NET_EV_DATA) {
        /* 收到客户端数据，可原样回写或解析自定义协议（如轻量 HTTP/图传控制） */
        (void)s_api->net_tcp_send(cid, data, len);
    } else if (ev == S5_NET_EV_CLOSED) {
        /* 连接关闭清理 */
    }
}

/* 在插件启动且网络层开启后调用： */
if (s_api->net_is_enabled()) {
    int32_t lid = s_api->net_tcp_listen(8080, 0, on_client_ev, 0);
    /* 或主动发起出站 TCP 连接（自动使用出站槽位 4..7）： */
    /* int32_t cid = s_api->net_tcp_connect(ipv4_be, 9000, on_client_ev, 0); */
}
```

---

## 三、安全性与防变砖保证体系

本实现从 **刷机防变砖 → 跨核内存隔离 → 零开销静默 → 密码学与协议抗攻击 → 文件系统与冷重启** 五个维度建立纵深防御：

| 安全维度 | 具体防护机制 | 验证方式与结果 |
| :--- | :--- | :--- |
| **1. 固件刷写与校准零风险** | 仅允许改动 `[03] program`（Stage-1 引导）与 `[30] rootfs1`（+2 文件）；其余 **46/48 分区（含全部 23 个不可解锁硬红线分区：bootloader、EEPROM 校准、`usbcharge` MCU、DTB 等）0 字节差异**；`03_program` 全部 47/47 核心保护区（`1,965,682 B`）与机内 Safe-To-Flash 硬门禁 v2（`0x070F8000`）完好；校准保活位 `0x00010004` 完整保留。 | `safe-updater --strict --allow-partition rootfs1` → **`SAFE TO FLASH`（FAIL=0, WARN=0）**；独立子代理全量 48 分区字节比对通过。 |
| **2. Linux 启动链防卡死** | `S99-s5netd` 严格 LF 换行、`0755 root:root`，在 `S03-modules`（加载 `cpu_iccdrv`）与 `S20urandom` 之后以 `&` 后台拉起并立即 `exit 0`；`stop` 使用原厂存在的 `/bin/pkill`；`s5netd` 即使 `/dev/icc2` 暂未就绪也仅在后台休眠重试，绝不阻塞或中断相机开机。 | 独立子代理逐字节 `od -tx1` 审计 `S99-s5netd` 与原厂 `/etc/init.d/rcS` 启动序确认。 |
| **3. 跨核内存与缓存一致性** | 共享区 `0x87A00000..0x87A1FFFF` 与 Linux 47 MiB RAM（`0x80200000..0x830FFFFF`）、`slram0/1`、`cpu_iccdrv/icsm` 完全不重叠；RTOS 经 `0x00011C02` 非缓存映射访问，Linux 经 `/dev/mem (O_SYNC)` 非缓存映射访问；启用前清低 VA 缓存别名 `0x07A00000`；双核均执行 `dmb sy` 屏障与 `head < cap && tail < cap` 越界防护。 | 独立子代理反汇编 `02_loader3` 页表、`07_postboot3` 单次加载逻辑与 `28_dtb.bin` 确认。 |
| **4. 显式关闭严格零开销** | 默认 `net_en = 0`。关闭时 `s5_net_poll()` 首分支立即返回，0 次 ICC 写入、0 次 `0x87A00000` 读写；Linux `s5netd` 阻塞睡眠在内核 `read(/dev/icc2)`，0% CPU、0 socket、0 `/dev/mem`。 | QEMU Test 1 实证：10 轮轮询 **0 次 ICC 门铃**、`0x87A00000` `0xA5` 哨兵字节 100% 未触碰。 |
| **5. 协议内存安全与抗远程溢出** | 修复全部 32-bit 整数回绕：包长校验改为减法边界 `pkt_len <= SSH_RX_BUF_CAP - 4 - mac_len`（免疫 `0xFFFFFFFC` 4 GiB 回绕）、`sr_str`/`sw_raw` 全部改为减法余量校验、`exec` 命令长度严格截断、重叠内存移动统一用 `ssh_memmove`/`k_memmove`、单次传输 `tx_seq/rx_seq` 防 32-bit nonce 回绕。 | 对抗攻击套件实测：`0xFFFFFFFC` 畸形包 + 非法 Banner 均被干净断链且服务零崩溃。 |
| **6. 密码学强度与认证抗爆破** | ① 首次启动混入每台相机独有的工厂校准数据 `eep_adj`（`0x062E0000`，128 B）与硬件时钟派生唯一 Ed25519 主机密钥并固化至 KV；② 前向安全 SHA-256 海绵 CSPRNG 混入 Linux `/dev/urandom`（`hdr->entropy`）+ `eep_adj` + 硬件 tick，每次输出立即棘轮换钥（`OUT1`/`RKY1` 域分离），公开的 KEXINIT `cookie` 无法反推 X25519 临时私钥；③ RFC 8731 §3.1 强制拦截低阶全零共享密钥；④ 密码校验定长恒定时间比对，连续 5 次失败强制断链；⑤ 握手 30s / 空闲 300s 自动超时防单会话死锁；⑥ `A:\SSH.CFG` 逐行解析忽略注释，UI 仅显示「默认口令/自定义口令」不泄露明文。 | 11/11 RFC/FIPS 向量通过；对抗套件实测零点 X25519 拦截通过；真实 OpenSSH `chacha20-poly1305` 联调通过。 |
| **7. FAT32 8.3 与编译期二进制门禁** | `s5_file_validate_83()` 强制大写 `A:\`/`B:\`、仅 `\`、无尾点、无路径穿越、严格 `base<=8 / ext<=3`；`build_devkit.py` 升级为解析 ARM ELF `$t/$a/$d` 映射符号精确审计 Zero-FPU 与 Zero-ARM-BLX；`S5_DK.BIN` 与 `netssh.s5p` 最大单函数栈深均 `<= 504 B`（阈值 `1024 B`）。 | Gate 1～5 全部通过；QEMU Test 4 实测非法路径 `rc=1` 拦截。 |

---

## 四、双独立子代理审计与加固闭环记录

为确保无盲区，在初版实现完成后并行启动了两个**只读对抗审计子代理**进行独立交叉核验：

### 4.1 固件安全审计子代理（`Firmware Safety Auditor`）结论
- **刷机与硬件安全结论**：**`SAFE TO FLASH`（0 CRITICAL / 0 HIGH）**，独立复验了 `safe-updater --strict`、48 分区全量字节 diff、SquashFS 4.0 超级块与 555→557 inode 完整表、`cpu_iccdrv.ko` / `02_loader3.bin` / `03_program.bin` / `29_zimage.bin` 反汇编，实证 `0x87A00000` 物理隔离与非缓存一致性成立、`07_postboot3` 仅开机单次加载。
- **提出并已全部落地的 5 项加固建议**：
  1. `s5_net_poll()` 增加冷启动每 ~1s 重试 `S5_NET_ICC_ENABLE` 直到 `linux_ready == 1`（修复 KV 持久化开启时早于 `S03-modules` 的竞态）。
  2. `s5_net_set_enabled(1)` 增加低 VA 别名 `0x07A00000` 防御性 `s5_dcache_clean_inv()`。
  3. 将 `ssh_handle_kex_ecdh_init` 局部变量迁入静态 `SshKexScratch` 并标记 `noinline`，使 `netssh.s5p` 峰值栈从 `736 B` 降至 **`504 B`**。
  4. `linux/S99-s5netd` `stop` 分支由 `killall` 改为原厂可用的 `pkill s5netd`。
  5. `linux/s5netd.c` 调整为先排空 `POLLIN` 再处理 `POLLHUP`。

### 4.2 实现正确性与安全审计子代理（`Implementation Correctness Auditor`）结论
独立审计共定位 **6 项 CRITICAL、8 项 HIGH 及多项 MEDIUM/LOW 隐患**，已**全部完成代码级修复与回归验证**：

| 严重级别 | 审计发现摘要 | 已落地修复 |
| :---: | :--- | :--- |
| **CRITICAL-1** | `s5_ssh_proto.h` `4u + pkt_len + mac_len` 在 `pkt_len = 0xFFFFFFFC` 时 32-bit 回绕绕过检查导致未认证 BSS 溢出 | 改为 `pkt_len > SSH_RX_BUF_CAP - 4u - mac_len`，并通过对抗测试实测免疫 `0xFFFFFFFC` 包。 |
| **CRITICAL-2** | `sr_str()`/`sw_raw()` 加法回绕及 `exec` `cmdl + 1u` 回绕导致栈溢出/越界读 | 全部改为减法余量检查 `n <= r->len - r->pos`、`cmdl < sizeof(cbuf) - 1u`。 |
| **CRITICAL-3** | `netssh.c` 首次启动使用源码硬编码常数初始化 Ed25519 主机私钥 | 改为哈希机身唯一出厂校准 `eep_adj (0x062E0000)` + 硬件时钟生成唯一主机密钥并持久化至 KV。 |
| **CRITICAL-4** | `be_get_random()` 仅混合可爆破开机 tick，明文 KEXINIT `cookie` 可反推 X25519 临时私钥 | 改为前向安全 SHA-256 海绵 CSPRNG（混入 Linux `/dev/urandom` 32 B 熵 + `eep_adj` + tick，输出即用 `RKY1` 域分离换钥）。 |
| **CRITICAL-5** | `s5netd.c` 忽略 `shm_push_rx()` 返回值，RX 环满时静默丢字节或漏掉 `ACCEPT/CLOSED` 导致流失步/槽泄漏 | 依据 RX 环余量动态开关 `POLLIN`（TCP 滑动窗口背压）；`ACCEPT_EV` 推入失败立即关闭 socket。 |
| **CRITICAL-6** | RTOS `connect` 与 Linux `accept` 共享 `0..7` 连接号引发跨核脑裂 | 硬分区为入站 `0..3`（Linux 独占）与出站 `4..7`（RTOS 独占）；孤儿 `ACCEPT_EV` 回发 `CLOSE_CONN`。 |
| **HIGH-1..8** | 含 active 态阻塞 `icc_fd` 读、门铃洪泛、环形索引缺边界校验、8 KiB TX 缓冲溢出、`POLLHUP` 先于 `POLLIN`、缺 `SO_ERROR` 校验、缺 RFC 8731 全零 X25519 拦截、无限密码爆破、`A:\SSH.CFG` 子串误匹配、任意状态接受 `KEXINIT` 与 `first_kex_packet_follows` 未解析 | 已全部逐项修复，并补充 `MSG_NOSIGNAL` 防 `SIGPIPE`、TX 环整包预检 + `get_file` 挂起重试、5 次认证失败熔断、握手/空闲超时、`s5_file_validate_83` 拒绝尾点与正斜杠、`s5_file_read` 显式透传 I/O 错误。 |

---

## 五、最终构建指标与全套验证证据

### 5.1 构建产物指标（加固后实测）

| 产物 | 关键指标 | 安全门禁结果 |
| :--- | :--- | :--- |
| [out/S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin) | `90,238,464 B`，`CRC32=0x0D8318F7`，`SHA-256=735c2b5d...1a7a3`；46/48 分区与官方 0B 差异；`[30] rootfs1` `2,547,712 / 3,145,728 B`（余 `598,016 B`），精确 `+2` 文件 | `safe-updater --strict --allow-partition rootfs1`: **`SAFE TO FLASH` (FAIL=0, WARN=0)** |
| [build/s5netd](../build/s5netd) | **9,852 B** 静态零 glibc ARMv7 ELF（`e_flags=0x05000200`） | 0 VFP/NEON，0 Thumb，19 个 ARM EABI 系统调用核验通过 |
| [out/S5_DK.BIN](../out/S5_DK.BIN) | `payload=571,008 B`，`bss=473,348 B`，`total=1,044,356 / 1,048,576 B`（余 `4,220 B`），字库 `536,204 B`（+0 B） | `Zero-FPU=OK`（`$t/$a/$d` 精确审计），`Zero-ARM-BLX=OK`，`max_stack=504 B` |
| [out/mods/netssh.s5p](../out/mods/netssh.s5p) | `file=43,756 B`（`payload=41,120 B`，`bss=52,152 B`，`relocs=651`，含全部 33 条指令：SSH 核心 + 相机控制 + 49 红线热补丁 + 零重编动态 Hook 追踪/扫描/快照 Diff/监视点/RPC） | `Zero-FPU=OK`，`Zero-ARM-BLX=OK`，`max_stack=504 B`（< 1024 B），FAT32 8.3 门禁通过 |

### 5.2 自动化与对抗测试结果

1. **Tier 1 宿主机单测（`host_mock_test.exe`）**：Hook 引擎 + UI + KV A/B + `s5_net` 零开销/收发 + 流式 8.3 FS —— **PASS**。
2. **RFC 密码学向量测试**：SHA-256 / SHA-512 / Poly1305 / X25519 / Ed25519 —— **11/11 PASS**。
3. **对抗性 SSH 安全回归套件（`test_netssh_host.exe` + 攻击探针 + 真实 `ssh.exe`）**：非法 Banner 拦截 + `0xFFFFFFFC` 整数溢出包拦截 + 全零低阶 X25519 点拦截 + 攻击后正常 OpenSSH `status` 登录 —— **ALL PASS**。
4. **L2 全套真实 Cortex-A7 QEMU 回归（`run_qemu_suite.py --tier l2 --firmware out/S5___V29_DEVKIT_NET.bin`）**：
   - `core`：**14/14 PASS**
   - `neon`：**15/15 PASS**
   - `vpatch`：**7/7 PASS**
   - `lut17`：**6/6 PASS**
   - `sfx`：**5/5 PASS**
   - `netssh`：**6/6 PASS**（零开销关闭验证 + OpenVG 渲染 [netssh_ui_off.png](../out/netssh_ui_off.png) / [netssh_ui_on.png](../out/netssh_ui_on.png) + 真实 `ssh.exe` `get_file`/`send_file` 逐字节一致 + FAT32 8.3 拦截 + 扩展指令全链路 + **Test 4C 高速远程 Debug 全链路**：动态 `trace_add/read/del` 实测抓参回原、`call` RPC、`mem_find`、`mem_snap/mem_diff`、`watch`、`bootguard`/`mem_map` + 安全冷重启 + `[lut17, v_patch, netssh]` 三插件共存 `arena=300,800/389,120 B`）。

---

## 六、真机部署步骤与实测边界

### 6.1 刷机与 SD 卡部署
1. **一次性刷入网络底包**：将 [out/S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin) 放入满电原厂电池机身的 SD 卡按常规升级刷入（此后更新 `S5_DK.BIN` 或 `netssh.s5p` 均只需拷 SD 卡，无需重刷底包）。
2. **拷贝 SD 卡文件（严格 FAT32 8.3）**：
   - `A:\S5_DK.BIN` ← [out/S5_DK.BIN](../out/S5_DK.BIN)
   - `A:\MODS\netssh.s5p` ← [out/mods/netssh.s5p](../out/mods/netssh.s5p)
   - 在 `A:\MODS\LIST.TXT` 中添加一行 `netssh.s5p`
   - **强烈建议自定义口令**：在 SD 卡根目录新建 `A:\SSH.CFG`（每行一个配置项，支持 `#` 注释），写入：
     ```ini
     # 自定义 SSH 登录口令（默认账号 root，默认口令 lumixs5）
     pass=your_strong_pass
     ```
3. **机内启用与 PC 端操作**：
   - 先通过相机原厂 Wi-Fi 菜单连接路由器或开启热点。
   - 呼出 DevKit 控制中心（Luminol）→ 切换到 **「网络SSH」** 标签页 → 开启 **「网络层总开关」** → 待「连接地址」显示 `IP:2222` 后即可在 PC 连接：
     ```bash
     ssh -p 2222 root@<相机IP> "status"
     ssh -p 2222 root@<相机IP> "get_file A:\S5_DK.LOG" > S5_DK.LOG
     ssh -p 2222 root@<相机IP> "send_file A:\MODS\netssh.s5p" < netssh.s5p
     ssh -p 2222 root@<相机IP> "reboot"
     ```
   - 无需使用时在「网络SSH」页关闭「网络层总开关」，整机立即恢复严格零开销状态。

### 6.2 真机验证边界 `[实机待测]`
以下环节受限于单核 Cortex-A7 QEMU（未同时运行 CPU3 Linux 与物理 MT6630 芯片），**仅可在真实机身完成最终实证**：
1. 真实 CPU3 Linux 3.18 内核中 `/dev/icc2` 的 `ioctl(0x5C01, 0/-1)`、`poll()` 与 `s5_fw_icc_write(0xC002, ...)` 实机中断唤醒时延。
2. 真实 CPU3 `/dev/mem (O_SYNC)` 映射 `0x87A00000` 与 CPU0–2 RTOS 的物理端到端吞吐表现。
3. 真实 MT6630 Wi-Fi（AP/STA 双模式）下的 `wlan0/ap0` 网卡名探测与大文件（数 MB）连续传输稳定性。

> **首次真机冒烟建议**：刷机并开机后先保持「网络层总开关 = 关闭」确认原厂拍照/录像/休眠 100% 正常；随后开启原厂 Wi-Fi → 开启「网络层总开关」观察 UI 是否从「等待CPU3桥接...」跳转为真实 `IP:2222` → 依次执行 `status` → `get_file A:\S5_DK.LOG` → `send_file A:\TEST.TXT` → `reboot` 完成端到端闭环。

---

## 七、远程 SSH 高速 Debug 工作流（免拔卡、免重编）

为解决实机开发中“改代码 → 编译 → 拔 SD 卡 → 插电脑拷 `.s5p` → 插回重启 → 复现 → 再拔卡看日志”的低效闭环，`netssh.s5p`（[s5_ssh_debug.h](../plugins/netssh_inc/s5_ssh_debug.h)）与 PC 辅助 CLI（[tools/s5_ssh_dev.py](../tools/s5_ssh_dev.py)）提供五种远程调试加速器：

1. **零重编动态函数追踪（`trace_add / trace_list / trace_read / trace_del`）**：
   - 借助 DevKit 动态链式 Hook 引擎（自动受 49 红线防火墙 + DevKit 核内防递归保护），在线对最多 8 个原厂函数/调用点挂探针，**即使断开 SSH 后操作相机也会持续记录** `{时间戳, r0..r3, 返回值, LR}`（64 条环形记录），事后重连 `trace_read --clear` 读取，`trace_del all` 原子恢复原厂指令；关闭网络层总开关时亦会自动清理全部探针。
2. **Cheat-Engine 级机内 RAM 快照对比（`mem_snap / mem_diff --update`）**：
   - 机内保存最多 16 KiB 快照（如 `0x08CC0000 0x4000` 覆盖核心状态区），拨动相机旋钮/菜单后执行 `mem_diff --update` 秒级定位精确变化的字节偏移。
3. **机内高速特征扫描（`mem_find`）**：
   - 直接在 Cortex-A7 侧高速扫描最高 **4 MiB** 内存中的十六进制字节串或 ASCII 字符串（`str:MC801`），无需把几 MB 内存拖回 PC。
4. **内存变化监视点与实时 RPC（`watch_*` / `call` / `bootguard` / `mem_map`）**：
   - `watch_add` 在交互式 SSH 会话中以 ~50 Hz 持续抓拍瞬态内存变化；`call <0xTHUMB> [r0..r3]` 直接调用已核验的只读/查询类固件函数并测耗时（拦截复位/刷写类高危入口）；`bootguard` 查看/重置连续崩溃熔断计数；`mem_map` 随时速查全机身地址空间。
5. **PC 一键编推验重启（[tools/s5_ssh_dev.py](../tools/s5_ssh_dev.py)）**：
   ```bash
   # 一键编译 -> Wi-Fi 推送插件 -> 机内 SHA-256 校验 -> LCD 弹 Toast -> 安全冷重启（全程免拔 SD 卡）
   python tools/s5_ssh_dev.py --host 192.168.54.1 --password lumixs5 deploy lut17.s5p --build --beep --reboot

   # 交互式定位未知设置变量地址（引导式 mem_snap + mem_diff --update 循环）
   python tools/s5_ssh_dev.py --host 192.168.54.1 --password lumixs5 diff 0x08CC0000 0x4000

   # 秒拉实时环形日志 / 导出 128 KB 内存镜像
   python tools/s5_ssh_dev.py --host 192.168.54.1 --password lumixs5 logs
   python tools/s5_ssh_dev.py --host 192.168.54.1 --password lumixs5 dump 0x062E0000 0x20000 eep_adj.bin
   ```
