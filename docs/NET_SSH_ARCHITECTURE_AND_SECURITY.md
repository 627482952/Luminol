# LumiMod DC-S5 (MC801 V2.9) 跨核 Wi-Fi / 蓝牙（`s5_net` + `s5_bt`）与手写 SSH-2.0 插件技术与安全白皮书

> **适用机型与基线**：Panasonic Lumix DC-S5（`MC801` / `V2.9`），基准底包 `S5___V29_DEVKIT_BASE.bin` → 网络与蓝牙扩展底包 [S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin)（`SHA-256: 51d2cc00e2e6d76fe424ee5163900870d23e1b8ba480d528e6bd56c5ea794ac5`，`CRC32: 0x7B4BF4CF`）。  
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

### 2.4 其他插件如何复用 `s5_net` 通用网络层（TCP + UDP / KCP 就绪）

任意 `.s5p` 插件均可直接通过 `S5CoreApi` 复用同一跨核 TCP 与 UDP 数据报栈（**底包已一次性内置 `sendto`/`recvfrom`，未来接入 KCP、低延迟图传、局域网广播发现或 NTP 对时无需再刷固件**）：

- **TCP 接口**：`net_tcp_listen / unlisten / connect / send / close`
- **UDP 数据报接口（KCP 友好）**：`net_udp_open(local_port, flags, on_event, ctx)`（最多 4 路并发，`local_port=0` 分配临时端口，支持 `S5_NET_UDP_FLAG_REUSEADDR | S5_NET_UDP_FLAG_BROADCAST`）、`net_udp_sendto(uid, peer_ip_be, peer_port, data, len)`（单报最高 **4,088 B**，完整覆盖 1,472 B 标准 Wi-Fi MTU 且零拷贝直写 TX 环，严格保留数据报边界）、`net_udp_close(uid)`。
- **内置 ~50 Hz 驱动节拍**：所有活跃 UDP Socket 在每次 `s5_net_poll()` 自动收到 `S5_NET_EV_TICK` 回调，未来 KCP 插件可直接在该事件中驱动 `ikcp_update(kcp, now_ms)`，无需额外观测/挂钩定时器。

```c
#include "s5_plugin_abi.h"

static const S5CoreApi *s_api = 0;

/* 示例：在 .s5p 插件中基于 s5_net UDP 挂载 KCP 或自定义低延迟协议 */
static void on_udp_ev(void *ctx, int32_t uid, uint32_t ev,
                      uint32_t peer_ip_be, uint16_t peer_port,
                      const uint8_t *data, uint32_t len) {
    (void)ctx;
    if (ev == S5_NET_EV_UDP_RECV) {
        /* 收到完整 UDP 数据报（含对端 IP/端口），可直接喂给 ikcp_input() 或回包 */
        (void)s_api->net_udp_sendto(uid, peer_ip_be, peer_port, data, len);
    } else if (ev == S5_NET_EV_TICK) {
        /* 周期性 ~50Hz 节拍：驱动 ikcp_update(kcp, tick_ms) */
    }
}

/* 开启网络层后打开 UDP 端口（port=0 则使用系统临时端口）： */
if (s_api->net_is_enabled()) {
    int32_t uid = s_api->net_udp_open(2223u,
        S5_NET_UDP_FLAG_REUSEADDR | S5_NET_UDP_FLAG_BROADCAST, on_udp_ev, 0);
    /* 也可使用 TCP：int32_t lid = s_api->net_tcp_listen(8080, 0, on_tcp_ev, 0); */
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
| [out/S5___V29_DEVKIT_NET.bin](../out/S5___V29_DEVKIT_NET.bin) | `90,238,464 B`，`CRC32=0x7B4BF4CF`，`SHA-256=51d2cc00...94ac5`；46/48 分区与官方 0B 差异；`[30] rootfs1` `2,551,808 / 3,145,728 B`（余 `593,920 B`），精确 `+2` 文件 | `safe-updater --strict --allow-partition rootfs1`: **`SAFE TO FLASH` (FAIL=0, WARN=0)** |
| [build/s5netd](../build/s5netd) | **15,720 B** 静态零 glibc ARMv7 ELF（`e_flags=0x05000200`，支持 TCP + UDP + **方案 A 固定槽位零拷贝池** + `/dev/stpbt` 蓝牙 HCI H4 直通与 BLE/Classic 解析） | 0 VFP/NEON，0 Thumb，24 个 ARM EABI 系统调用核验通过 |
| [out/S5_DK.BIN](../out/S5_DK.BIN) | `payload=573,440 B`，`bss=473,476 B`，`total=1,046,916 / 1,048,576 B`（余 `1,660 B`），字库 `536,204 B`（+0 B） | `Zero-FPU=OK`（`$t/$a/$d` 精确审计），`Zero-ARM-BLX=OK`，`max_stack=504 B` |
| [out/mods/netssh.s5p](../out/mods/netssh.s5p) | `file=48,672 B`（`payload=45,616 B`，`bss=55,056 B`，`relocs=756`，含全部 41 条指令 + `udp_echo` 零拷贝路径 + 384 KiB SHM 防火墙） | `Zero-FPU=OK`，`Zero-ARM-BLX=OK`，`max_stack=504 B`（< 1024 B），FAT32 8.3 门禁通过 |
| [out/mods/btscan.s5p](../out/mods/btscan.s5p) | `file=2,752 B`（`payload=2,400 B`，`bss=1,080 B`，`relocs=80`，独立 Luminol「蓝牙发现」标签页 + 24 设备 RSSI 去重缓存 + BLE 广播） | `Zero-FPU=OK`，`Zero-ARM-BLX=OK`，`max_stack=616 B`（< 1024 B），FAT32 8.3 门禁通过 |

### 5.2 自动化与对抗测试结果

1. **Tier 1 宿主机单测（`host_mock_test.exe`）**：Hook 引擎 + UI + KV A/B + `s5_net` 零开销/TCP/UDP + **`s5_bt` 双监听器回调/扫描/广播/HCI 收发** + **方案 A 零拷贝池 TX/RX/异步 retain-release** + 流式 8.3 FS —— **PASS**。
2. **RFC 密码学向量测试**：SHA-256 / SHA-512 / Poly1305 / X25519 / Ed25519 —— **11/11 PASS**。
3. **对抗性 SSH 安全回归套件（`test_netssh_host.exe` + 攻击探针 + 真实 `ssh.exe`）**：非法 Banner 拦截 + `0xFFFFFFFC` 整数溢出包拦截 + 全零低阶 X25519 点拦截 + 攻击后正常 OpenSSH `status` 登录 —— **ALL PASS**。
4. **L2 全套真实 Cortex-A7 QEMU 回归（`run_qemu_suite.py --tier l2 --firmware out/S5___V29_DEVKIT_NET.bin`）**：
   - `core`：**14/14 PASS**
   - `neon`：**15/15 PASS**
   - `vpatch`：**7/7 PASS**
   - `lut17`：**6/6 PASS**
   - `sfx`：**5/5 PASS**
   - `netssh`：**6/6 PASS**（零开销关闭验证 + OpenVG 渲染 [netssh_ui_off.png](../out/netssh_ui_off.png) / [netssh_ui_on.png](../out/netssh_ui_on.png) + 真实 `ssh.exe` `get_file`/`send_file` 逐字节一致 + FAT32 8.3 拦截 + 扩展指令全链路 + Test 4C 高速远程 Debug + **Test 4D 方案 A 零拷贝池 + UDP/KCP**（`11B/1400B MTU` High-VA ↔ Cached Low-VA 零拷贝收发逐字节一致 + 槽位自动回收 + 384 KiB SHM 防火墙拦截）+ Test 4E 一等蓝牙层 + 安全冷重启 + **`[lut17, v_patch, netssh, btscan]` 四插件共存** `trace='VNB'`、`arena=313,536/389,120 B`）。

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

---

## 八、一等公民蓝牙直通层（`s5_bt`）与蓝牙发现插件（`btscan.s5p`）

在复用同一套 `0x87A00000` 跨核共享内存与 `s5netd` 守护进程的基础上，DevKit 提供轻量级、插件一等公民的 **MT6630 `/dev/stpbt` HCI H4 蓝牙直通层**（[s5_bt_abi.h](../sdk/include/s5_bt_abi.h) + [s5netd_bt.h](../linux/s5netd_bt.h)），在不触碰松下闭源 `mtkbt`（BlueAngel）的前提下支持 **BLE 发现、经典蓝牙 Inquiry 发现、BLE 广播以及原始 HCI H4 透传**，并在关闭时严格零开销。

### 8.1 MT6630 蓝牙栈原厂逆向实证 `[反汇编]`

| 硬件/驱动层 | 逆向实证结果 |
| :--- | :--- |
| **`mtk_stp_bt.ko` 设备节点** | `BT_open`（`0x4CC`）在打开 `/dev/stpbt`（`c 192,0`，`flags=0x902 = O_RDWR | O_NOCTTY | O_NONBLOCK`）时自动调用 `mtk_wcn_wmt_func_on(WMTDRV_TYPE_BT)` 上电蓝牙核；`BT_close`（`0x410`）自动 `mtk_wcn_wmt_func_off()` 下电；`BT_poll`（`0x40`）完整支持 `poll()` 事件等待。 |
| **`libbtdrv.so` 初始化序列** | `0x416B5658` 打开 `/dev/stpbt (0x902)`；MT6630 初始化表 `bt_init_script_6630`（`0x416C76A4`）仅含唯一厂商命令 `0x416B4B28`：**OpCode `0xFC79`**，参数 `6 B = {06, 05, 07, 03, 40, 1F}`。随后标准 `HCI_Reset (0x0C03)`、`Set_Event_Mask (0x0C01)`、`LE_Set_Event_Mask (0x2001)` 与 `Read_BD_ADDR (0x1009)` 即可进入可用状态。 |
| **与原厂蓝牙/Wi-Fi 互斥关系** | `/dev/stpbt` 与原厂 BlueAngel 守护进程 `mtkbt` 互斥，开启 `s5_bt` 前需在原厂菜单保持「蓝牙 = 关闭」（否则 `open("/dev/stpbt")` 返回 `EBUSY` 并透传至 `S5BtStatus.last_errno`）；底层 WMT SDIO 总线与 `wlan_gen3` 共享，可在开启原厂 Wi-Fi 期间同时按需打开 `/dev/stpbt`。 |

### 8.2 跨核协议与架构职责划分

为守住 `S5_DK.BIN` 1 MiB 预算（实际仅增 **952 B**），所有 HCI 组包、H4 分帧重组（`0x04` Event / `0x02` ACL）、BLE Advertising Report（`0x3E/02`）AD 结构解析与经典蓝牙 EIR（`0x2F`）/ Inquiry RSSI（`0x22`）Local Name 提取均下沉至 CPU3 Linux [linux/s5netd_bt.h](../linux/s5netd_bt.h)（`rootfs1` 剩余 `598 KiB`）：

- **RTOS → Linux 消息**：`BT_CTRL (0x0020)`（开关与 `S5_BT_FLAG_FORCE_WMT`）、`BT_HCI_TX (0x0021)`（原始 H4 发送）、`BT_SCAN_CFG (0x0022)`（BLE / Classic / Dual 扫描参数）、`BT_ADV_CFG (0x0023)`（BLE 广播开关/间隔/设备名）。
- **Linux → RTOS 消息**：`BT_STATUS (0x8020)`（状态、本机 6B BD_ADDR、`last_errno`、TX/RX/发现计数）、`BT_HCI_RX (0x8021)`（原始 H4 事件/ACL 透传）、`BT_ADV_EV (0x8022)`（已解析的 `S5BtAdvReport`：地址、类型、RSSI、设备名、原始 AD 载荷）。
- **多插件并发订阅**：`S5CoreApi` 暴露 9 个一等接口（`bt_set_enabled / bt_get_status / bt_register_cb / bt_unregister_cb / bt_hci_send / bt_scan_start / bt_scan_stop / bt_adv_start / bt_adv_stop`），核心层维护 4 路并发监听器，`btscan.s5p`、`netssh.s5p` 与未来自定义 BLE 遥控/GPS/快门线插件可同时订阅并操作蓝牙。

```c
#include "s5_plugin_abi.h"

static const S5CoreApi *s_api = 0;

static void on_bt_ev(void *ctx, uint32_t ev, const void *data, uint32_t len) {
    (void)ctx;
    if (ev == S5_BT_EV_ADV && len >= sizeof(S5BtAdvReport)) {
        const S5BtAdvReport *r = (const S5BtAdvReport *)data;
        /* r->addr[6], r->rssi, r->name[], r->transport (BLE/Classic) */
    } else if (ev == S5_BT_EV_HCI_RX) {
        /* 收到完整原始 HCI H4 报文 (data[0] = 0x04 Event / 0x02 ACL) */
    }
}

/* 任意 .s5p 插件内直接开启蓝牙并启动 BLE + Classic 双模发现： */
int32_t handle = s_api->bt_register_cb(on_bt_ev, 0);
if (s_api->net_is_enabled()) {
    s_api->bt_set_enabled(1, 0);
    S5BtScanCfg cfg = { S5_BT_SCAN_DUAL, 0, 1, 96, 48, 8 }; /* active scan */
    s_api->bt_scan_start(&cfg);
}
```

### 8.3 配套插件与远程 SSH 蓝牙指令

1. **机内 UI 插件 [plugins/btscan.c](../plugins/btscan.c) → `A:\MODS\btscan.s5p`（2,752 B）**：
   - 在 Luminol 控制中心新增一级标签页 **「蓝牙发现」**（纯 GB2312 L1 + ASCII，**0 B 字库增量**）。
   - 提供蓝牙开关、扫描模式（`BLE / 经典 / 双模`）、开始/停止扫描、开启机身 BLE 广播（`LumiMod-S5`）、实时状态、最多 24 台设备 RSSI 去重缓存（UI 实时展示信号最强的前 3 台设备）与清空列表操作。
2. **远程 SSH 蓝牙调试命令（[plugins/netssh_inc/s5_ssh_bt.h](../plugins/netssh_inc/s5_ssh_bt.h)）**：
   - `bt_on [wmt]` / `bt_off` / `bt_status`：开关 `/dev/stpbt` 桥接（加 `wmt` 参数可在未开原厂 Wi-Fi 时主动触发 `/etc/init.d/netdevstart` 初始化 WMT）并查询本机 BD_ADDR 与状态。
   - `bt_scan <start|stop|list|clear> [ble|classic|dual]`：启动/停止发现，按 RSSI 查看附近 BLE 与经典蓝牙设备清单。
   - `bt_adv <start [name]|stop>`：让 S5 作为 BLE 外设向手机/电脑广播自定义设备名（默认 `LumiMod-S5`）。
   - `bt_hci <hex>` / `bt_hci_log [--clear]`：直接向 MT6630 发送任意原始 HCI H4 命令并抓取最近 16 条 HCI 事件/ACL 报文，用于快速调试 BLE GATT/连接或自定义遥控协议。

### 8.4 蓝牙层真机验证边界 `[实机待测]`

1. 真实 MT6630 在原厂蓝牙关闭、原厂 Wi-Fi 开启（以及仅凭 `bt_on wmt` 拉起 WMT）两种场景下 `open("/dev/stpbt", 0x902)` 与 `0xFC79` + `HCI_Reset` 的握手耗时与返回码。
2. 真实 2.4 GHz 共存环境下 MT6630 同时承载 Wi-Fi SSH + BLE 扫描/广播时的射频共存与吞吐稳定性。

---

## 九、跨核零拷贝网络层设计（方案 A 已实现 / 方案 B 可选演进）

原厂 CPU3 运行 **Linux 3.18.18**（不支持 Linux 4.14+ `MSG_ZEROCOPY` 或 4.18+ `AF_XDP`），因此不魔改 `29_zimage.bin` 内核时，用户态 `send/sendto/recv/recvfrom` 跨入内核 `sk_buff` 的 **1 次 CPU3 缓存内拷贝**属于硬边界；但原本跨核链路上的其余 **2～3 次非缓存字节环拷贝**完全可以彻底消除。

### 9.1 已落地：方案 A — 固定槽位零拷贝池（`S5_NET_ZC`） `[QEMU][Host]`

将共享内存窗口从 128 KiB 扩展至 **384 KiB（`0x87A00000..0x87A5FFFF`，仍完全位于 `07_postboot3` 5.17 MiB 纯净空洞内，0 B 占用 `S5_DK.BIN` 与 `plugin_arena`）**：

| 偏移范围 | 物理 / High-VA（CPU3 非缓存） | Cached Low-VA（CPU0 高速缓存） | 用途 |
| :--- | :---: | :---: | :--- |
| `+0x00000..0x00FFF` (4 KiB) | `0x87A00000` | — | `S5NetShmHdr`（含 `zc_tx_owner[64]`、`zc_rx_owner[64]`、`zc_tx_pkts`、`zc_rx_pkts`） |
| `+0x01000..0x01FFF` (4 KiB) | `0x87A01000` | — | 控制帧 / 蓝牙 / 兼容字节环暂存区 |
| `+0x02000..0x0FFFF` (56 KiB) | `0x87A02000` | — | TX 描述符与控制环（`S5_NET_MSG_ZC_TX = 0x0030`，每包仅 16 B 描述符） |
| `+0x10000..0x1FFFF` (64 KiB) | `0x87A10000` | — | RX 描述符与控制环（`S5_NET_MSG_ZC_RX = 0x8030`，每包仅 16 B 描述符） |
| **`+0x20000..0x3FFFF` (128 KiB)** | **`0x87A20000`** | **`0x07A20000`** | **TX 零拷贝池：`64 × 2048 B` 固定槽位**（单槽覆盖 1472 B Wi-Fi MTU / KCP / SSH 包） |
| **`+0x40000..0x5FFFF` (128 KiB)** | **`0x87A40000`** | **`0x07A40000`** | **RX 零拷贝池：`64 × 2048 B` 固定槽位**（CPU3 `read/recvfrom` 直写槽位） |

- **严格 SPSC 单字节所有权状态机（零跨核原子争用）**：
  - `0 (FREE)` → 生产者占用 `1 (PRODUCER)` → 推送 16 B `S5NetZcDesc` 入环 `2 (INFLIGHT)` → 消费者处理完归零 `0 (FREE)`。
  - **严格顺序保持**：`S5_NET_MSG_ZC_TX` / `S5_NET_MSG_ZC_RX` 复用现有 FIFO 环，与 `CLOSE_CONN`、`UDP_CLOSE` 严格保序，不存在乱序竞态。
- **缓存一致性与高速访问**：
  - **TX**：插件通过 `net_zc_tx_alloc(&slot)` 直接拿到 **Cached Low-VA（`0x07A2xxxx`）**，在 L1/L2 Cache 满速原地组包（如 KCP 帧或 ChaCha20 加密），调用 `net_zc_tx_send_tcp / net_zc_tx_send_udp` 时仅做一次 `s5_dcache_clean()` + 16 B 描述符入环；CPU3 `s5netd` 直接把 `0x87A2xxxx` 传入 `sys_send/sys_sendto` 并释放槽位。
  - **RX**：CPU3 `s5netd` 自动优先将所有 TCP/UDP 入包通过 `sys_read/sys_recvfrom` **直接读入 `0x87A4xxxx` 空闲槽**并仅推 16 B 描述符；RTOS `s5_net_poll()` 对 `0x07A4xxxx` 执行 `s5_dcache_clean_inv()` 后直接把指针交给插件回调（**0 字节暂存拷贝**）。回调返回后默认自动回收槽位；若插件需要异步持有（如 KCP 重排队列），可在回调内调用 `int slot = api->net_zc_rx_retain(buf)`，用完再调用 `api->net_zc_rx_release(slot)`。
- **零拷贝插件接入示例（如未来 KCP 协议）**：
  ```c
  /* KCP output 回调：原地填槽 -> 零跨核拷贝直发 UDP */
  static int kcp_output_zc(const char *buf, int len, ikcpcb *kcp, void *user) {
      KcpCtx *c = (KcpCtx *)user;
      if (len <= (int)S5_NET_ZC_SLOT_SIZE) {
          int32_t slot = -1;
          void *dst = s_api->net_zc_tx_alloc(&slot);
          if (dst && slot >= 0) {
              memcpy(dst, buf, (uint32_t)len); /* 或直接让上层原地编码至 dst */
              if (s_api->net_zc_tx_send_udp(slot, c->udp_id, c->peer_ip, c->peer_port, (uint32_t)len) >= 0)
                  return 0;
              s_api->net_zc_tx_free(slot);
          }
      }
      return s_api->net_udp_sendto(c->udp_id, c->peer_ip, c->peer_port, buf, (uint32_t)len);
  }
  ```

### 9.2 可选演进：方案 B — 物理地址直发大块零拷贝（`S5_NET_MSG_SEND_PHYS`） `[设计规划]`

当未来需要向外部高速连续推流**大块内存**（如 CDU 硬件编码直出的 200 KiB～1 MiB Live View JPEG、OSD 帧缓冲 `0x0DA0A800` 或大文件 DMA 块）时，可在方案 A 之上追加 **物理地址直发零拷贝**，使 RTOS 连 2 KiB 槽位都不必拷贝（CPU0 侧数据搬运开销降至 ≈0%）：

1. **扩展协议描述符（24 B，沿用现有 TX/RX 环保序）**：
   - `S5_NET_MSG_SEND_PHYS (0x0031u)`（RTOS → Linux）：
     ```c
     typedef struct {
         uint32_t phys_addr;    /* Bank-0/Bank-1 物理地址（需 32B 对齐） */
         uint32_t len;          /* 1..2,097,152 B（最高 2 MiB 单次直发） */
         uint32_t token;        /* 异步完成凭证，原样回传于 SEND_PHYS_DONE */
         uint32_t peer_ipv4_be; /* UDP 目标 IP（TCP 为 0） */
         uint16_t peer_port;    /* UDP 目标端口（TCP 为 0） */
         uint16_t chunk_mtu;    /* UDP 自动分片大小（如 1440 B）；TCP 忽略 */
         uint8_t  proto;        /* S5_NET_ZC_PROTO_TCP / S5_NET_ZC_PROTO_UDP */
         uint8_t  flags;        /* bit0: 附加 8B 分片头 {token, offset} 供图传重组 */
         uint16_t reserved;
     } S5NetSendPhysDesc;
     ```
   - `S5_NET_MSG_SEND_PHYS_DONE (0x8031u)`（Linux → RTOS）：回传 `{ uint32_t token; int32_t bytes_sent_or_err; }`，通知 RTOS 该物理帧缓冲可安全复用或释放。
2. **安全边界与实现约束**：
   - **严格物理地址白名单**：`s5netd` 仅允许映射安全 DRAM 区域（如 RTOS 图像/缓冲 Bank-0 `0x08A67000..0x3FFFFFFF` 与 Bank-1 `0x40000000..0x7FFFFFFF`），**硬拒绝** bootloader、`eep_*` 校准镜像（`0x062A0000..0x0633FFFF`）、CPU3 Linux RAM（`0x80200000..0x83DFFFFF`）与 MMIO（`0x70000000..0x7FFFFFFF`）。
   - **缓存与生命周期纪律**：RTOS 提交前对 `[low_va, low_va + len)` 调用 `s5_dcache_clean()` 并锁定帧缓冲，直到收到 `SEND_PHYS_DONE` 才允许 ISP/CDU 覆写；CPU3 `s5netd` 临时 `mmap2(/dev/mem, O_RDONLY | O_SYNC)` 按页对齐窗口，循环 `sys_send` / 按 `chunk_mtu` 切片 `sys_sendto` 后立即 `munmap` 并回发完成事件。
   - **适用触发时机**：待实际开发无线图传/高帧率流媒体插件时再行合入 `s5netd`（增量约 ~1.2 KB，不影响现有方案 A ABI 与零开销承诺）。
