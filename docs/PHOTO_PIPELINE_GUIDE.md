# Lumix DC-S5 (V2.90) 照片处理管线与公共 SDK 指南

> **定位（照片处理领域唯一权威来源）**：系统沉淀 DC-S5 (`MC801` V2.90) 静态照片直出（CDU 硬件 JPEG 编码器 + Still DAG 串行化）、Live View 9³ 硬件 3D-LUT 与回放 AVIO 状态机、3 核 Cortex-A7 SMP uITRON 工作池，以及零额外开销公共 SDK 函数库（[`s5_photo_cdu.h`](../sdk/include/common/s5_photo_cdu.h) · [`s5_lv_lut.h`](../sdk/include/common/s5_lv_lut.h) · [`s5_smp_pool.h`](../sdk/include/common/s5_smp_pool.h)）的工程规范。  
> **文档路由**：总览见 [`README.md`](../README.md)，AI Agent 速查见 [`AGENTS.md`](../AGENTS.md)，核心铁律见 [`DEVKIT_ENGINEERING_GUIDE.md`](DEVKIT_ENGINEERING_GUIDE.md)。  
> **证据标注**：`[实机]` = DC-S5 V2.90 真机实测/日志；`[反汇编]` = 官方 `03_program.bin` ARMv7 反汇编；`[QEMU]` = Cortex-A7 仿真与宿主单元测试验证。

---

## 一、为什么采用「Plan-Once / Execute-Tight」零开销抽象

在 Cortex-A7 上处理 24MP（`6000×4000`）照片时，**像素热路径不能做逐像素或逐行回调封装**（间接跳转会打断 ARMv7-A NEON 流水线并触发寄存器溢写）。

Luminol 照片管线 SDK 采用 **三层纯内联头文件（Header-Only、Zero-FPU、Zero-libc、`-mno-unaligned-access` 安全）**，将「每帧 1 次的冷路径硬件协议」与「每像素的紧循环 NEON 算子」彻底分离：

| SDK 头文件 | 职责定位 | 硬件贴合与性能特征 |
| :--- | :--- | :--- |
| [`common/s5_photo_cdu.h`](../sdk/include/common/s5_photo_cdu.h) | Still DAG 串行化 + CDU 双通道锁 + MMU 映射 + 8 槽跨通道 LRU 精确一次切片规划 | 每帧仅执行一次规划，输出裸切片 `S5CduSlice`（直接携带 `y_va / c_va / h / ys / cs / dith_mul / dith_add`），像素循环 **0 次虚表/回调开销** |
| [`common/s5_lv_lut.h`](../sdk/include/common/s5_lv_lut.h) | Live View 9³ `0xBEEF` 硬件 3D-LUT 三钩状态机 + 抑制态延迟推送 + 回放 AVIO 抑制 | 仅在状态切换/VSync 触发；集成 `S5LvMockHw` 支持宿主白盒验证 |
| [`common/s5_smp_pool.h`](../sdk/include/common/s5_smp_pool.h) | Core 0/1/2 uITRON 绑核工作池 + `pri + 4` 降权 + Dekker 无死锁屏障 + 热卸载退出 | 传静态 `.bss` 栈跳过内核堆分配；16 行动态 work-stealing 粒度（24MP 仅 250 次分片），空闲 0% CPU |

---

## 二、DC-S5 照片处理管线 8 大实机深坑总录 `[实机][反汇编][QEMU]`

### 1. 静态拍照 DAG 与 MPF/拍后预览 Resizer 并发竞态 `[反汇编][实机]`
- **根因**：`03_program.bin` 两个静态拍照 DAG 构建点 **`0x065406CA` (`BL 0x0653F322`)** 与 **`0x065406A4` (`BL 0x0653FD8C`)** 会把读取**同一块物理 Main YUV**（`desc+0x08 == y_addr`）的 CDU 编码阶段（`kind == 4 / 5`）与 MPF/拍后预览 Resizer 阶段（`kind == 1`）同时派发，且两者之间**没有依赖边**。插件在 CDU Hook 中原地改写 Main YUV 时，并发运行的 Resizer 会读到半染或已染像素，生成的 `1920×1280` MPF / `1620×1080` 预览再进 CDU 时被**二次叠染（1.33×~2× LUT）**。
- **解法**：后置挂接上述两个 `BL` 调用点并调用 `s5_still_dag_serialize_cdu()`。该函数对共享同一 `y_addr` 的 `(CDU e, Resizer r)` 做传递闭包防环校验后，写入 `stage[e].dep_mask |= (1u << r)`，强制 Resizer 先读完 100% 原始未染 Main YUV，再启动 CDU 原地烘焙。

### 2. 纯 JPEG 模式隔行试压与 MCU-8 边界陷阱（底部 30% 灰边） `[实机][反汇编][QEMU]`
- **现象**：纯 JPEG（非 RAW+JPEG）拍照时，固件先以 `stride × k`（$k \in [2..8]$，24MP 典型 $k=3, \text{stride}=18048$）对同一缓冲做隔行码控估算，再全分辨率正式编码。
  - 若 Pass 1 与 Pass 2 重复烘焙同一行，会产生 3 行周期条纹、码流膨胀 2–3 倍撑爆缓冲，导致照片**底部 ~30% 被截断成纯灰色块**；
  - 若粗暴跳过 Pass 1，高反差/高颗粒插件会让码控低估熵并给出过高码率预算，同样可能撑爆缓冲。
- **固件级边界**：
  1. **MCU-8 上/下取整高度**：`0x0654B760` 按 `((full_h / k) + 7) & ~7` 向上对齐，`0x06541D46` 按 `(full_h / k) & ~7` 向下对齐；`s5_cdu_decimation_step()` 接受 `±16` 行容差，并在 Pass 2 自动补齐 Phase 0 尾部漏烤行。
  2. **紧凑 `Y|C` 布局钳位（`0x0654A778`）**：Pass 1 向上取整（如 `6000×1540` $k=3 \Rightarrow \text{est\_h}=520$）会越界踩入紧邻的 `c_va`；`s5_cdu_validate_and_map()` 自动将 `bake_h` 钳位在 `c_va` 之前（`514` 行），余下 Phase 0 尾行交由 Pass 2 补烤。
  3. **24MP 超大跨距**：`6000×4000` $k=3$ 跨距为 `18,048 B`（旧 `16,384 B` 上限会误拒），SDK 上限提高至 `S5_CDU_MAX_STRIDE = 65408`。
  4. **偶数步长（$k=2, 4$）2×2 Bayer 奇偶相位**：使用 `(row * sl->dith_mul + sl->dith_add) & 1`（`dith_mul = k & 1`, `dith_add = ph & 1`），保证 `k=2` 下 Pass 1（全偶数行）与 Pass 2（全奇数行）与单次全帧逐比特一致。
  5. **NV12 保护**：NV12 (`fmt_48 == 0`) 隔行抽稀无干净行映射，一律返回 `S5_CDU_ACT_SKIP_EST`，留待 Pass 2 整帧一次处理。

### 3. `param+0x58` 硬件码控位误判陷阱 `[反汇编]`
- 验证 `03_program.bin @ 0x0689011E..0x0689018A`：`cdu_jpeg_param+0x58` 是 CDU 硬件 Bit-19 码率上限开关，**在非估算的正式编码（如 `0x06890B54 case 2`）上也会置 1**。
- 仅 **`param+0x74 == 0xFFFFFFFF`**（无上限虚拟码流）唯一标识硬件码控估算 Pass。`s5_cdu_decode_raw()` 严格按 `max_bytes == 0xFFFFFFFFu` 判定 `hw_is_est`。

### 4. 双 CDU 通道与 `160×120` 缩略图插队竞态 `[实机][反汇编]`
- CH 0（`0x06890C2C`）与 CH 1（`0x063BE8D0`）两个 RTOS 任务各可排队多达 4 个 job（`0x06716660`），且 **`160×120` EXIF 缩略图经常在同通道的 Pass 1 与 Pass 2 之间插队**。
- **绝不可在缩略图或 `ERR_GEOM` 分支清空去重历史**。`s5_cdu_plan_pass()` 使用 **8 槽跨通道 LRU + `row0_fp` 4 点 FNV-1a 内容指纹 + `cfg_gen` + `baked_step`**，同时配合 `S5CduLock`（公平票据锁 + `yield_ms(1)`）串行保护，并对同缓冲区出现不同步长（如 `k=3` 后紧跟 `k=2`）返回 `S5_CDU_ACT_SKIP_EST` 保留原 `baked_step`。

### 5. MC801 MMU Bank 0/1 映射与局部改写 Cache 脏读 `[反汇编][实机]`
- 依据 `03_program.bin @ 0x06FF11B0`：
  - `0x06000000..0x3FFFFFFF`（Bank 0）走 Cached VA，需**按行/每 16 行条带**读前 `dcache_clean_inv`、写后 `dcache_clean`（切忌整帧 48 MB 一次刷洗抖动 L2）；
  - `0x40000000..0x7FFFFFFF`（Bank 1，低 VA 未映射）必须 `+0x80000000` 走 Uncached VA（`0xC0000000+`）。
- **局部改写指纹陷阱**：当插件在某次 Pass 中仅改写局部区域（例如纯水印模式 `!do_lut`）而未 invalidate 第 0 行时，采集烘焙后 `post_fp` **必须传 `do_inv = 1`**（合并单次 `dsb sy`），否则会读到旧 L1 Cache 行导致下一次重试误判。

### 6. Live View 9³ 监看三钩与 `0x08AA45B5` 抑制态 `[反汇编][实机]`
- 改变 ISO/快门/光圈/WB/模式拨盘（217 处调用）会通过 `0x0645CED6 -> 0x0645A9B2` 用 NVRAM 默认 0 覆写运行时 RAM `0x08CC576A/B/C`。
- 必须同时挂接 `0x066AE6EC` 内的 3 个 BL 调用点（**严禁 `hook_inline(0x066A07F4)`**）：
  - `0x066AE702` (`BL 0x066A2034`, HLG 门控)
  - `0x066AE7C4` (`BL 0x066A07F4`, V-Log 门控)
  - `0x066AE7DC` (`BL 0x066AE6BC`, 唯一 `lv_lut_apply` 调用点)
- 当 `[0x08AA45B5] != 0`（`0x066B40B6` 抑制 AVIO 更新）时，`s5_lv_lut.h` 通过 `pending_dirty` / `pending_disable` 状态机延迟推送，绝不把 `0x08A9D471` 卡在 1，并在关闭路径绝不预先清零 `ADDR_LCD_VA_TYPE` / `ADDR_HDMI_VA_TYPE`。

### 7. 回放 / 拍后回顾双层 LUT 与缩放 AVIO 卡顿 `[实机][反汇编]`
- 在回放 / Auto Review HOLD（`[0x08AA0CA7] == 2`）下，若 Slot 1 残留自定义 `0xBEEF` 或放任原厂 AVIO V-Log View Assist 开启，会对已经直出烘焙的 JPEG 再叠一层硬件 LUT，且在回放放大/缩小时触发 AVIO 3D-LUT 反复 ON/OFF 抖动。
- `s5_lv_lut_on_apply()` 在 `disp_mode == 2` 时强制恢复原厂 Slot 1 指针；当插件启用了直出烘焙（`suppress_playback_va != 0`）时，将回放调用参数压制为 `(0, 0, 0)`。

### 8. SMP 多核工作线程优先级避让 `[实机]`
- 连拍后 Core 1/2 后台烘焙若与主拍照任务同优先级，会抢占 GUI 刷新与回放缩放任务。
- `s5_smp_pool_init(..., pri_delta=4u)` 自动将工作线程设为 `pri + 4`（uITRON 数值越大优先级越低），保证相机空闲时跑满 3 核，有交互操作时即时让权。

---

## 三、空间滤波、颗粒、锐化与水印的跨 Pass 处理范式

| 图像算子类型 | Pass 1（抽稀估算）策略 | Pass 2（剩余行相）策略 |
| :--- | :--- | :--- |
| **逐像素 3D-LUT + 2×2 Bayer** | 正常烘焙 Phase 0（`dith_mul = k & 1, dith_add = 0`），让码控看到真实调色熵 | 遍历 `plan.slices[0..slice_count-1]` 烘焙其余行相与 Phase 0 尾行，每物理行**严格处理一次** |
| **全局线性光学场（柔焦 / Halation）** | 用 `plan.phys_h = bake_h * k` 保持 35mm 全画幅物理尺度，从 Pass 1 **未调色原始抽稀行**提取并求解光学场缓存 | 直接复用 Pass 1 缓存，按 `phys_row = sl->phys_row0 + row * sl->phys_step` 注入；若缓存被连拍冲掉，从**未调色的 `slices[0]`**重算 |
| **胶片颗粒 / 扫描仪 USM** | 正常叠加并保存本帧 `seed_base` | 复用同一 `seed_base` 与 `phys_row` |
| **几何叠加层（日期水印 / 画框）** | **跳过**（仅当 `!raw.decimated` 时绘制）：估算视图纵向抽稀会压扁几何形状 | 仅在 Pass 2 全帧一次性绘制，且 `need_inv = (!do_lut \|\| plan.skip_step > 1u)`、`post_fp` 取 `do_inv = do_lut ? 0 : 1` |

---

## 四、公共 SDK 快速接入模板

```c
#include "s5_plugin_abi.h"
#include "common/s5_photo_cdu.h"
#include "common/s5_lv_lut.h"
#include "common/s5_smp_pool.h"

static const S5CoreApi *s_api;
static S5CduLock        s_cdu_lock;
static S5CduTracker     s_cdu_tracker;
static S5CduRawInfo     s_cdu_raw;    /* 放 static .bss（受 s_cdu_lock 保护），保持 RTOS 栈 <= 512 B */
static S5CduFrame       s_cdu_fr;
static S5CduPlan        s_cdu_plan;
static S5LvLutState     s_lv;
static S5SmpPool        s_smp __attribute__((aligned(64)));
static uint32_t         s_w_stk[2][1024] __attribute__((aligned(64)));
static uint16_t         s_beef_act[S5_LV_BEEF9_WORDS] __attribute__((aligned(64)));
static uint32_t         s_cfg_gen = 1u;

static uint32_t my_fp_cb(void *ctx, int do_inv) {
    const S5CduFrame *fr = (const S5CduFrame *)ctx;
    return s5_cdu_sample_row0_fp(s_api, fr->y_va, fr->c_va, fr->raw.w,
                                 fr->y_cached, fr->c_cached, do_inv);
}

static void my_cdu_process(void *param) {
    s5_cdu_decode_raw(param, &s_cdu_raw);

    if (s5_cdu_validate_and_map(&s_cdu_raw, 1024u, 512u, &s_cdu_fr) != S5_CDU_MAP_OK)
        return;

    s5_cdu_plan_pass(&s_cdu_tracker, &s_cdu_fr, s_cfg_gen, /*allow_decimated_nv16=*/1,
                     my_fp_cb, &s_cdu_fr, &s_cdu_plan);
    if (s_cdu_plan.action == S5_CDU_ACT_SKIP_DUP ||
        s_cdu_plan.action == S5_CDU_ACT_SKIP_EST)
        return;

    for (uint32_t i = 0u; i < s_cdu_plan.slice_count; ++i) {
        const S5CduSlice *sl = &s_cdu_plan.slices[i];
        /* 用 s5_smp_pool_run(&s_smp, 1, sl->h, 16u, 64u, ...) 驱动 NEON 紧循环 */
        my_process_slice(sl, &s_cdu_fr, s_cdu_plan.phys_h);
    }

    uint32_t post_fp = s5_cdu_sample_row0_fp(s_api, s_cdu_fr.y_va, s_cdu_fr.c_va, s_cdu_raw.w,
                                             s_cdu_fr.y_cached, s_cdu_fr.c_cached, 0);
    s5_cdu_commit_pass(&s_cdu_tracker, &s_cdu_fr, &s_cdu_plan, s_cfg_gen, post_fp);
}
```
