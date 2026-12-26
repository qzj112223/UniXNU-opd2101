# OPD2101 硬件基线与证据

> 目标板：OPPO Pad 1，型号 **OPD2101**，项目号 **OP5223**，中国区 Wi-Fi，骁龙 870（SM8250-AC），**8 GB + 256 GB**，Bootloader 已解锁。
> 目标系统：**iPadOS 17.7.11（21H461，arm64）**，UniXNU Format 2，4 KiB CPU 页。
> 本页记录官方包静态解析结果与在解锁实机上完成的只读测量；**不代表**已用 UniXNU 实机启动，也不代表已有可刷写镜像。实机采集摘要见 [`device-measurements.md`](device-measurements.md)。

## 1. 证据来源与可复现性

### 1.1 官方 OTA/系统包

- 本地目录：`D:\mCloudDownload\14.1801`
- 包类型：官方 ColorOS 14 / Android 14 OTA（`post-sdk-level=34`），**不是** EDL 线刷包。
- 版本：`OPD2101_14.0.0.1801(CN01)`；构建串 `OPD2101_11.H_3110_202503171646`。
- OTA metadata：`pre-device=OP5223`，`oplus_project_numbers=21027`。
- `boot.img`：167,772,160 B，SHA-256 `c465d140e69d1ef5b0010168c41fbfd11a08037bb5a29f013a0175b660a64253`。
- `firmware-update\dtbo.img`：25,165,824 B，SHA-256 `bc02420d69f070c32689bd30855aae402479ef5b3bd8f0d9d6cea2a326fa4e63`。

> 注意：工作区里 `D:\aiam\opd2101` 的旧 `parse_boot.py` 对 boot v2 header 字段偏移有误，早期解出的 kernel 版本与数据不可使用。已由新工具重新解包并纠正。

### 1.2 当前仓库工具与未入库证据

原始解包与 DTS 位于仓库外的工作区 `D:\macos\porting\opd2101\evidence\a14_1801\`，不进入 Git。可使用仓库内 `tools/` 复现：

```powershell
python tools/unpack_bootimg.py D:\mCloudDownload\14.1801\boot.img D:\macos\porting\opd2101\evidence\a14_1801\boot_unpacked
python tools/dtbo_tool.py D:\mCloudDownload\14.1801\firmware-update\dtbo.img --out D:\macos\porting\opd2101\evidence\a14_1801\dtbo --dts
python tools/fdt_bundle.py D:\macos\porting\opd2101\evidence\a14_1801\boot_unpacked\dtb.bin --out D:\macos\porting\opd2101\evidence\a14_1801\boot_dtb --dts 36 --dts 37 --dts 38
```

关键文件：

| 文件 | 内容 |
| --- | --- |
| `boot_unpacked\boot_info.json` | 完整 boot header、页大小、各段 sha256、AVB footer 信息 |
| `boot_unpacked\kernel.bin` | 未压缩 arm64 Image，51,693,584 B，SHA-256 `1e92084437d1df2ca581d276b1a8f11882872b9d653cec08632d34d3608be237` |
| `boot_unpacked\ramdisk.bin` | 1,014,759 B gzip ramdisk |
| `boot_unpacked\dtb.bin` | 28,358,721 B，实际为 55 个拼接 FDT |
| `boot_dtb\dtb_36.dts` / `37` / `38` | OP5223 对应的 kona v2.1 / v2 / v1 基座 DTB |
| `dtbo\dtbo_31_id00000000_rev0.dts` | OP5223 overlay（`board-id <0x10008 0>`） |
| `kernel_analysis\kconfig.txt` | 从官方内核 IKCONFIG 解出的 6,687 行配置 |

### 1.3 官方内核版本

正确解包得到的版本串：

```text
Linux version 4.19.157-perf+ (root@kvm-slave-build-s-vendor-04671300) (clang version 10.0.7 for Android NDK, GNU ld ...) #1 SMP PREEMPT Wed Mar 12 19:47:00 CST 2025
```

该 Android 内核只用于提取硬件常量、驱动初始化顺序与寄存器/时钟/regulator 参考，**不会成为 iPadOS XNU 的输入**。

### 1.4 实机只读采集状态

- 设备通过 ADB 连接（USB `VID_22D9&PID_2769`），采集时处于 Android 系统而非 Fastboot；通过设备内置 **KernelSU** 的 `su -c` 只读读取 `/proc/iomem`、`/proc/cmdline`、`/sys/firmware/fdt`、块设备与 sysfs。
- 当前系统实际为 `OPD2101_16.0.10.600_OrenjiNeko(CN01)`（Android 16），内核 `4.19.325-BakaKernelOPlusLTS-OrenjiNeko+`，SELinux `Enforcing`，`ro.boot.vbmeta.device_state=unlocked`、`verifiedbootstate=orange`，无 `ro.boot.slot_suffix`。它**不是**官方 ColorOS 14 原厂运行态。
- 原始证据位于仓库外 `D:\macos\porting\opd2101\evidence\device\root\`（FDT、cmdline、iomem、GPT 前部扇区、sysfs 枚举、固件哈希等）。不提交原始二进制/序列号等敏感证据。
- 限制：`/proc/iomem`、dmesg 与动态分配区间受当前自定义内核和运行中系统影响；`/sys/fs/pstore` 为空，dmesg 仅余环缓冲后段（约 287,625 s 之后）；尚未采集 Fastboot `getvar all`，也未读取 UEFI GOP。

## 2. 平台与内存

### 2.1 CPU / 中断 / 定时器

- 8 核：`cpu@0..300` 4× Cortex-A55；`cpu@400..700` 4× Cortex-A77（kona 设计为 3 Gold + 1 Prime）。
- `enable-method = "psci"`，PSCI method `smc`。
- 架构 timer/timebase：`19,200,000 Hz`。
- GICv3：distributor `0x17a00000`，redistributor `0x17a60000`；基础 frame 约定与 `soc:dts/sm8250.dtsi` 一致。
- EPSS CPUfreq：compatible `qcom,cpufreq-hw-epss`，三个域寄存器 `0x18591000`、`0x18592000`、`0x18593000`。
- 实机 `/sys/devices/soc0/`：`chip_name=SM8250`、`machine=SM8250_AC`、`revision=2.1`、`raw_id=195`、`soc_id=356 (0x164)`、`chip_family=0x5d`、`nproduct_id=0x412`、`nmodem_supported=0`、`image_variant=OPD2101-user`；live FDT `qcom,msm-id = <0x164 0x20001>`、`qcom,board-id = <0x10008 0x0>`、`oplus,dtsi_no = <0x5223>`。
- 电源域/调度拓扑须在合并后的 DTS 中再次核对；不要在 Stage 1 直接复制另一个板子的 cpufreq 表。

### 2.2 内存与保留区

- 机型：本机为 **8 GB RAM + 256 GB UFS**（用户确认并由实机内存图/存储容量核实）。
- **live FDT `/memory` 实测**：

| 起始 | 大小 | 结束（不含） | 说明 |
| --- | --- | --- | --- |
| `0x0_80000000` | `0x0_3bb00000` | `0x0_bbb00000` | 低 bank（约 0.933 GiB），含大量 bootloader/PIL/SMEM/splash 保留区 |
| `0x0_c0000000` | `0x0_c0000000` | `0x1_80000000` | 高 bank 第 1 段（3 GiB） |
| `0x1_80000000` | `0x1_00000000` | `0x2_80000000` | 高 bank 第 2 段（4 GiB），与上一段连续 |

  低 bank 与高 bank 之间存在 `0x4500000`（69 MiB）空洞（低 bank 止于 `0xbbb00000`，高 bank 起于 `0xc0000000`）。高 bank 两段连续合并为 7 GiB `[0xc0000000, 0x280000000)`。
- **仓库 DTS 的做法**：UniXNU Format 2 的共享 ADT 生成器要求恰好一个连续 enabled `/memory` 范围，所以 `dts/opd2101.dts` 只导出连续高 bank `memory@c0000000`（`0xc0000000 + 0x1c0000000`）。低 bank 不进入 ADT `/memory`；它的保留区仍需在 `uefi-opd2101` 的 `MemoryMapLib` 中保护，必要时再通过 DarwinBoot 窗口外内存机制单独导出（参考 j716f 的 `owned_memory_outside_ranges`）。`owned_memory_size` 在 `uefi-opd2101` 固件成型前仍不写死。
- **`/proc/iomem` 运行态**：顶层 System RAM 共 8 段，总计 `0x1e3830000` = **7.554871 GiB**；当前嵌套 reserved 并集 `0x26af9000` = **0.604465 GiB**；扣除后的上界 `0x1bcd37000` = **6.950405 GiB**。关键嵌套 reserved 合并区间：
  - `0x9c000000..0x9e400000`（36 MiB）：`cont_splash_region` + 重叠的 `disp_rdump_region` + `dfps_data_region` 并集
  - `0xa0080000..0xa52cc000`（82.297 MiB）：当前内核 code/data 等
  - `0xafd06000..0xafdfb000`（0.957 MiB）、`0xaff07000..0xaffff000`（0.969 MiB）
  - `0xb0000000..0xb0400000`（4 MiB）：`ramoops`
  - `0xea000000..0xffc00000`（348 MiB）、`0x276c00000..0x277a00000`（14 MiB）、`0x277afc000..0x27fa00000`（127.016 MiB）、`0x27fa42000..0x27fbfb000`（1.723 MiB）、`0x27fbfd000..0x280000000`（4.012 MiB）

  **重要限制**：这些是运行中自定义内核的 Linux 分配视图，其中内核 code/initrd/allocator 区间不是永久硬件 carveout；最终 UEFI `MemoryMapLib` 必须基于 live FDT 保留区并集 + `uefi-opd2101` 自身设计重新计算，不能直接照抄 `iomem`。

从官方 base DTB #36 的 `/reserved-memory` 读取到的固定保留区（字节/十进制换算已在表中展开）：

| 节点 | 基址 | 大小 | 备注 |
| --- | --- | --- | --- |
| `hyp_region@80000000` | `0x80000000` | `0x600000` (6 MiB) | `no-map` |
| `xbl_aop_region@80700000` | `0x80700000` | `0x160000` (1.375 MiB) | `no-map` |
| `reserved-memory@80860000` | `0x80860000` | `0x20000` (128 KiB) | `qcom,cmd-db` |
| `res_xbl_uefi_log_region@80880000` | `0x80880000` | `0x14000` (80 KiB) | OPPO/XBL UEFI log |
| `smem_region@80900000` | `0x80900000` | `0x200000` (2 MiB) | SMEM |
| `removed_region@80b00000` | `0x80b00000` | `0xcd00000` (205 MiB) | 大块预留 |
| `pil_camera_region@8dc00000` | `0x8dc00000` | `0x500000` (5 MiB) | 相机 PIL |
| `pil_wlan_fw_region@8e100000` | `0x8e100000` | `0x100000` (1 MiB) | WLAN FW |
| `pil_ipa_fw_region@8e200000` | `0x8e200000` | `0x10000` (64 KiB) | IPA FW |
| `pil_ipa_gsi_region@8e210000` | `0x8e210000` | `0xa000` (40 KiB) | IPA GSI |
| `pil_gpu_region@8e21a000` | `0x8e21a000` | `0x2000` (8 KiB) | GPU PIL |
| `pil_npu_region@8e300000` | `0x8e300000` | `0x500000` (5 MiB) | NPU |
| `pil_video_region@8e800000` | `0x8e800000` | `0x500000` (5 MiB) | Video |
| `pil_cvp_region@8ed00000` | `0x8ed00000` | `0x500000` (5 MiB) | CVP |
| `pil_cdsp_region@8f200000` | `0x8f200000` | `0x1400000` (20 MiB) | CDSP |
| `pil_slpi_region@90600000` | `0x90600000` | `0x1500000` (21 MiB) | SLPI/SSC |
| `pil_adsp_region@91b00000` | `0x91b00000` | `0x2500000` (37 MiB) | ADSP |
| `pil_spss_region@94000000` | `0x94000000` | `0x100000` (1 MiB) | SPSS |
| `cdsp_secure_heap@94100000` | `0x94100000` | `0x4600000` (70 MiB) | CDSP secure heap |
| `cont_splash_region@9c000000` | `0x9c000000` | `0x2300000` (35 MiB) | **与下一项起点重叠** |
| `disp_rdump_region@9c000000` | `0x9c000000` | `0x800000` (8 MiB) | **位于 splash 区域内** |
| `dfps_data_region@9e300000` | `0x9e300000` | `0x100000` (1 MiB) | DFPS |
| `kboot_uboot_logmem@9fe00000` | `0x9fe00000` | `0x200000` (2 MiB) | `oplus,xbl_uefi_kbootlog`, `xbluefi-offset=0x1f7000` |
| `ramoops@b0000000` | `0xb0000000` | `0x400000` (4 MiB) | pstore/ramoops |

此外还有 `adsp_region`、`sdsp_region`、`cdsp_region`、`mem_dump_region`、`secure_display_region`、`cnss_wlan_region`、`qseecom_region`、`linux,cma` 等动态 DMA pool，见原始 DTS；它们在 UEFI 阶段不能直接照搬为静态 carveout。

**关键风险**：`cont_splash_region` 与 `disp_rdump_region` 共享起点且范围重叠，计算 UEFI 可用内存时必须按区间并集减去，不能重复减两次。`kboot_uboot_logmem` 是 OPPO/XBL UEFI 的日志区，早期 bring-up 可考虑保留只读日志导出路径。

live FDT 已确认上述 `/reserved-memory` 节点（含 `ramoops@b0000000` 4 MiB、`kboot_uboot_logmem@9fe00000` 2 MiB、`cont_splash_region@9c000000` 35 MiB、`disp_rdump_region@9c000000` 8 MiB 重叠）与 base DTB #36 一致。

## 3. 存储（UFS）

官方 base DTB #36 / overlay #31：

- `ufshc@1d84000`，compatible `qcom,ufshc`；寄存器 `0x1d84000` 长 `0x3000`，ICE `0x1d90000` 长 `0x8000`。
- `ufsphy_mem@1d87000`，compatible `qcom,ufs-phy-qmp-v4`；PHY `0x1d87000` 长 `0xe00` + ICE `0x1d90000` 长 `0x8000`。
- `lanes-per-direction = <2>`。
- 中断号 `0x109` = GIC SPI 265。
- base DTB 默认 disabled，overlay 启用并调整 supply/current。

实现参考：

- `j716f` 已验证 8-slot UFS / `ShengUfs` 语义 / SPI 265 IRQ / 4 KiB page / 只读 OS/SystemOS + 持久 Data 路径。
- `alioth` 有 8-slot、DMA/ICE/SMMU 与 `ShengUfs` 经验。
- `ShengUfs` 并非 SM8550 专用，j716f/alioth 已在 SM8250 复用；但 OPPO 的 ICE 配置、DME 属性、SMMU stream 与 LUN 布局仍需按本机实现/核验。

**实机只读测量（GPT/UFS，已记录到 `board.toml [userdata]`）**：

- 6 个 LUN（`sda`..`sdf`），全部 `logical_block_size = physical_block_size = 4096`，`optimal_io_size = 524288`。
- `sda`（LUN0）主数据盘：`persist` p2、`misc` p3、`keystore` p4、`frp` p5、`cache` p6、`metadata` p7、`vm-system` p8、`rawdump` p9、`super` p10（10,200,547,328 B）、**`userdata` p11**。
- `sdb`（LUN1）：`xbl` p1、`xbl_config` p2；`sdc`（LUN2）无分区；`sdd`（LUN3）：`ALIGN_TO_128K_1`、`cdt`、`ddr`、`mdmddr`、`engineering_cdt`、`ocdt`、`dinfo`；`sdf`（LUN5）：`ALIGN_TO_128K_2`、`nonmodemst1/2`、`oplusreserve1..5`、`DRIVER`、`param`。
- `sde`（LUN4）共 43 个分区，无 `_a`/`_b` 槽位后缀；关键：`abl` p8、**`boot` p11**（LBA `79366..120325`，40,960 sectors ×4096 = 160 MiB）、`vbmeta` p18、**`dtbo` p19**（LBA `120682..126825`，6,144 sectors = 24 MiB）、`recovery` p26、`splash` p34、`logfs` p37、`logdump` p38。
- **`userdata` = `sda11`**：LBA `2683400..62153722`，59,470,323 sectors × 4096 B = **243,590,443,008 B**（约 226.86 GiB），已写入 `[userdata]`。
- 单位注意：`/proc/partitions` 为 KiB；`/sys/class/block/<dev>/size` 与 `blockdev --getsz` 为 512-byte sectors，不能误当 4096-byte sectors。
- 仍待后续存储阶段完成：读写驱动（ShengUfs 适配）、UFS ICE/DME/SMMU stream 验证、userdata 窗口只读/写入实测。**当前未写入任何分区。**

## 4. 显示与背光

### 4.1 面板

overlay #31 中有两个 BOE 候选 panel timing：`qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_video` 与 `qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_jw_video`。**live cmdline 实测选择不带 `jw` 的 `qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_video`**。两者共同事实：

- `qcom,mdss-dsi-panel-name = "nt36523 lcd vid mode dsi panel"`
- 供方/模组：BOE，`oplus,mdss-dsi-vendor-name = "NT36523W"`
- 双 DSI：`qcom,dsi-ctrl-num = <0 1>`，`qcom,split-mode = "dualctl-split"`
- **3-lane C-PHY**：面板声明 `qcom,panel-cphy-mode`，启用 `lane-0/1/2`（没有 `lane-3`），时钟项使用 `cphy_byte_clk0` / `cphy_pixel_clk0`；不是 D-PHY。
- 每 half DSI：800×2560（`0x320`×`0xa00`），合成逻辑分辨率 **1600×2560**
- BPP 24，video mode，**无 DSC**
- 刷新率列表：60 Hz (`0x3c`) / 120 Hz (`0x78`)，max 120 / min 60
- 物理尺寸：147 mm × 236 mm（`0x93`×`0xec`）
- 支持 CABC、HDR、`qcom,nt36523w-ktz8866`、`qcom,nt36523-old-fpc`、`qcom,panel-cphy-mode` 等属性
- DSI 信号：reset GPIO 75（TLMM 75）、TE GPIO 66（TLMM 66）；另有 error flag GPIO 46 / slave 58、TP-CS GPIO 43
- `qcom,mdss-dsi-bl-pmic-control-type = "bl_ctrl_external"`

**Stage 1 架构约束**：OPD2101 是 Incell TDDI 面板，面板 reset / TP-CS / 触控共享电源与复位链路，而 NT36523 采用 NOFLASH Host-Download（固件可在 SRAM 中）。在 UEFI/XNU 中盲目复位或重初始化 C-PHY/DSI 面板，可能导致触控 SRAM 固件丢失。因此 Stage 1 必须先保留 ABL 建立的 `cont_splash` framebuffer / GOP，不要直接重新初始化 PHY 与面板。

**实机运行态**：SurfaceFlinger 物理显示 `1600x2560`、逻辑旋转 `2560x1600`、density `330`，支持 `120.00001 Hz` / `60.000004 Hz`；HWC display 0 internal（`port=129`，`pnpId=QCM`）。dmesg 可见 `hactive=1600, vactive=2560, fps=120`、`dsi-ctrl-0 IRQ 542`、`dsi-ctrl-1 IRQ 543` 及 `nt36523 lcd start resume touch`。**UEFI GOP 的基址/stride/像素格式尚未测量。**

### 4.2 背光

- 外置背光芯片 **KTZ8866**，I2C 地址 `0x11`，compatible `"ktz,ktz8866"`。
- 所在总线：**`qupv3_se5_i2c` = `/soc/i2c@994000`**（`i2c2` 是音频 TFA98xx，勿混淆）。
- `ktz8866_hw_en` 指向 TLMM GPIO 62。
- 亮度范围 `0x0a..0x7ff`（10..2047），DTBO 默认 `0x640`（1600）。
- 这与 j716f 的 RM692E6 DSI DCS 调光完全不同，必须实现 KTZ8866 I2C/HWEN 驱动或参考 OPPO 原厂初始化。
- 显示路径可先采用 UniXNU `GopFramebuffer` 继承 UEFI GOP 帧缓冲；再由后续 DPU/DSI 驱动实现直扫和亮度控制。stock `cont_splash_region` 是 `0x9c000000..0x9e300000`，适合作为 UEFI framebuffer 候选，但需实机确认 UEFI GOP 配置与 stride。
- 实机 I2C 枚举确认 `5-0011` 节点 `ktz8866` 已绑定 `ktz8866` 驱动；驱动/点亮顺序仍需原厂内核或反汇编核对。

### 4.3 其他显示相关

- `pixelworks,iris5` 位于 `qupv3_se2_i2c`（I2C `0x26`，overlay fragment 63），是 OPPO 通用 DTBO 的残留节点，OPD2101 的两套 BOE NT36523W 面板节点都没有引用它。实机虽枚举出 `4-0026 iris5` 设备节点，但**没有 driver 绑定**；**不得将其当作 OPD2101 显示桥芯片初始化**。
- 两套 BOE `oslo_2560_1600` timing 的实际选择已由 live cmdline 确认：**非 `jw` 版本**。

## 5. 触控与输入

- 器件：Novatek **NT36523**；overlay fragment 70 节点 `nt36523@0`，compatible `"novatek,nf_nt36523"`，`chip-name = "NT36523"`，`project_id = <0x5223>`，`platform_support_project_external_name = "FA261"`。
- 总线：**`qupv3_se14_spi` = `/soc/spi@880000`**（不是 SE4），`spi-max-frequency = <0x927c00>`（9,600,000 Hz），TX/RX `32×50`。
- 中断：`irq-gpio` 解析为 TLMM **GPIO 39**。
- 坐标：1600×2560；支持手写笔，pen TX/RX `4×6`，pen 坐标最高 3200×5120。
- 固件相关：`kconfig.txt` 确认 `CONFIG_TOUCHPANEL_NOVA_NT36523_NOFLASH=y`；触控节点含 `noflash_support` 与 `incell_screen`，overlay fragment 58 带 `firmware-data-0` 固件数组。
- **NOFLASH Host-Download + Incell TDDI**：固件运行在 SRAM，面板 reset/TP-CS 与触控耦合；后续驱动必须实现 Host-Download，或在 UEFI/XNU 中严格保持 ABL 上电状态，不能随意复位面板或重新上电 TDDI。
- 预计复用 `QcomGeniSpi` + Novatek/NT36523 SPI 适配层（可参考 `elish` 的 NT36523 实测经验），但必须用 OPPO 自己的 project ID、firmware 数据与坐标校验；不能直接照搬 elish 的 `novatek_nt36523_k81_fw01.bin`。

当前 UniXNU 目录里的 `ShengNovatekTouch` 标注面向 `NT36532/NT36532E` 与 sheng，不是可直接选用的完成品。

**实机只读确认**：

- SPI：`/sys/bus/spi/devices/spi0.0` 的 `modalias = spi:nf_nt36523`，绑定 driver `novatek,nf_nt36523`，父设备 `soc/880000.spi`（`qupv3_se14_spi`）。
- `/dev/input/event1` `touchpanel`：`ABS_MT_SLOT` 0..9、`ABS_MT_POSITION_X` 0..1599、`ABS_MT_POSITION_Y` 0..2559、`BTN_TOUCH`、`INPUT_PROP_DIRECT`。
- `/dev/input/event3` `touchpanel_pen`：`ABS_X` 0..3199、`ABS_Y` 0..5119、`ABS_PRESSURE` 0..4095、`BTN_DIGI`、`BTN_STYLUS`、`BTN_STYLUS2`。
- 其他输入：`event0 qpnp_pon`（`KEY_POWER`/`KEY_VOLUMEUP`）、`event4 gpio-keys`（`KEY_VOLUMEUP`/`KEY_VOLUMEDOWN`）、`event5/6 oplus,simulated_hall_1/2`（`SW_PEN_INSERTED`）、`event7/8` 耳机插孔。
- 触控固件文件位于 `/odm/firmware/tp/21027/`（项目号 21027）：`FW_NT36523_BOE.bin`（200,912 B）、`FW_NT36523_BOE_FAE.bin`（200,704 B）、`FW_NT36523_BOE_TEST.bin`（200,704 B）、`LIMIT_NT36523_BOE.img`（121,612 B）；同目录另有 `FW_S6SY792_SAMSUNG*.bin`/`LIMIT_S6SY792_SAMSUNG.img` 属另一种面板方案，本机不应使用。SHA-256 见 `proprietary-files.txt`。
- 尚未采集运行中的触控固件版本字符串与 Host-Download 握手细节。

## 6. GPU

- Adreno 650：`qcom,kgsl-3d0@3d00000`，GMU `qcom,gmu@3d6a000`，GPU SMMU `qcom,kgsl-iommu@3da0000`；KGSL IRQ `0x12c`（GIC SPI **300**），GMU IRQ **304**（hfi）/ **305**（gmu）。
- 实机 live DTS 寄存器：KGSL `0x3d00000 + 0x40000`；GMU `kgsl_gmu_reg = 0x3d6a000 + 0x30000`、`pdc_cfg = 0xb290000 + 0x10000`、`pdc_seq = 0xb490000 + 0x10000`；GPU SMMU `0x3da0000 + 0x10000`（`qcom,kgsl-smmu-v2`）。
- DTB 暴露四组 GPU power level / speed-bin：speed-bin 0 最高 587 MHz，speed-bin 1 最高 670 MHz，speed-bin 2 最高 670 MHz，speed-bin 3 最高 525 MHz。
- **实机实测**：`/sys/.../780000.qfprom/qfprom0/gpu_speed_bin` 原始字节 = **`0x02`**（`thermal-speed-bin = 0x00`），`gpu_model = Adreno650v3`，`max_gpuclk = 670000000`，可用频率 `670 / 587 / 525 / 490 / 441.6 / 400 / 305 MHz`，`gpu_lm_efuse = a3 c4 04 20`。结论：本机 actual **speed-bin 2，最高 670 MHz**，不得硬编码 587 MHz。
- 目标 iPadOS 17 可使用 `AdrenoFirmware` + `AdrenoPM4` + Mesa/A650 KMD 或 `AdrenoMetal`/Turnip 兼容层路线；**不要选择 `Adreno740` 或 `NativeMetal` 的 A740 主线后端**。
- `j716f` 与 `alioth` 有 SM8250/A650 的 GMU 冷启动、HFI、SMMU、CP ring、ZAP、封装层经验；仍需确认 OPD2101 的 SMMU stream 与 GPU 供电投票。
- SM8250 feed 中有 `A650Gmu*` 辅助代码，但它不是完整 GPU 驱动；仍需补齐 OPD2101 的固件与板级初始化。
- GPU 后置到显示、存储与输入可用之后，避免早期 bring-up 被 GPU 锁死/黑屏问题掩盖。
- **已发现的本机 A650 固件**（`/vendor/firmware`）：`a650_gmu.bin`（41,548 B）、`a650_sqe.fw`（31,632 B）、`a650_zap.b00/.b01/.b02/.elf/.mdt`；SHA-256 见 `proprietary-files.txt`。

## 7. 无线与网络

- Wi-Fi/BT combo：**QCA6390**。
- base DTS：`qcom,cnss-qca6390@b0000000`；PCIe0 控制器主机桥与 MHI 窗口、ELBI、Conf 等在 base DTS 中有节点（须以合并后的最终 DTS 为准）。
- overlay：`bt_qca6390`，compatible `"qca,qca6390"`；`wlan-en-gpio` TLMM **20**，`bt-reset-gpio` TLMM **21**，`qcom,sw-ctrl-gpio` TLMM **124**；PCIe perst TLMM **79**，wake TLMM **81**。
- **BT UART 已确认：`qupv3_se6_4uart` = `/soc/qcom,qup_uart@998000`**（overlay fragment 60 启用）；速率与流控在驱动接入时以原厂配置实测确认。
- **调试串口：`qupv3_se12_2uart` = `/soc/qcom,qup_uart@a90000`**，与 stock cmdline 的 `earlycon=msm_geni_serial,0xa90000` 一致。
- 本机为 **Wi-Fi 版**，无蜂窝 modem / SIM / IPA 数据业务，cellular 区域固定 `not-applicable`。
- WiFi 驱动可参考 j716f/alioth 的 ath11k/MHI/QRTR 方案；OPPO 固件/BDF 不能用其他机型的文件替代。
- **实机固件盘点**（只读，已记录 SHA-256 到 `proprietary-files.txt`）：
  - `/vendor/firmware_mnt/image/qca6390/`：`bdwlan.elf`、`bdwlan.e01`..`bdwlan.e19`、`bdwlan.e1a`、`bdwlan.e25`（各 57,932 B）、`Data.msc`、`amss20.bin`、`m3.bin`
  - `/vendor/etc/wifi/qca6390/WCNSS_qcom_cfg.ini`；`/vendor/firmware/wlan/qca_cld/qca6390/WCNSS_qcom_cfg.ini` 是指向它的符号链接
  - `/vendor/firmware/wlan/qca_cld/qca6390/wlan_mac.bin` 指向 `/mnt/vendor/persist/qca6390/wlan_mac.bin`（每机校准/MAC 数据，不可复制或提交）

## 8. 音频

- 4 颗 NXP **TFA98xx**（DTB 兼容名 `nxp,tfa98xx`，节点使用 `tfa9874_vdd-supply`），地址 `0x35`、`0x34`、`0x37`、`0x36`，位于 **`i2c2` = `/soc/i2c@990000`**。
- overlay 的 `oplus,audio-drv` 属性声明了：
  - `oplus,speaker-vendor = "nxp"`
  - codec：`tfa98xx.2-0035`、`tfa98xx.2-0034`、`tfa98xx.2-0037`、`tfa98xx.2-0036`
  - DAI：`tfa98xx-aif-2-35/34/37/36`
  - `oplus,speaker-tdm-port-id-flag = <1>`
- base DTB 中同时存在 Qualcomm ADSP/GLINK/Bolero/WSA 模板节点，DTBO 也有 `wcd938x-codec` / SoundWire 节点；**模板节点不等于本机实际走线**，耳机/麦克风路径需进一步核实。OPD2101 使用的是 OPPO 私有音频机器驱动，不能认为有 WSA881x 扬声器或照抄 j716f 的 CS35L41/Bolero 路由。
- Stage 8 前需要原厂音频驱动/ACDB/固件与 TFA98xx 初始化参数；第一阶段不实现。
- 实机确认：I2C `2-0034/0035/0036/0037` 四个 `tfa98xx` 节点均已绑定 `tfa98xx` 驱动；`/odm/firmware/tfa98xx.cnt`（5,127 B）存在，SHA-256 见 `proprietary-files.txt`。`i2c-7` 上 `7-0043 fsa4480-i2c` 已绑定 `fsa4480-driver`，`7-0064 rtc6226` 未绑定驱动。

## 9. 电源、充电与电池

- PMIC：PM8150、PM8150B、PM8150L、PM8009。
- 充电：PM8150B 内置 SMB5 + `sc8547-charger@6F` 电荷泵，位于 **`qupv3_se13_i2c` = `/soc/i2c@a94000`**，`reg = <0x6f>`、`sc,sc8547-master`，IRQ TLMM **51**，charging switch1 TLMM **82**；`bq27541-battery@55` 在 overlay 中 disabled，原厂采用自定义电量计/电池配置栈。
- 电池配置：`5482924_oppo_oslo_8360mah_averaged_masterslave_nov3rd2021`，容量 8360 mAh，最大电压 `0x43e6d0`，FG CV 阈值 `0x10fe`，电池 ID 68 kΩ；另有大量 VOOC 曲线。
- 可参考 j716f 的 PM8150B SMB5/RTC/按钮/充电框架，但需用 OPPO 的电池参数与 SC8547 初始化替换，不可直接使用 j716f 电池数据。
- 手写笔无线充电节点 `pencil-wireless-charger@3b`（`qupv3_se0_i2c` = `/soc/i2c@980000`）存在，但不属于首阶段桌面启动需求。
- **实机运行态**：`/sys/class/power_supply/` 有 `ac`、`battery`、`bms`、`main`、`pc_port`、`usb`、`wireless`；`bms` 电池类型为 `5482924_oppo_oslo_8360mah_averaged_masterslave_nov3rd2021`，`CHARGE_FULL_DESIGN = 8431000 uAh`，`VOLTAGE_MAX_DESIGN = 4450000 uV`。采集时设备充电中（约 15%、USB 5V/500mA），动态读数不作为固定参数。
- 实机 I2C 绑定：`5-0011 ktz8866`（`ktz8866`）、`6-006f sc8547-master`（`sc8547-charger`）、`3-003b pencil-wireless-cha`（`p9418-charger`）、`7-0043 fsa4480-i2c`（`fsa4480-driver`）。
- **已发现的 OPPO 充电/音频配置文件**：`/odm/firmware/fastchg/21027/oplus_vooc_fw_rt5125.bin`（11,240 B）、`/odm/firmware/fastchg/21027/charging_thermal_config_default.txt`（746 B）、`/odm/firmware/tfa98xx.cnt`（5,127 B）；SHA-256 见 `proprietary-files.txt`。`fastchg` 根目录还有 `smart_chg_config_table.txt` 与其他项目号目录，不应混用。

## 10. 与同 SoC 参考设备的对照

| 设备/仓库 | SoC 与目标 | 可复用经验 | 不能照搬的部分 |
| --- | --- | --- | --- |
| **Lenovo TB-J716F** (`UniXNU-j716f`) | SM8250-AC，iPadOS 17.7.11 | 最完整的已验证模板：UEFI/DarwinBoot 交接、ShengUfs 8-slot/SPI265、8 核 SMP/EPSS、Adreno 650/GMU、QCA6390 Wi-Fi/BT、PM8150 RTC/充电、GopFramebuffer/KeyStore | 90 Hz OLED RM692E6 面板/背光、Goodix GT7386 触控、CS35L41/Bolero 音频、内存/分区/固件和专有初始化 |
| **Xiaomi Pad 5 Pro 11 (`elish`)** | SM8250-AC，iPadOS 17 | 同尺寸段 1600×2560、NT36523 触控、ADSP/SLPI 调试与 UEFI 测量方法、RAM/userdata 实测流程 | 旧 Format 1 结构、device tree/驱动细节、固件文件名、分区号 |
| **Xiaomi Pad 5 Pro 12.4 (`dagu`)** | SM8250-AC，iPadOS 17.7.11 | Format 2 最小骨架、字段写法、UFS/GPU/网络/音频盘点方式 | Himax 触控、不同面板/KTZ/充电配置、DRAM/分区/固件 |
| **Redmi K40 (`alioth`)** | SM8250，iPadOS 17.7.11 | Format 2 完整工程：ShengUfs、SMMU、QCA6390、Adreno650、EPSS、DTS/ADT 细节 | 手机屏幕/触控/相机、不同电池、userdata 分区和专有 blobs |
| **UniXNU/UniXNU SM8250 feed** | SM8250 / SM8250-AC 共用 | `dts/sm8250.dtsi`、SMP 补丁、EPSS/GIC 基础、GMU/电源 kit | 板级内存图、保留区、外设接线和固件 |

建议以 **j716f** 作为 iPadOS 17 工程结构与已验证驱动路径的主要参照，以 **dagu** 校对 Format 2 最小骨架字段；硬件值始终以 OPD2101 证据为准。

## 11. 仍未测量的关键输入

已完成：live FDT `/memory` 与 `/reserved-memory`、`/proc/iomem` 运行态、全 LUN GPT（含 `[userdata]`）、实际面板 timing、GPU `speed-bin=2`、SPI/I2C/input 枚举、GPU/QCA6390/触控/音频/充电固件文件清单与 SHA-256。

仍未完成：

1. **Fastboot `getvar all` / 槽位与 ABL 行为**：设备当前在 Android ADB 模式，未擅自重启到 Fastboot；需用户确认后再做只读 `getvar`。
2. **最终 UEFI memory map**：`uefi-opd2101` 的 `MemoryMapLib`（基于 live FDT 保留区并集 + 固件布局）和 `[payload.adt] owned_memory_size`（及是否需要窗口外内存表）仍需在固件仓库建立后定稿。
3. **OPPO ABL 对 UniXNU boot.img 的接受性**：stock header v2 参数已解析（base 0、kernel_offset 0x8000、ramdisk_offset 0x1000000、tags_offset 0x100、dtb_offset 0x1f00000、pagesize 4096），但 `[bootimg.image]` 仍待 `fastboot boot` 验证后再 pin。
4. **UEFI GOP**：需要 `uefi-opd2101` 实机输出确认继承自 ABL `cont_splash` 的 framebuffer 基址、stride、像素格式、翻转与 ABL 上电/复位时序。
5. **触控固件运行版本与 Host-Download 握手**：文件已找到，运行版本字符串、`firmware-data` 格式及 UEFI/XNU 与 ABL 的上电交接仍未验证。
6. **QCA6390**：固件/BDF 文件已盘点，但 SMMU stream IDs、PCIe/MHI/BHIe 与蓝牙 UART 初始化、电源时序未验证；Wi-Fi MAC/校准数据在 persist，不可复用他机。
7. **GPU/ADSP/私有驱动**：A650 固件文件已找到并记录哈希，但 SMMU stream、GPU/ADSP 电源投票、`ktz8866`、`tfa98xx`、`sc8547` 初始化及 WCD938x/Bolero 实际走线仍需 OPPO 内核/反汇编确认。
8. **`uefi-opd2101` 尚不存在**：需新建并验证 image map、GOP、USB debug、按键、UFS 交接；当前没有任何可构建/可刷写镜像。

