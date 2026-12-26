# OPD2101 硬件基线与证据

> 目标板：OPPO Pad 1，型号 **OPD2101**，项目号 **OP5223**，中国区 Wi-Fi，骁龙 870（SM8250-AC），**8 GB + 256 GB**，Bootloader 已解锁。
> 目标系统：**iPadOS 17.7.11（21H461，arm64）**，UniXNU Format 2，4 KiB CPU 页。
> 本页只记录已打开/解析的静态证据与明确的 TODO，不代表已实机启动。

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

## 2. 平台与内存

### 2.1 CPU / 中断 / 定时器

- 8 核：`cpu@0..300` 4× Cortex-A55；`cpu@400..700` 4× Cortex-A77（kona 设计为 3 Gold + 1 Prime）。
- `enable-method = "psci"`，PSCI method `smc`。
- 架构 timer/timebase：`19,200,000 Hz`。
- GICv3：distributor `0x17a00000`，redistributor `0x17a60000`；基础 frame 约定与 `soc:dts/sm8250.dtsi` 一致。
- EPSS CPUfreq：compatible `qcom,cpufreq-hw-epss`，三个域寄存器 `0x18591000`、`0x18592000`、`0x18593000`。
- 电源域/调度拓扑须在合并后的 DTS 中再次核对；不要在 Stage 1 直接复制另一个板子的 cpufreq 表。

### 2.2 内存与保留区

- 机型：用户确认本机为 **8 GB RAM + 256 GB UFS**。
- 官方 base DTB 的 `/memory` 是 bootloader 动态填充的占位值；仓库 DTS 当前把 8 GB 记为单一 nominal range `0x80000000 + 0x200000000`，以满足 UniXNU ADT 生成器“仅一个连续 range”的限制。**这不是最终 bank 实测**。
- 待实机读取 `/proc/iomem`、`/proc/meminfo`、`/sys/firmware/fdt`，确认完整 bank 分段、可用上限与动态内存孔洞，再填写 UEFI `MemoryMapLib`、`owned_memory_size` 与 `dram_size`。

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
- OPPO 的 ICE 配置、最大 LUN、DME 属性与 LUN 布局仍需本机读取；不得直接使用 j716f 的 userdata LBA。

**TODO**：在 256 GB 本机读取 `userdata` GPT 的 `first_lba`、`last_lba`、`lba_bytes` 以及 UFS LUN 表，再填 `[userdata]`。

## 4. 显示与背光

### 4.1 面板

overlay #31 中有两个 BOE 候选 panel timing：`...oslo_2560_1600_video` 与 `..._jw_video`。两者共同事实：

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

### 4.2 背光

- 外置背光芯片 **KTZ8866**，I2C 地址 `0x11`，compatible `"ktz,ktz8866"`。
- 所在总线：**`qupv3_se5_i2c` = `/soc/i2c@994000`**（`i2c2` 是音频 TFA98xx，勿混淆）。
- `ktz8866_hw_en` 指向 TLMM GPIO 62。
- 亮度范围 `0x0a..0x7ff`（10..2047），DTBO 默认 `0x640`（1600）。
- 这与 j716f 的 RM692E6 DSI DCS 调光完全不同，必须实现 KTZ8866 I2C/HWEN 驱动或参考 OPPO 原厂初始化。
- 显示路径可先采用 UniXNU `GopFramebuffer` 继承 UEFI GOP 帧缓冲；再由后续 DPU/DSI 驱动实现直扫和亮度控制。stock `cont_splash_region` 是 `0x9c000000..0x9e300000`，适合作为 UEFI framebuffer 候选，但需实机确认 UEFI GOP 配置与 stride。

### 4.3 其他显示相关

- `pixelworks,iris5` 位于 `qupv3_se2_i2c`（I2C `0x26`，overlay fragment 63），但它是 OPPO 通用 DTBO 的残留节点，OPD2101 的两套 BOE NT36523W 面板节点都没有引用它。**不得将其当作 OPD2101 显示桥芯片初始化**。
- overlay 中存在两套 BOE `oslo_2560_1600` timing（带或不带 `nt36523-old-fpc`）；本机实际是哪一份，需从实机面板 ID/合并 DTB 读取确认，不能仅凭文件名断定。

## 5. 触控与输入

- 器件：Novatek **NT36523**；overlay fragment 70 节点 `nt36523@0`，compatible `"novatek,nf_nt36523"`，`chip-name = "NT36523"`，`project_id = <0x5223>`，`platform_support_project_external_name = "FA261"`。
- 总线：**`qupv3_se14_spi` = `/soc/spi@880000`**（不是 SE4），`spi-max-frequency = <0x927c00>`（9,600,000 Hz），TX/RX `32×50`。
- 中断：`irq-gpio` 解析为 TLMM **GPIO 39**。
- 坐标：1600×2560；支持手写笔，pen TX/RX `4×6`，pen 坐标最高 3200×5120。
- 固件相关：`kconfig.txt` 确认 `CONFIG_TOUCHPANEL_NOVA_NT36523_NOFLASH=y`；触控节点含 `noflash_support` 与 `incell_screen`，overlay fragment 58 带 `firmware-data-0` 固件数组。
- **NOFLASH Host-Download + Incell TDDI**：固件运行在 SRAM，面板 reset/TP-CS 与触控耦合；后续驱动必须实现 Host-Download，或在 UEFI/XNU 中严格保持 ABL 上电状态，不能随意复位面板或重新上电 TDDI。
- 预计复用 `QcomGeniSpi` + Novatek/NT36523 SPI 适配层（可参考 `elish` 的 NT36523 实测经验），但必须用 OPPO 自己的 project ID、firmware 数据与坐标校验；不能直接照搬 elish 的 `novatek_nt36523_k81_fw01.bin`。

当前 UniXNU 目录里的 `ShengNovatekTouch` 标注面向 `NT36532/NT36532E` 与 sheng，不是可直接选用的完成品。

## 6. GPU

- Adreno 650：`qcom,kgsl-3d0@3d00000`，GMU `qcom,gmu@3d6a000`，GPU SMMU `qcom,kgsl-iommu@3da0000`，IRQ `0x12c`（GIC SPI 300）。
- 典型寄存器：KGSL `0x3d00000`、GMU `0x3d6a000`、SMMU `0x3da0000`。
- DTB 暴露四组 GPU power level / speed-bin：speed-bin 0 最高 587 MHz，speed-bin 1 最高 670 MHz，speed-bin 2 最高 670 MHz，speed-bin 3 最高 525 MHz。不得硬编码 587 MHz，需读取本机实际 `speed-bin`。
- 目标 iPadOS 17 可使用 `AdrenoFirmware` + `AdrenoPM4` + Mesa/A650 KMD 或 `AdrenoMetal`/Turnip 兼容层路线；**不要选择 `Adreno740` 或 `NativeMetal` 的 A740 主线后端**。
- `j716f` 与 `alioth` 有 SM8250/A650 的 GMU 冷启动、HFI、SMMU、CP ring、ZAP、封装层经验；仍需从本机官方包提取 A650 固件、确认 SMMU stream 与 GPU 供电投票。
- SM8250 feed 中有 `A650Gmu*` 辅助代码，但它不是完整 GPU 驱动；仍需补齐 OPD2101 的固件与板级初始化。
- GPU 后置到显示、存储与输入可用之后，避免早期 bring-up 被 GPU 锁死/黑屏问题掩盖。

## 7. 无线与网络

- Wi-Fi/BT combo：**QCA6390**。
- base DTS：`qcom,cnss-qca6390@b0000000`；PCIe0 控制器主机桥与 MHI 窗口、ELBI、Conf 等在 base DTS 中有节点（须以合并后的最终 DTS 为准）。
- overlay：`bt_qca6390`，compatible `"qca,qca6390"`；`wlan-en-gpio` TLMM **20**，`bt-reset-gpio` TLMM **21**，`qcom,sw-ctrl-gpio` TLMM **124**；PCIe perst TLMM **79**，wake TLMM **81**。
- **BT UART 已确认：`qupv3_se6_4uart` = `/soc/qcom,qup_uart@998000`**（overlay fragment 60 启用）；速率与流控在驱动接入时以原厂配置实测确认。
- **调试串口：`qupv3_se12_2uart` = `/soc/qcom,qup_uart@a90000`**，与 stock cmdline 的 `earlycon=msm_geni_serial,0xa90000` 一致。
- 本机为 **Wi-Fi 版**，无蜂窝 modem / SIM / IPA 数据业务，cellular 区域固定 `not-applicable`。
- 需要从官方包提取 OPPO 的 WLAN/BT 固件与板级数据文件，不能用其他机型的 BDF；Wi-Fi 驱动可参考 j716f/alioth 的 ath11k/MHI/QRTR 方案。

## 8. 音频

- 4 颗 NXP **TFA98xx**（DTB 兼容名 `nxp,tfa98xx`，节点使用 `tfa9874_vdd-supply`），地址 `0x35`、`0x34`、`0x37`、`0x36`，位于 **`i2c2` = `/soc/i2c@990000`**。
- overlay 的 `oplus,audio-drv` 属性声明了：
  - `oplus,speaker-vendor = "nxp"`
  - codec：`tfa98xx.2-0035`、`tfa98xx.2-0034`、`tfa98xx.2-0037`、`tfa98xx.2-0036`
  - DAI：`tfa98xx-aif-2-35/34/37/36`
  - `oplus,speaker-tdm-port-id-flag = <1>`
- base DTB 中同时存在 Qualcomm ADSP/GLINK/Bolero/WSA 模板节点，DTBO 也有 `wcd938x-codec` / SoundWire 节点；**模板节点不等于本机实际走线**，耳机/麦克风路径需进一步核实。OPD2101 使用的是 OPPO 私有音频机器驱动，不能认为有 WSA881x 扬声器或照抄 j716f 的 CS35L41/Bolero 路由。
- Stage 8 前需要原厂音频驱动/ACDB/固件与 TFA98xx 初始化参数；第一阶段不实现。

## 9. 电源、充电与电池

- PMIC：PM8150、PM8150B、PM8150L、PM8009。
- 充电：PM8150B 内置 SMB5 + `sc8547-charger@6F` 电荷泵，位于 **`qupv3_se13_i2c` = `/soc/i2c@a94000`**，`reg = <0x6f>`、`sc,sc8547-master`，IRQ TLMM **51**，charging switch1 TLMM **82**；`bq27541-battery@55` 在 overlay 中 disabled，原厂采用自定义电量计/电池配置栈。
- 电池配置：`5482924_oppo_oslo_8360mah_averaged_masterslave_nov3rd2021`，容量 8360 mAh，最大电压 `0x43e6d0`，FG CV 阈值 `0x10fe`，电池 ID 68 kΩ；另有大量 VOOC 曲线。
- 可参考 j716f 的 PM8150B SMB5/RTC/按钮/充电框架，但需用 OPPO 的电池参数与 SC8547 初始化替换，不可直接使用 j716f 电池数据。
- 手写笔无线充电节点 `pencil-wireless-charger@3b`（`qupv3_se0_i2c` = `/soc/i2c@980000`）存在，但不属于首阶段桌面启动需求。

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

1. 本机 8 GB RAM 的真实 UEFI/DDR memory map、所有被保留/重叠的区间、可用 high RAM；需 `/proc/iomem` 与 live FDT。
2. `userdata` GPT `first_lba` / `last_lba` / `lba_bytes`，UFS LUN 布局与单位（4096 vs 512）。
3. OPPO ABL/stock bootloader 接受 UniXNU `boot.img` 的 header 版本、base/kernel_offset/tags_offset/pagesize/dtb 注入方式。
4. 面板实际变体（两套 BOE timing 哪个匹配本机）、UEFI GOP 分辨率/stride/pixel format、ABL 上电/复位时序。
5. NT36523 NOFLASH Host-Download 固件版本、`firmware-data` 格式及 UEFI/XNU 与 ABL 的上电交接方式。
6. QCA6390 的 OPPO 固件/BDF、SMMU stream IDs、GPU/ADSP 固件、实际 GPU `speed-bin` 和电源时序。
7. OPPO 私有 `ktz8866`、`tfa98xx`、`sc8547` 与充电/电量计初始化，以及 WCD938x/Bolero 模板中哪些真实走线有效；需官方开源内核或反汇编确认。
8. `uefi-opd2101` 尚不存在；需新建并验证 image map、GOP、USB、按键、ice/存储交接。

