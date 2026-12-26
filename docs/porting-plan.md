# OPD2101 移植与 Bring-up 计划

本计划把“能启动”和“能日常使用”分开验证，防止一开始就启用不成熟驱动导致无日志或黑屏。所有刷机/写入设备动作都需用户单独确认并保留回退；当前只做静态工程与只读采集。

## 阶段 0：证据与仓库（当前）

- [x] 官方 boot.img v2 解包与哈希
- [x] dtbo.img 37 个 overlay 拆分、定位 OP5223 entry 31
- [x] base dtb 55 个 FDT 拆分、定位 kona v2.1 #36 / v2 #37 / v1 #38
- [x] 官方内核版本 4.19.157 与 IKCONFIG 提取
- [x] 建立 Format 2 仓库、Stage 1 defconfig、DTS 骨架与 14 区域 `porting.toml`
- [x] 运行端口记录检查、TOML 编写与工具静态校验
- [x] 实机只读采集 `/proc/iomem`、`/proc/cmdline`、live FDT、GPT/UFS 六 LUN、soc0/GPU/显示/输入/SPI/I²C 运行态（经 KernelSU root，仅 ADB 只读）
- [x] 固件文件盘点与 SHA-256（A650、QCA6390、NT36523 BOE、TFA98xx、VOOC）
- [x] 最终填充 `[userdata]`（`first_lba=2683400`, `last_lba=62153722`, `lba_bytes=4096`）
- [x] 修正 `[payload.adt].chip_id` 为 profile 的 Apple T8011 `0x8011`（`0x164` 只作硬件 `qcom,msm-id`）
- [ ] Fastboot `getvar all`（设备处于 ADB，未擅自重启到 Fastboot）
- [ ] 最终填充 `[bootimg.image]`（待 `uefi-opd2101` 与 `fastboot boot` 验证 OPPO ABL 接受性）

### 已完成的只读采集（摘要）

采集时设备为 `OPD2101_16.0.10.600_OrenjiNeko(CN01)` / Android 16 / `4.19.325-BakaKernelOPlusLTS` + KernelSU（不是官方 ColorOS 14 原厂运行态）。原始文件位于仓库外 `D:\macos\porting\opd2101\evidence\device\root\`；摘要见 [`device-measurements.md`](device-measurements.md)。

关键结果：

- live `/memory`：低 bank `0x80000000+0x3bb00000`，高 bank `0xc0000000+0xc0000000` 与 `0x180000000+0x100000000`（连续 7 GiB，至 `0x280000000`）；DTS 只导出连续高 bank 给单 range ADT 生成器。
- `/proc/iomem` System RAM 总计 `0x1e3830000`（7.554871 GiB），运行态嵌套 reserved 并集 `0x26af9000`（0.604465 GiB）；`cont_splash`/`disp_rdump` 重叠、`kboot` 2 MiB、`ramoops` 4 MiB 已确认。
- GPT：6 LUN、4096 B 逻辑/物理块；`boot=sde11` 160 MiB，`dtbo=sde19` 24 MiB，`userdata=sda11` LBA `2683400..62153722`（243,590,443,008 B）；无 `_a/_b` 槽位。
- 面板实际 timing：`qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_video`（非 `jw`），1600×2560，60/120 Hz；GPU speed-bin 实测 2，Adreno650v3 最高 670 MHz。
- SPI 触控 `spi0.0 = novatek,nf_nt36523` 正常绑定；I²C 2×4 个 TFA98xx、KTZ8866、SC8547、pencil-wireless 充电均枚举到且绑定驱动；`iris5` 有节点但无 driver。

### 仍需采集/验证

```sh
# 以下均需用户确认后再执行，不得擅自重启或刷写
adb reboot bootloader   # 仅确认后
fastboot getvar all     # 只读
```

- UEFI GOP 基址/stride/像素格式（需 `uefi-opd2101` 实机输出）
- 完整开机早期 dmesg/pstore（当前 `/sys/fs/pstore` 为空，dmesg 仅环缓冲后段）
- NT36523 运行固件版本与 Host-Download 握手细节
- OPPO ABL 对 UniXNU boot image 的实际接受性

## 阶段 1：`uefi-opd2101` 最小固件（计划）

参照 `uefi-j716f` 的 Mu-Silicium 架构，新建独立仓库，不能直接使用 j716f 的包。

必须做：

1. 创建 `Platforms/OPPO/opd2101Pkg/opd2101.{dsc,fdf}` 与 `Resources/Configs/opd2101.toml`。
2. 重做 `MemoryMapLib`：按 OPD2101 实机内存图与保留区并集计算 free RAM、Heap、FD、Runtime/ACPI 与高区 RAM；特别处理 `cont_splash`/`disp_rdump` 重叠。
3. 在 FDF 中包含 `UniXNU`、`UniXNUDxe`、`DarwinBoot`、`UniXNURamDiskDxe`、`DiskIoDxe`、`PartitionDxe`、FAT 驱动。
4. 继承并暴露 ABL 已建立的 `cont_splash` framebuffer / GOP（先保留现有输出；分辨率/stride/格式要实机读回），Stage 1 **不重新初始化 3-lane C-PHY / 双 DSI 面板，也不盲目复位面板**：OPD2101 是 Incell TDDI，面板 reset/TP-CS 与 NT36523 SRAM 固件耦合。
5. 背光首阶段只继承 ABL 默认亮度；确需调光时再通过 `qupv3_se5_i2c`（`i2c@994000`）访问 I2C `0x11` 的**单颗** KTZ8866（HW EN TLMM GPIO62），且不得用导致面板/触控断电复位的序列。不要启用通用残留节点 Pixelworks Iris5（`qupv3_se2_i2c` = `/soc/i2c@988000`，I2C 0x26）。
6. 最小输入：在按键/音量键 GPIO 上实现菜单导航；触摸放到阶段 5，且全程保持 ABL 上电状态。
7. USB：DWC3 debug CDC-ACM 或原生 Apple USB；先保障日志可读。stock 调试串口为 `qupv3_se12_2uart`（`qup_uart@a90000`），可作早期诊断参考。
8. 在未确认 bootimg 参数前，仅用 `fastboot boot` 临时引导实验镜像，不执行 `fastboot flash`；确认回退键（Fastboot、EDL、官方包恢复）后才讨论持久化。

退出条件：继承的 ABL 画面/GOP 可正常显示且未破坏触控上电状态、可返回 Fastboot、能输出 DarwinBoot 交接日志且内存图不覆盖风险区。

## 阶段 2：XNU 内核早期启动

- 使用最小 Stage 1 defconfig：`ArmDTPlatform`、`ArmCpu`、`SoftwareAES`、`XnuPrelink`、`DarwinBoot`。
- 先 CPU0 + GICv3 + generic timer + PSCI，确认 `arm_init`、`PE_init_iokit`、`machine_lockdown`、BSD 初始化。
- 默认 `serial=3` 与 panic/帧缓冲输出；是否启用 panic screen 取决于 GOP 路径稳定。
- 验证 ADT `/chosen/chip-id = 0x8011`（来自 `ipados-17.7.11-21H461` profile，`32785`）、`unique-chip-id`、`dram-base/size` 与 memory-map；`0x164` 仅用于硬件 DTS 的 Qualcomm `qcom,msm-id`，不要写入 `/chosen/chip-id`。

退出条件：进入 XNU、稳定打印日志、无早期 panic，能回退 Fastboot。

## 阶段 3：存储与根卷

- 采用 `ShengUfs` 的 SM8250 适配：UFS host/PHY/ICE/SMMU、8-slot、GIC SPI 265、4 KiB CPU 页。
- 先只读访问 OS/SystemOS 窗口，验证 APFS 镜像、UUID 与 `/sbin/launchd`。
- 填好实测 `[userdata]` 后启用 `RamBlock` 持久 Data 与 `data-reset` 安装流程。
- 配置 `root_match_volume_uuid` 为 iPadOS 17.7.11 的 OS 卷 UUID；首次只读验证不写 UFS。

退出条件：真实 APFS root 挂载，SystemOS 联合挂载与 Data 初始化可复现，写窗口严格限制在 userdata 内。

## 阶段 4：CPU 多核、电源与基础桌面

- 启用 SM8250 SoC 的 SMP 补丁：4×A55 + 4×A77，必要时先 `smp=1` 之外的单核回退。
- 接入 EPSS 3-domain cpufreq 与 L3 投票；先从 SoC feed/已验证端口移植，核对 OPD 的电压/频率表。
- 接入 PM8150 RTC、按钮、电源 key，PM8150B battery/charger 初版；SC8547（`qupv3_se13_i2c` / `i2c@a94000`，I2C 0x6f，IRQ GPIO51，switch GPIO82）后续单独处理。
- 启用继承 GOP 的 `GopFramebuffer` + `AppleKeyStoreState` + `RamBlock`，输出到 iPadOS 桌面/Setup 路径；亮度按需走 `qupv3_se5_i2c` 上的 KTZ8866（0x11，HW EN GPIO62），不得触发面板/触控复位。

退出条件：8 核启动稳定、亮度/桌面显示、按键可控、Data 掉电持久化与正常重启。

## 阶段 5：触控

- 实现 `qupv3_se14_spi`（`spi@880000`，9.6 MHz）的 QUPv3 GENI SPI + NT36523 适配层，使用 OPPO `project_id 0x5223`、32×50、IRQ GPIO39（flags 0x2002）、1600×2560。
- 明确处理 **NOFLASH Host-Download + Incell TDDI**：overlay fragment 58 带 `firmware-data-0`，固件运行在 SRAM；先确认 UEFI/XNU 与 ABL 的上电交接，驱动须实现 Host-Download 或严格保持已有固件状态，不在启动过程中复位面板/TDDI。
- 先单指/基础触摸，再启用 `ShengHidInput`/等价 HID 输出、多点与手写笔（4×6，3200×5120）。
- 对比 elish 实测但不要直接复用其固件；锁定 OPD2101 面板状态与触控 FW。

退出条件：触摸映射、按压/释放、多点、休眠恢复后坐标正确。

## 阶段 6：GPU（Adreno 650）

- 选用有 A650 范围的 GPU 组件/板级代码（`AdrenoFirmware` + `AdrenoPM4` + `ArmSmmu4K` + A650 GMU/电源），不要选 A740 专属组件。
- 从官方包提取 A650 SQE/GMU/ZAP 等固件，核对 PAS/SPI 300/IOMMU streams；以实机 `speed-bin` 选择频率表（DTB 中 0=587、1=670、2=670、3=525 MHz，不得硬编码 587）。
- 先 CPU/GOP 显示，再 GPU 合成/零拷贝 scanout；验证 SpringBoard、Metal 应用与温控。

退出条件：Adreno 650 初始化、GPU 合成稳定，无持续 SMMU fault/GPU timeout。

## 阶段 7：QCA6390 Wi-Fi 与 Bluetooth

- Wi-Fi：PCIe/MHI/BHIe + QRTR/QMI + ath11k 固件 + `en0`。采用 j716f/alioth 已验证框架，替换 OPPO BDF/固件并核验 SMMU。
- Bluetooth：QCA6390 UART/IBS + 原生协议栈，传输已确认走 `qupv3_se6_4uart`（`qup_uart@998000`），复位 GPIO21；速率/流控以原厂配置核对。
- 无线控制引脚：`wlan-en` GPIO20、BT reset GPIO21、`sw-ctrl` GPIO124，PCIe perst GPIO79 / wake GPIO81。
- 先扫描、关联、DHCP，再测长时间吞吐；BT 先 HCI 初始化，再 BLE/经典配对。

退出条件：Wi-Fi 与蓝牙真实连接、重连和休眠恢复稳定。

## 阶段 8：音频、充电与传感器

- 音频：ADSP PIL/GLINK/APR，建立 `i2c2`（`i2c@990000`）上的 4×TFA98xx（0x35/0x34/0x37/0x36，DAI `tfa98xx-aif-2-35/34/37/36`，TDM port flag 1）+ OPPO 私有路由驱动，替换 j716f 的 4×CS35L41/Bolero 实现；stock DTBO 中的 WCD938x/Bolero 模板需实测确认实际耳机/麦克风路径，优先保证扬声器播放和最小录音路径。
- 充电/电量计：PM8150B SMB5 + SC8547（`qupv3_se13_i2c` / `i2c@a94000`，0x6f，IRQ GPIO51，switch GPIO82）+ OPPO 8360 mAh 电池曲线（最高电压 0x43e6d0，FG CV 0x10fe，电池 ID 68 kΩ）；验证插拔、温升、关机充电与过放保护。bq27541 节点在原厂 DTBO 中 disabled；手写笔无线充 `i2c@980000` 0x3b 后置。
- 传感器/手写笔无线充电/相机等非必要模块后置。

退出条件：音频、电池遥测与充电、基本 suspend/resume 在有保护条件下验证；无热失控/过充风险。

## 风险与回退

- **不可见黑屏**：先保留串口/CDC 日志与每次可回 Fastboot 的按键组合；阶段 1/2 不在无回退手段时持续刷写。
- **面板/触控耦合**：面板是 3-lane C-PHY Incell TDDI，NT36523 为 NOFLASH Host-Download；Stage 1 必须继承 ABL `cont_splash` GOP，避免因盲目复位 C-PHY/DSI 面板导致触控 SRAM 固件丢失。
- **内存覆盖**：OPD reserved-memory 多且重叠；`cont_splash` 关系到 GOP，`removed_region` 与 XBL/UEFI log 不能随意重用。以并集计算并做启动前一致性检查。
- **错误身份参数**：`[payload.adt].chip_id` 对应 `/chosen/chip-id`（Apple profile `iPad7,1` 的 `0x8011`）；`0x164` 只是硬件 DTS 的 Qualcomm `qcom,msm-id`。
- **固件来源**：只从本机官方包提取并记录 SHA-256；禁止把另一机型的 BDF/触控 FW/充电配置当成本机。
- **刷写风险**：BL 解锁不等于任意镜像都能启动；ABL 校验/槽位、AVB、userdata 与恢复包均需先准备。

