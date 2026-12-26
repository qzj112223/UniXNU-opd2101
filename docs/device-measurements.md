# OPD2101 实机只读测量记录

> 设备：OPPO Pad 1（OPD2101 / OP5223），SM8250-AC，**8 GB + 256 GB**，Bootloader 已解锁（`ro.boot.vbmeta.device_state=unlocked`，`verifiedbootstate=orange`，无 `ro.boot.slot_suffix`）。
> 目标系统：iPadOS 17.7.11（21H461，arm64，4 KiB CPU 页）。
> 采集方式：ADB（USB `VID_22D9&PID_2769`）连接后，经设备内置 KernelSU 的 `su -c` 只读读取；**未重启、未进入 Fastboot、未刷写、未改分区**。
> 原始证据保存在仓库外 `D:\macos\porting\opd2101\evidence\device\` 与 `...\root\`，不提交进 Git（`.gitignore` 排除 `evidence/`）。

## 0. 采集时的设备状态与限制

- 设备当前运行的不是官方 ColorOS 14 / Android 14，而是：
  - 版本：`OPD2101_16.0.10.600_OrenjiNeko(CN01)`（Android 16）
  - 内核：`4.19.325-BakaKernelOPlusLTS-OrenjiNeko+`（KernelSU 4.2.0-rc3-88-g548d1dda）
  - SELinux：`Enforcing`；普通 shell 不能读 `/proc/iomem`、`/proc/cmdline`、`/sys/firmware/fdt` 等，root 可读。
- 因此：
  - 版本、分区/GPT、live FDT 的硬件描述、sysfs 设备枚举等是**本机硬件证据**；
  - `/proc/iomem` 中内核代码、initrd、运行期 allocator 区间以及 dmesg 环形缓冲区受当前自定义内核与运行状态影响，**不能直接当作永久硬件 carveout 或最终 UEFI free memory map**；
  - 当前 dmesg 仅保留约 287,625 s 之后的 8,886 行（未包含完整开机早期日志）；`/sys/fs/pstore` 为空；
  - 尚未采集 Fastboot `getvar all`（设备处于 Android ADB 模式，未擅自 `adb reboot bootloader`）。

## 1. 系统身份与启动参数

- `ro.boot.platform_name=SM8250`，`ro.boot.platform_id=356`（`0x164`），`ro.boot.prjname=21027`，`ro.boot.hw_version=24`
- `ro.boot.bootdevice=1d84000.ufshc`，`ro.boot.baseband=mdm`，`ro.boot.enable_dm_verity=1`
- `ro.boot.dtbo_idx=31`，`ro.boot.dtb_idx=36`
- `/sys/devices/soc0/`：
  - `chip_name=SM8250`，`machine=SM8250_AC`，`revision=2.1`，`raw_id=195`
  - `soc_id=356`（`0x164`），`chip_family=0x5d`，`nproduct_id=0x412`
  - `nmodem_supported=0x0`，`raw_device_family=0x6`，`raw_device_number=0x8`，`raw_version=2`
  - `image_variant=OPD2101-user`
- live FDT 根节点：
  - `model = "Qualcomm Technologies, Inc. kona MTP"`
  - `compatible = "qcom,kona-mtp", "qcom,kona", "qcom,mtp"`
  - `qcom,msm-id = <0x164 0x20001>`，`qcom,board-id = <0x10008 0x0>`
  - `oplus,dtsi_no = <0x5223>`
- live cmdline 关键项（完整 1,859 B 在 `root/cmdline.raw`）：
  - `console=ttyMSM0,115200n8`
  - `earlycon=msm_geni_serial,0xa90000`
  - `androidboot.boot_devices=soc/1d84000.ufshc`
  - `msm_drm.dsi_display0=qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_video:`
  - `androidboot.panel_err=2`
  - `video=vfb:640x400,bpp=32,memsize=3072000`（仅虚拟 framebuffer 参数，不是真实面板分辨率）

## 2. 内存（live FDT 与 `/proc/iomem`）

### 2.1 live FDT `/memory`

| 起始 | 大小 | 结束（不含） | 说明 |
| --- | --- | --- | --- |
| `0x0_80000000` | `0x0_3bb00000` | `0x0_bbb00000` | 低 bank，约 0.933 GiB，含大量 bootloader/PIL/SMEM/splash 保留区 |
| `0x0_c0000000` | `0x0_c0000000` | `0x1_80000000` | 高 bank 第 1 段（3 GiB） |
| `0x1_80000000` | `0x1_00000000` | `0x2_80000000` | 高 bank 第 2 段（4 GiB），与上一段连续 |

- 低 bank 与高 bank 之间有 `0x4500000`（69 MiB）空洞：`0xbbb00000..0xbfffffff`。
- 后两段合并为连续 7 GiB：`[0xc0000000, 0x280000000)`。`dts/opd2101.dts` 现在只把这一个连续高 bank 导出给 Format 2 ADT 生成器；低 bank 不写入 ADT `/memory`，但仍必须在 UEFI `MemoryMapLib` 中保护其保留区，必要时再通过 DarwinBoot 的窗口外内存机制单独导出。

### 2.2 `/proc/iomem` 顶层 System RAM（运行态）

| 起始 | 结束（含） | 大小 |
| --- | --- | --- |
| `0x80600000` | `0x806fffff` | 1.000 MiB |
| `0x80894000` | `0x808fffff` | 0.422 MiB |
| `0x8d800000` | `0x8dbfffff` | 4.000 MiB |
| `0x8e21c000` | `0x8e2fffff` | 0.891 MiB |
| `0x98700000` | `0x9fdfffff` | 119.000 MiB |
| `0xa0000000` | `0xbbafffff` | 443.000 MiB |
| `0xc0000000` | `0xffbfffff` | 1020.000 MiB |
| `0xffc20000` | `0x27fffffff` | 6147.875 MiB |

- 顶层 System RAM 总计：`0x1e3830000` = **7.554871 GiB**
- 当前 Linux 嵌套 reserved 并集：`0x26af9000` = **0.604465 GiB**
- 扣除当前嵌套 reserved 后的上界：`0x1bcd37000` = **6.950405 GiB**（尚未扣 UEFI runtime/allocator/ACPI 等，且来自运行中自定义内核，不是最终 UEFI free map）

当前嵌套 reserved 合并区间（`root/memory_extract.json`）：

| 起始 | 结束（不含） | 大小 | 说明 |
| --- | --- | --- | --- |
| `0x9c000000` | `0x9e400000` | 36.000 MiB | `cont_splash_region`（35 MiB）与 `disp_rdump_region`、`dfps_data_region` 的合并 |
| `0xa0080000` | `0xa52cc000` | 82.297 MiB | 当前内核 code/data 等 |
| `0xafd06000` | `0xafdfb000` | 0.957 MiB | 运行期保留 |
| `0xaff07000` | `0xaffff000` | 0.969 MiB | 当前 load/initrd 相关 |
| `0xb0000000` | `0xb0400000` | 4.000 MiB | `ramoops` |
| `0xea000000` | `0xffc00000` | 348.000 MiB | 运行期保留 |
| `0x276c00000` | `0x277a00000` | 14.000 MiB | 运行期保留 |
| `0x277afc000` | `0x27fa00000` | 127.016 MiB | 运行期保留 |
| `0x27fa42000` | `0x27fbfb000` | 1.723 MiB | 运行期保留 |
| `0x27fbfd000` | `0x280000000` | 4.012 MiB | 运行期保留 |

live FDT `/reserved-memory` 与 base DTB #36 的固定保留区一致，重点确认：

- `cont_splash_region@9c000000`：`0x9c000000 + 0x2300000`（35 MiB）
- `disp_rdump_region@9c000000`：`0x9c000000 + 0x800000`（8 MiB，与 splash 重叠）
- `dfps_data_region@9e300000`：`0x9e300000 + 0x100000`（1 MiB）
- `kboot_uboot_logmem@9fe00000`：`0x9fe00000 + 0x200000`（2 MiB，`oplus,xbl_uefi_kbootlog`，`xbluefi-offset=0x1f7000`）
- `ramoops@b0000000`：`0xb0000000 + 0x400000`（4 MiB，`devinfo-size=0x1000`，`ecc-size=0`）
- `removed_region@80b00000`（205 MiB）、PIL/NPU/video/CVP/CDSP/SLPI/ADSP/SPSS、`cdsp_secure_heap` 地址与 base DTB 一致。

**仍待完成**：`uefi-opd2101` 的正式 `MemoryMapLib`、UEFI runtime/ACPI/heap/FD 布局和 `[payload.adt] owned_memory_size`（以及是否需要 `owned_memory_outside_ranges`）必须在固件仓库中按真机 UEFI 输出定稿，不能直接拿 Linux `iomem` 当 UEFI map。

## 3. UFS / GPT（只读解析）

- 控制器：`1d84000.ufshc`；6 个 LUN（`sda`..`sdf`），所有 LUN `logical_block_size = 4096`、`physical_block_size = 4096`、`optimal_io_size = 524288`。
- GPT 原始解析：`root/gpt_summary.json`（每个 LUN 前 34×4096 B 存于 `root/gpt_sd*.bin`，未入 Git）。
- `/proc/partitions` 数值单位为 KiB；`/sys/class/block/<dev>/size` 与 `blockdev --getsz` 为 512-byte sectors，不能当 4096-byte sectors。

| LUN | 设备 | 关键内容 |
| --- | --- | --- |
| LUN0 | `sda` | 主数据盘：`persist`、`misc`、`keystore`、`frp`、`cache`、`metadata`、`vm-system`、`rawdump`、`super`、**`userdata` p11** |
| LUN1 | `sdb` | `xbl` p1（6 MiB）、`xbl_config` p2（512 KiB） |
| LUN2 | `sdc` | 无分区表条目 |
| LUN3 | `sdd` | `ALIGN_TO_128K_1`、`cdt`、`ddr`、`mdmddr`、`engineering_cdt`、`ocdt`、`dinfo` |
| LUN4 | `sde` | 43 个分区，含 `aop`、`tz`、`hyp`、`modem`、`abl` p8、**`boot` p11**、`dtbo` p19、`vbmeta*`、`recovery` p26、`splash` p34、`logfs`、`logdump` 等 |
| LUN5 | `sdf` | `ALIGN_TO_128K_2`、`nonmodemst1/2`、`oplusreserve1..5`、`DRIVER`、`param` |

关键分区（LBA × 4096 B）：

- `boot` = `sde11`：LBA `79366..120325`，40,960 sectors，**167,772,160 B（160 MiB）**
- `dtbo` = `sde19`：LBA `120682..126825`，6,144 sectors，**25,165,824 B（24 MiB）**
- `userdata` = `sda11`：LBA `2683400..62153722`，59,470,323 sectors，**243,590,443,008 B（约 226.86 GiB）**
- 全盘 GPT **没有 `_a`/`_b` 槽位后缀**（`boot`、`dtbo` 等均为单分区）；已写入 `board.toml [userdata]`。
- `by-name` 映射确认：`boot -> /dev/block/sde11`、`userdata -> /dev/block/sda11`、`dtbo -> /dev/block/sde19`。

**注意**：记录 `[userdata]` 仅用于后续打包/窗口校验；Stage 1 未启用 UFS 驱动，未对任何分区写入。

## 4. GPU（Adreno 650）

live DTS 与 sysfs 确认：

- KGSL `qcom,kgsl-3d0`：`0x3d00000 + 0x40000`，IRQ SPI **300**（DT `<0 0x12c 4>`）
- GMU `qcom,gpu-gmu`：`kgsl_gmu_reg = 0x3d6a000 + 0x30000`，`pdc_cfg = 0xb290000 + 0x10000`，`pdc_seq = 0xb490000 + 0x10000`，IRQ **304**（hfi）/ **305**（gmu）
- GPU SMMU：`0x3da0000 + 0x10000`，`qcom,kgsl-smmu-v2`
- `nvmem-cells`：`qfprom@780000/gpu_speed_bin@419b`（bits 5,3）、`gpu_lm_efuse@45c8`
- 实读：
  - `gpu_speed_bin` 原始字节 = **`0x02`**；`thermal-speed-bin = 0x00`
  - `gpu_model = Adreno650v3`
  - `gpu_available_frequencies` = `670 587 525 490 441.6 400 305` MHz
  - `max_gpuclk = 670000000`，`max_clock_mhz = 670`
  - `gpu_lm_efuse` = `a3 c4 04 20`
- 结论：本机实际 **speed-bin 2**，最高 **670 MHz**。不得硬编码 587 MHz；DTB 中 speed-bin 映射为 0→587、1→670、2→670、3→525 MHz。
- 已发现的 A650 固件（`/vendor/firmware`，SHA-256 见 `proprietary-files.txt`）：
  - `a650_gmu.bin`（41,548 B）
  - `a650_sqe.fw`（31,632 B）
  - `a650_zap.b00/.b01/.b02/.elf/.mdt`

## 5. 显示与触控（运行态确认）

### 5.1 面板与显示服务

- live cmdline 选择 **`qcom,mdss_dsi_nt36523w_boe_b6_oslo_2560_1600_video`**（**不带 `jw`** 的 BOE timing），排除了两套 BOE timing 的歧义。
- `wm size`：`Physical size: 1600x2560`；`wm density`：`330`
- SurfaceFlinger：物理 `1600x2560`，逻辑旋转 `2560x1600`，支持刷新率 `120.00001 Hz` / `60.000004 Hz`，HWC display 0 为 internal（`port=129`，`pnpId=QCM`）。
- dmesg 可见 `hactive=1600, vactive=2560, fps=120`，`dsi-ctrl-0: IRQ 542`、`dsi-ctrl-1: IRQ 543`，以及 `nt36523 lcd start resume touch`。
- I2C 枚举显示 `5-0011 ktz8866` 已绑定 `ktz8866` 驱动；`4-0026 iris5` 存在节点但**没有绑定驱动**，且不是 OPD2101 面板依赖，仍按通用 DTBO 残留处理。
- **未测**：ABL/UEFI 继承的 GOP 帧缓冲基址、stride、像素格式、翻转方式；需在 `uefi-opd2101` 中通过实际 UEFI 输出确认。

### 5.2 触控与输入设备

- SPI：`/sys/bus/spi/devices/spi0.0`
  - `modalias = spi:nf_nt36523`，driver = `novatek,nf_nt36523`，位于 `soc/880000.spi`（`qupv3_se14_spi`）
- `/dev/input/event1` `touchpanel`：
  - `ABS_MT_SLOT` 0..9，`ABS_MT_POSITION_X` 0..1599，`ABS_MT_POSITION_Y` 0..2559
  - `BTN_TOUCH`、`INPUT_PROP_DIRECT`
- `/dev/input/event3` `touchpanel_pen`：
  - `ABS_X` 0..3199，`ABS_Y` 0..5119，`ABS_PRESSURE` 0..4095
  - `BTN_DIGI`、`BTN_STYLUS`、`BTN_STYLUS2`
- 按键/传感器：
  - `event0` `qpnp_pon`：`KEY_POWER`、`KEY_VOLUMEUP`
  - `event4` `gpio-keys`：`KEY_VOLUMEUP`、`KEY_VOLUMEDOWN`
  - `event5/6` `oplus,simulated_hall_1/2`：`SW_PEN_INSERTED`
  - `event7/8`：耳机插孔/按键 jack
- 已发现的触控固件（`/odm/firmware/tp/21027/`，项目号 21027 与本机 `ro.boot.prjname` 一致）：
  - `FW_NT36523_BOE.bin`（200,912 B）
  - `FW_NT36523_BOE_FAE.bin`（200,704 B）
  - `FW_NT36523_BOE_TEST.bin`（200,704 B）
  - `LIMIT_NT36523_BOE.img`（121,612 B）
  - 另有 `FW_S6SY792_SAMSUNG*.bin` / `LIMIT_S6SY792_SAMSUNG.img`，属于同项目另一种面板方案；本机 live cmdline 选择 BOE NT36523W，不应使用 Samsung 固件。
- **未测**：触控固件运行版本字符串、Host-Download 握手细节；保持“不重置面板/TDDI、不丢失 SRAM 固件”的约束。

## 6. I2C / SPI / 电源运行态枚举

I2C（`root/i2c_devices.txt`）：

| 总线 | 地址 | 名称 | 绑定驱动 |
| --- | --- | --- | --- |
| `i2c-2` (`0x990000`) | `0x34/0x35/0x36/0x37` | `tfa98xx` | `tfa98xx` |
| `i2c-3` (`0x980000`) | `0x3b` | `pencil-wireless-cha` | `p9418-charger` |
| `i2c-4` (`0x988000`) | `0x08/0x09` | `i2c-pmic` | `i2c_pmic` |
| `i2c-4` | `0x26` | `iris5` | 无 |
| `i2c-5` (`0x994000`) | `0x11` | `ktz8866` | `ktz8866` |
| `i2c-6` (`0xa94000`) | `0x6f` | `sc8547-master` | `sc8547-charger` |
| `i2c-7` (`0x884000`) | `0x43` | `fsa4480-i2c` | `fsa4480-driver` |
| `i2c-7` | `0x64` | `rtc6226` | 无 |
| `i2c-8` | — | `sde_dp_aux` | — |

电源（`root/power_supply.txt`）：

- `/sys/class/power_supply/`：`ac`、`battery`、`bms`、`main`、`pc_port`、`usb`、`wireless`
- `bms` battery type：`5482924_oppo_oslo_8360mah_averaged_masterslave_nov3rd2021`
- `CHARGE_FULL_DESIGN = 8431000` uAh，`VOLTAGE_MAX_DESIGN = 4450000` uV
- 采集时设备正在充电（约 15%、USB 5V/500mA），动态读数不写入固定硬件参数。
- 发现 OPPO 充电固件：`/odm/firmware/fastchg/21027/oplus_vooc_fw_rt5125.bin`（11,240 B）与 `charging_thermal_config_default.txt`、`/odm/firmware/tfa98xx.cnt`（5,127 B）。

## 7. 无线固件清单（只读）

- `/vendor/firmware_mnt/image/qca6390/`：
  - `bdwlan.elf`（与 `bdwlan.e01` 等同一 57,932 B 系列）
  - `bdwlan.e01`..`bdwlan.e19`、`bdwlan.e1a`、`bdwlan.e25`
  - `Data.msc`、`amss20.bin`、`m3.bin`
- `/vendor/etc/wifi/qca6390/WCNSS_qcom_cfg.ini`
- `/vendor/firmware/wlan/qca_cld/qca6390/WCNSS_qcom_cfg.ini` 是指向 `/vendor/etc/wifi/qca6390/WCNSS_qcom_cfg.ini` 的符号链接；`wlan_mac.bin` 指向 `/mnt/vendor/persist/qca6390/wlan_mac.bin`（每机校准/MAC 数据，**不得**从别机复制或提交）。
- 这些文件的 SHA-256 已记录于 `proprietary-files.txt`（仅记录来源与哈希，不提交二进制）。

## 8. 复现命令示例

原始采集通过 ADB 与 KernelSU root 完成，核心命令：

```powershell
$adb = 'D:\macos\porting\opd2101\cache\pt_extract_20261226\platform-tools\adb.exe'
& $adb devices -l
& $adb -s <serial> shell "su -c 'cat /proc/cmdline; cat /proc/iomem; cat /proc/partitions; cat /sys/devices/soc0/machine'"
& $adb -s <serial> shell "su -c 'cat /sys/firmware/fdt'" > live.fdt   # 需二进制安全重定向
& $adb -s <serial> shell "su -c 'sha256sum /vendor/firmware/a650_* /vendor/firmware_mnt/image/qca6390/*'"
```

> `live.dts` 约 2.37 MB，由 `pyfdt` 从 `live.fdt` 转换得到；其中超大二进制属性（如 `firmware-data-0`）不要整行打印。`cmdline_printable.txt` 已失效，应以 `root/cmdline.raw` 或本页摘要为准。
