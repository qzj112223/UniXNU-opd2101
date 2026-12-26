# UniXNU-opd2101

OPPO Pad 1（**OPD2101 / OP5223**，骁龙 870 / **SM8250-AC**，8 GB + 256 GB）的 UniXNU **Format 2 移植骨架**，目标系统为 **iPadOS 17.7.11（21H461，arm64）**。

> 当前状态：已完成静态拆包、硬件盘点、实机只读测量（ADB + KernelSU root，未刷写/未重启）、Format 2 仓库骨架与本地校验。尚未构建出可启动镜像，也没有 `uefi-opd2101` 固件仓库。不要将本仓库内容直接刷入设备。

## 已确认的硬件基线

| 子系统 | OPD2101 事实（来自官方 Android 14 / ColorOS 14.0.0.1801 包） |
| --- | --- |
| 身份 | `OPD2101` / 项目号 `OP5223` / `oplus,dtsi_no = <0x5223>` / `qcom,board-id = <0x10008 0>` |
| SoC | SM8250-AC（kona v2.1，`qcom,msm-id = <0x164 0x20001>`），4×A55 + 3×A77 + 1×A77 prime |
| 内存/存储 | 8 GB + 256 GB；live `/memory` 低 bank `0x80000000+0x3bb00000`，连续高 bank `[0xc0000000,0x280000000)` 7 GiB（中间 69 MiB 空洞）；UFS 6 LUN × 4096 B，`userdata=sda11` LBA `2683400..62153722`（已写入 `[userdata]`） |
| 显示 | BOE `NT36523W` 双 DSI **3-lane C-PHY** 面板，1600×2560，60/120 Hz，24 bpp；live cmdline 选择非 `jw` timing；单颗 `KTZ8866` 背光位于 `qupv3_se5_i2c`（I2C `0x11`，HW EN TLMM 62） |
| 触控 | Novatek `NT36523`（NOFLASH/Incell TDDI）位于 `qupv3_se14_spi`（`spi@880000`），9.6 MHz，32×50，IRQ GPIO 39，支持手写笔（4×6，最高 3200×5120） |
| GPU | Adreno 650（`Adreno650v3`）：KGSL `0x3d00000`，GMU `0x3d6a000`，SMMU `0x3da0000`，IRQ SPI 300/304/305；实机 `gpu_speed_bin=2`，最高 **670 MHz** |
| 无线 | QCA6390 Wi-Fi / Bluetooth；`wlan-en` GPIO 20，BT reset GPIO 21，BT UART 为 `qupv3_se6_4uart` / `qup_uart@998000`；无蜂窝基带 |
| 音频 | 4× NXP TFA98xx（I2C `0x35/0x34/0x37/0x36`，位于 `i2c2` / `i2c@990000`），OPPO 私有音频机器驱动；不是 j716f 的 4×CS35L41 |
| 电源 | PM8150 / PM8150B / PM8150L / PM8009，SMB5 + SC8547（`qupv3_se13_i2c` / `i2c@a94000`，I2C `0x6f`），8360 mAh 电池配置 |

完整事实、DTB/DTBO 索引、保留内存清单、未验证项和参考端口见 [`docs/hardware-baseline.md`](docs/hardware-baseline.md)；实机只读测量摘要见 [`docs/device-measurements.md`](docs/device-measurements.md)；分阶段 bring-up 顺序见 [`docs/porting-plan.md`](docs/porting-plan.md)。

## 当前仓库内容

- `board.toml`：Format 2、schema 2；固定 SM8250-AC、iPadOS 17.7.11、4 KiB CPU 页；`[payload.adt].chip_id = 0x8011`（profile Apple T8011 身份），`[userdata]` 已填实机 GPT 值。
- `configs/opd2101_defconfig`：Stage 1（CPU/DT、软件 AES、prelinked XNU）最小配置。
- `dts/opd2101.dts`：引用 `soc:dts/sm8250.dtsi`，记录 OPD2101 的内存、保留区与板级事实。
- `feeds.toml` / `unixnu.lock`：社区 SM8250 SoC feed 与上游解析 pin。
- `porting.toml`：14 个结构化移植区域；configuration 为 `implemented`，cellular 为 `not-applicable`，其余为 `planned`（对应 area 的 findings 已同步实机测量）。
- `proprietary-files.txt`：固件输入清单、本机固件路径与 SHA-256，不包含任何厂商二进制。
- `tools/`：boot/DTBO/FDT 拆包与验证脚本，供复现静态证据。
- `scripts/package.sh`：官方未修改的 Format 2 打包入口（9,748 B）。
- `package/.gitkeep`：保留未来固件包目录。
- `.github/workflows/package.yml`：官方打包 action 形态；**当前会失败**，因为它引用的 `uefi-opd2101` 和 bootimg/userdata 测量值尚不存在，运行前必须改为实际仓库所有者并完成固件仓库。
- `LICENSE`：官方仓库的 `BSD-2-Clause-Patent` 文本。

## 本地校验（Linux/macOS）

将官方 UniXNU 放在本仓库旁：

```sh
git clone https://github.com/UniXNU/UniXNU.git
git clone <this-repository> UniXNU-opd2101
cd UniXNU
./unixnu defconfig opd2101_defconfig -D ../UniXNU-opd2101 --os 17
./unixnu fetch -D ../UniXNU-opd2101
./unixnu status --json -D ../UniXNU-opd2101 --os 17
python3 scripts/porting-record.py check --device ../UniXNU-opd2101
```

当前仓库没有可用的 `uefi-opd2101`，因此 `scripts/package.sh --os 17 --uefi ../uefi-opd2101` 还不能产出硬件镜像。macOS 主机才可执行依赖 Xcode / `hdiutil` 的完整 IPSW 步骤。

Stage 1 的显示原则是**保留 ABL 已建立的 `cont_splash` GOP**，不盲目复位面板或重新初始化 3-lane C-PHY/DSI：OPD2101 是 Incell TDDI，面板复位与 `TP-CS` 耦合，触控固件位于 NT36523 SRAM 中。实机内存图与面板时序变体已通过只读采集确认；UEFI GOP 的基址/stride/格式、最终 `MemoryMapLib` 与 OPPO ABL 对 UniXNU boot.img 的接受性仍需在 `uefi-opd2101` 阶段验证。

## 静态证据工具

原始官方包与反编译 DTS 不进入 Git。可在工作区用以下工具复现：

```powershell
python tools/unpack_bootimg.py D:\mCloudDownload\14.1801\boot.img <out>
python tools/dtbo_tool.py D:\mCloudDownload\14.1801\firmware-update\dtbo.img --out <out> --dts
python tools/fdt_bundle.py <out>\dtb.bin --out <out-dtb> --dts 36
```

来源哈希与解析值见 [`docs/firmware-provenance.json`](docs/firmware-provenance.json)。

