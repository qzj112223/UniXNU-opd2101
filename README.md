# UniXNU-opd2101

UniXNU **Format 2** device repository for the **OPPO Pad 1 (`OPD2101` / `OP5223`, Snapdragon 870 / `SM8250-AC`, 8 GB + 256 GB, Wi-Fi)** targeting **iPadOS 17.7.11 (`21H461`, `arm64`, 4 KiB page size)**.

> 当前状态：**阶段 7 第一版已实机验证通过**（4 GiB RAM、`GopFramebuffer` 1600×2560、`AppleKeyStore`、完整 `ShengUfs` APFS `SystemOS` + `OS` union 挂载、`/sbin/launchd` + `UMD_INIT` 全部跑通），下一步接入可写 APFS Data 卷（`data.dbr` / `NativeRamBlock`）以点亮 SpringBoard 图形界面。

## 仓库结构（UniXNU Format 2）

```text
board.toml                     # Format 2 板级清单（kernel/firmware/payload/bootimg/userdata）
configs/opd2101_defconfig      # 当前阶段 defconfig（含存储、显示与 owner 选项）
dts/opd2101.dts                # 板级设备树（基于 SM8250 DTSI）
feeds.toml                     # SM8250 SoC feed 配置
unixnu.lock                    # 上游固定 commit pin
porting.toml                   # 结构化 14 区域移植记录
proprietary-files.txt          # 固件输入清单与 SHA-256（不含任何厂商二进制）
package/display/               # GopFramebuffer (1600x2560) 与 AppleKeyStoreState 胶水
scripts/                       # 存储/显示构建脚本与官方 Format 2 打包入口
scripts/ci/                    # macOS APFS Data seed 生成脚本与锁定输入清单
.github/workflows/             # package.yml、porting-record.yml、data-seed.yml
tools/                         # boot/DTBO/FDT 静态拆包与校验脚本
```

## 已确认的硬件基线

| 子系统 | OPD2101 硬件事实 |
| --- | --- |
| 身份 | `OPD2101` / 项目号 `OP5223` / `oplus,dtsi_no = <0x5223>` / `qcom,board-id = <0x10008 0>` |
| SoC | SM8250-AC（kona v2.1，`qcom,msm-id = <0x164 0x20001>`），4×A55 + 3×A77 + 1×A77 prime |
| 内存 / 存储 | 8 GB + 256 GB；UEFI `High RAM 1` 连续 6 GiB（XNU 当前使用 4 GiB）；UFS 6 LUN × 4096 B |
| 双系统分区 | 非 A/B 设备：`sda11 userdata`（162.860 GiB，Android 独立保留），`sda12 unixnu`（64.000 GiB，iPadOS 独立分区） |
| 显示 | BOE `NT36523W` 双 DSI 3-lane C-PHY 面板，1600×2560，60/120 Hz，`KTZ8866` 背光（`qupv3_se5_i2c` `0x11`） |
| 触控 | Novatek `NT36523`（NOFLASH/Incell TDDI，`qupv3_se14_spi` `spi@880000`，IRQ GPIO 39） |
| GPU | Adreno 650（`Adreno650v3`）：KGSL `0x3d00000`，GMU `0x3d6a000`，SMMU `0x3da0000` |
| 无线 | QCA6390 Wi-Fi / Bluetooth；无蜂窝基带 |
| 音频 | 4× NXP TFA98xx（I2C `0x35/0x34/0x37/0x36`） |
| 电源 | PM8150 / PM8150B / PM8150L / PM8009，SMB5 + SC8547 |

更多硬件细节、实机只读测量与分阶段计划见 [`docs/hardware-baseline.md`](docs/hardware-baseline.md)、[`docs/device-measurements.md`](docs/device-measurements.md) 与 [`docs/porting-plan.md`](docs/porting-plan.md)。

## 实机 bring-up 进度

- **阶段 1–5（UEFI + GOP + 按键 + DarwinBoot + XNU `-v` 控制台）**：已实机验证通过。
- **阶段 6A（UFS 单流 64-bit DMA 读盘）**：使用单流 `native-ufs-stream=0xe0` 在 SM8250 上跑通 6 LUN 探测、识别 `SAMSUNG KLUEG8UH` 并读取 GPT。
- **双系统 64 GiB 物理分卷与 `SHNGROOT` 根镜像**：在 TWRP 完成双系统主/备 GPT 写入与 `Format Data`，`sda11`（Android，162.860 GiB）与 `sda12 unixnu`（iPadOS，64.000 GiB）物理隔离；已写入并校验 `21H461` `SHNGROOT`（`OS` + `SystemOS`）。
- **阶段 6B（完整 `ShengUfs` + APFS union + `/sbin/launchd`）**：已实机验证 `SystemOS` (`disk1s1`) 与 `OS` (`disk3s1`) APFS union 挂载成功，`/sbin/launchd`（PID 1）零崩溃加载 `dyld_shared_cache`，`UMD_INIT`（Persona 初始化）与 `com.apple.xpc.launchd` boot tasks 依次跑通。
- **阶段 7 第一版（4 GiB RAM + `GopFramebuffer` + `AppleKeyStore`）**：已实机验证通过：
  - `owned_memory_size = 0x100000000`（4 GiB，`High RAM 1`）正常启动，`mbinit` 内存池自动扩容至 `96 MB`；
  - `NativeLegacyDisplay`（`1600x2560 @ 0x9c000000`、`len=16384000`）成功注册到 `IORegistry` 并发布（`stage=10 dt=1 scale=0`、`pm stage=1/2/3 status=0x0`）；
  - `AppleKeyStore published (aks=1 sls=0)`。
- **SpringBoard 桌面（已点亮）**：`data-21H461.dbr` 由 GitHub Actions `macos-26` runner（[`.github/workflows/data-seed.yml`](.github/workflows/data-seed.yml)）生成，接 `NativeRamBlock` 解决 `/private/var` 只读；白苹果破局 = dts 给 CPU 节点补 `unixnu,cluster-type`（E/P 分簇，`bb39c87`）→ 锁屏 → 加 `offline-hid-auto-home` 合成手势 → 桌面（`97cc9c5`）。
- **触摸 NT36523**（`8255e57`）：SE14 SPI、GPIO40-43 mux 4、GPIO39 IRQ，固件取自 stock dtbo `firmware-data-0`。真手指上报待验证。
- **电池 PM8150B**（`eeca122`）：fg-gen4 + SMB5，实机 `4373mV 101mA`。
- **GPU Adreno 650**（`72eaa8b`、`c654f9c`）：1–9 阶段全绿（SMMU、cmd-db、GMU cold start、GX、GPUCTX/CP/SQE/Ring0）；ZAP 卡在 pil 段拷贝（待 outside-memory carveout 补丁）。
- **显示 `fb-gpu=1`**（`09249bc`）：NativeGOPPresenter handoff + 只读 DPU 观测；`dpu-scanout=2` 零拷贝直扫待做。
- **双系统引导**：倒置 BootShim —— 默认进 UniXNU 中文菜单（`iPadOS 17` / `安卓 16` / `重启` / `关机`）；选「安卓 16」→ `AndroidBoot.efi` 写 PM8150 SDAM(0x45)=0xA5 → PSCI 复位 → shim 清位直跳内嵌 Android 16 Image；Android 重启回菜单。BootShim / 打包脚本 / 中文菜单补丁见 [`opd2101-dualboot`](https://github.com/qzj112223/opd2101-dualboot)；UEFI 侧（按键、`AndroidBoot.efi`、UEFI 阶段 USB 串口 `Opd2101UsbConsoleDxe`）见 [`uefi-opd2101`](https://github.com/qzj112223/uefi-opd2101)。
- **待办**：`dpu-scanout=2`、GPU ZAP、背光 KTZ8866、WiFi/BT QCA6390、音频 TFA98xx、Data 卷扩容、真手指触摸验证、「滑动来关机」拖不动 bug。

## 本地校验

将官方 [UniXNU/UniXNU](https://github.com/UniXNU/UniXNU) 克隆到本仓库旁：

```sh
git clone https://github.com/UniXNU/UniXNU.git
git clone https://github.com/qzj112223/UniXNU-opd2101.git
cd UniXNU
./unixnu defconfig opd2101_defconfig -D ../UniXNU-opd2101 --os 17
./unixnu fetch -D ../UniXNU-opd2101
./unixnu status --json -D ../UniXNU-opd2101 --os 17
python3 scripts/porting-record.py check --device ../UniXNU-opd2101
```

## 生成 `data-21H461.dbr`（GitHub Actions）

本仓库包含 [`.github/workflows/data-seed.yml`](.github/workflows/data-seed.yml)，可在 GitHub 托管的 macOS runner 上使用官方 UniXNU 工具生成并校验纯净的 iPadOS 17.7.11（`21H461`）APFS Data seed 产物（不含任何个人数据或设备密钥）。

## References & Acknowledgements（引用与致谢）

本项目的架构规范、构建工具链与关键参考来自以下开源项目，特此致谢：

- **[UniXNU/UniXNU](https://github.com/UniXNU/UniXNU)** — 核心构建系统、`DarwinBoot`、Format 2 设备仓库规范、`GopFramebuffer` / `AppleKeyStoreState` 与 `porting-record.py` 校验工具。
- **[Denis0x00/UniXNU-j716f](https://github.com/Denis0x00/UniXNU-j716f)** 与 **[Denis0x00/uefi-j716f](https://github.com/Denis0x00/uefi-j716f)** — SM8250-AC 平台参考移植、显示/KeyStore 胶水设计参考，以及 macOS `data-seed.yml` 工作流与 `scripts/ci/` 脚本来源。
- **Project Mu / EDK2** 及所有开源社区贡献者。

## License

- 本仓库（`UniXNU-opd2101`）采用 **[MIT License](LICENSE)** 开源。
- 引用或源自上述上游项目（如 `UniXNU/UniXNU`、`Denis0x00/UniXNU-j716f`）的代码与脚本保留其原始许可（`BSD-2-Clause-Patent`），详见 [`NOTICE`](NOTICE)。
- 本仓库不包含任何 Apple 或 OPPO 的专有固件、镜像或设备转储文件。
