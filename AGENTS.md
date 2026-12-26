# Device agent guide (opd2101)

本仓库负责 OPPO Pad 1（**OPD2101 / OP5223**，SM8250-AC，8 GB + 256 GB）的 UniXNU 移植配置、板级 DTS、固件输入、镜像组装与移植记录。目标固定为 **iPadOS 17.7.11-21H461 / arm64 / 4 KiB CPU 页**。

## 当前边界

- 这是静态分析后的 Stage 1 骨架，**不是可刷写镜像**。
- 不编造内存 bank 布局、SMMU stream、GPIO、固件哈希或 userdata GPT LBA；未知值保留为 TODO，并在真机只读采集后填写。
- 不把厂商内核、DTB/DTBO、固件、IPSW 或 Apple 二进制提交进 Git。
- 不把 j716f / elish / alioth 的板级地址、分区号、固件或其私有驱动直接当成本板事实。
- 不在没有用户确认和回退路径时刷写设备。

## 必须阅读

- 官方 UniXNU：[端口步骤](https://unixnu.com/porting/steps)、[设备仓库规范](https://unixnu.com/porting/device-repository)、[记录规范](https://unixnu.com/porting/records)、[UEFI 固件](https://unixnu.com/porting/uefi-firmware)、[UFS](https://unixnu.com/porting/ufs)
- 本仓库：`README.md`、`docs/hardware-baseline.md`、`docs/porting-plan.md`、`porting.toml`
- SoC feed：`feeds.toml` 固定的 `sm8250`，其 `README.md`、`soc.toml`、`dts/sm8250.dtsi`

## 选型规则

- `board.toml` 使用 `schema_version = 2`，数组字段为整体替换；修改 `components.include`、`config_fragments`、`patch_series` 时保留完整列表。
- `Adreno740`、`ShengUfs`、`ShengNovatekTouch` 当前目录条目面向 SM8550 或 sheng；不能直接作为 OPD2101 的已实现后端。后续采用 A650 / SM8250 UFS / NT36523 的板级实现或适配层。
- 音频是 4×TFA98xx + OPPO 私有链路，不可套用 j716f 的 CS35L41/Bolero 路由。
- 显示是 BOE NT36523W 双 DSI + KTZ8866 背光，不可套用 j716f 的 RM692E6 DCS 背光。
- Wi-Fi/BT 为 QCA6390（可参考 j716f/alioth 的 MHI/QRTR/ath11k 与蓝牙框架），仍需 OPPO 对应固件与校准数据。
- 本机为 Wi-Fi 版，cellular 保持 `not-applicable`。

## 修改流程

1. 修改相应区域后更新 `porting.toml` 的 `findings` / `evidence` / `status`；状态只能是 `planned`、`implemented`、`host-verified`、`device-verified`、`not-applicable`。
2. 脚本在 Linux/macOS 上用 `./unixnu defconfig ... -D <repo> --os 17`、`./unixnu status --json ...` 验证；Windows 可运行 TOML 与 Python 静态检查。
3. 用 `python3 scripts/porting-record.py check --device <repo>` 校验记录结构与组件区域覆盖。
4. 真实主机验证才写 `host-verified`，真机启动/回读才写 `device-verified`，并记录完整命令和 40 位修订号。
5. 固件先写入 `proprietary-files.txt`，经 `.cache/firmware` 导入并实测 SHA-256；绝不提交二进制本身。

## 当前下一步

1. 以 `uefi-j716f` 的架构为参照建立独立的 `uefi-opd2101`：基于 live FDT 保留区重写 MemoryMapLib（高 bank `[0xc0000000,0x280000000)` + 低 bank 保留），先继承 ABL `cont_splash` GOP，不盲复位面板/TDDI，并实现按键、USB debug 与交接。
2. 在用户明确确认后再重启到 Fastboot 采集 `fastboot getvar all`；在 `uefi-opd2101` 可构建后仅用 `fastboot boot` 验证 OPPO ABL 接受的 boot image 参数，再填写 `[bootimg.image]`。
3. `[userdata]` 已按实机 GPT 填写（`first_lba=2683400`, `last_lba=62153722`, `lba_bytes=4096`）；Stage 2 再实现 ShengUfs 适配并验证只读 OS/SystemOS 窗口。
4. 已盘点固件哈希（A650、QCA6390、NT36523 BOE、TFA98xx、VOOC）；驱动实现前仍需确认真实加载阶段、SMMU stream、DMA/电源时序。
5. 按 `docs/porting-plan.md` 逐阶段实现并记录证据；实机采集摘要见 `docs/device-measurements.md`。

