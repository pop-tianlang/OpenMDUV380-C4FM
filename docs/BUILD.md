# 构建和离线验证 RX1

在仓库根目录运行。此源码已应用 R20260131 → RC1 → RX1，不要再次打补丁。固件构建使用 **Windows、Python 3.12.10、Arm GNU Toolchain 13.3.Rel1（`arm-none-eabi-gcc` 13.3.1）**。编译只生成带空声码器槽的 ELF；不会刷写设备。

## 1. 构建 ELF

将 Arm GNU Toolchain 的 `bin` 加入 `PATH`，确认 `arm-none-eabi-gcc --version`，然后用 PowerShell 执行：

```powershell
$env:SOURCE_DATE_EPOCH = '1795708800'
python -B tests/c4fm/build_target.py --dn8rc1
$elf = 'MDUV380_firmware/build-c4fm-dn8rc1/OpenMDUV380-C4FM-DN-v8-RC1.elf'
```

`--dn8rc1` 和 ELF 文件名沿用构建目标名；本次编译写入的固件标识是 `dn8-rx1`。ELF 调试信息含构建路径，跨目录 ELF 哈希可不同；用打包后应用和 ZIP 的 SHA-256 核对交付一致性。

## 2. 打包并核对

在仓库外准备以下三个未修改的输入。源代码与标准版 ZIP 可从 [R20260131 下载索引](https://opengd77.eu/index.php?dir=MDUV380_DM1701_RT3S_RT84%2FR20260131%2F)的 `sources_and_tools` 与 `firmware` 目录取得。使用自己持有的 V26.45 donor，不把它加入仓库或 Release。

| 输入 | SHA-256 |
|---|---|
| `OpenGD77_MDUV380_DM1701_20260130.zip` | `97764b2cfe6ade4e6ecbbadcfa6dc8b62209e391ac0d05748a807b5031354aa9` |
| 标准 5 W `OpenMDUV380.zip` | `c438a654888a0688a9223c8faba669dbd20ac89a8c514c5bfa9f186457597e01` |
| `MD9600-CSV(2571V5)-V26.45.bin` | `d8a653307222e576ee416ab6d4704d14758fa71c1b0e826ffd840f26266cf11f` |

下面假定三个文件位于仓库旁的 `inputs` 目录。输出 ZIP 路径必须尚不存在。

```powershell
$inputs = (Resolve-Path ../inputs).Path
$sourceZip = Join-Path $inputs 'OpenGD77_MDUV380_DM1701_20260130.zip'
$stockZip = Join-Path $inputs 'OpenMDUV380.zip'
$donor = Join-Path $inputs 'MD9600-CSV(2571V5)-V26.45.bin'
$armBin = Split-Path -Parent (Get-Command arm-none-eabi-gcc.exe).Source
$out = Join-Path $inputs 'OpenMDUV380-C4FM-DN-v8-RC1-RX1.zip'
python -B tests/c4fm/package_rx_audio.py --variant dn8rc1 --elf $elf `
  --source $sourceZip --release $stockZip --donor $donor --arm-bin $armBin --output $out
Get-FileHash -Algorithm SHA256 -LiteralPath $out
```

打包脚本从已校验的官方源码 ZIP 临时取出、校验并运行上游清理工具；本仓库不托管预编译 EXE。donor 只用于加载器的离线模拟，不写入发布 ZIP。预期应用和 ZIP 哈希见 [发布说明](RELEASE-RX1.md#附件校验)。仓库中保留的上游 `prepare`/`prepare.bat` 不属于这条构建流程。

## 3. 测试松键后的接收

用测试环境安装 `unicorn==2.1.4` 与 `pyelftools==0.33`。将固定提交的 [F5ZOO 录样](https://raw.githubusercontent.com/f4exb/dsdcc/aafe8b34ddf1fa7bb98c4957dd5591e59bc6582d/samples/ysf_f5zoo.dis)另存为 `inputs/ysf_f5zoo.dis`；脚本自行校验其哈希。以下命令不连接电台：

```powershell
python -m pip install unicorn==2.1.4 pyelftools==0.33
$sample = Join-Path $inputs 'ysf_f5zoo.dis'
python -B tests/c4fm/test_post_ptt.py --elf $elf --donor $donor --f5zoo $sample
python -B tests/c4fm/test_post_ptt.py --elf $elf --donor $donor --f5zoo $sample --split
python -B tests/c4fm/test_rx_ownership.py --elf $elf
python -B tests/c4fm/test_cal_bounds.py --elf $elf
python -B tests/c4fm/test_mode_tx.py $elf $donor
python -B tests/c4fm/build_target.py --baseline
python -B tests/c4fm/test_multimode.py --elf $elf
```

## 补丁顺序与仓库差异

如需审查，在另一个目录解开原版源码，进入包含 `MDUV380_firmware` 的目录，按顺序对 `patches/` 中的 `OpenMDUV380-C4FM-DN-v8-RC1.patch` 和 `OpenMDUV380-C4FM-DN-v8-RC1-RX1.patch` 执行 `git -c core.autocrlf=false apply --check --whitespace=nowarn`，每段检查后用同命令去掉 `--check` 应用，再检查下一段。

相较于两段原始补丁重建结果，当前仓库整理了文档和发布目录，移出上游清理工具二进制，调整打包脚本的工具取用方式并同步测试版本标识，补入独立的松键接收回归。固件源文件内容保持不变。
