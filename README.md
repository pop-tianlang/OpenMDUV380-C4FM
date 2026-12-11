# OpenMDUV380 C4FM DN · v8 RC1 RX1

基于 OpenGD77 R20260131 的社区衍生固件，仅适用于 **TYT MD-UV380 标准 5 W 版**。支持 Yaesu System Fusion **DN（V/D Mode 2）** 语音，并保留 DMR/FM。此包不是 10 W Plus、MD-380、DM-1701 或 RC1-ZH 的固件，也不包含 VW、WIRES-X 或数据业务。

**当前发布包：** [`OpenMDUV380-C4FM-DN-v8-RC1-RX1.zip`](https://github.com/pop-tianlang/OpenMDUV380-C4FM/releases/download/v8-RC1-RX1/OpenMDUV380-C4FM-DN-v8-RC1-RX1.zip)，设备版本标识 `dn8-rx1`。固件 ZIP 作为 [v8-RC1-RX1 Release](https://github.com/pop-tianlang/OpenMDUV380-C4FM/releases/tag/v8-RC1-RX1) 附件单独发布；GitHub 自动生成的源码 ZIP **不是** CPS 刷机包。

- [发布说明、校验值与实机复测](docs/RELEASE-RX1.md)
- [从源码构建、打包和离线测试](docs/BUILD.md)
- [OpenGD77 原始说明与致谢](docs/upstream-README.md) · [许可证](license.txt)

## 源码目录

- [`MDUV380_firmware/`](MDUV380_firmware/)：固件源码、链接脚本、CubeIDE 工程和上游第三方许可声明。
- [`tests/c4fm/`](tests/c4fm/)：构建、打包及离线回归脚本。
- [`patches/`](patches/)：从 R20260131 到 RC1、再到 RX1 的原始补丁，仅供追溯；本仓库已经应用了两段补丁。

本版修复 C4FM 松开 PTT 后的接收恢复顺序。重建的 CPS 包与原 RX1 包逐字节一致，离线回归已覆盖同频和跨频段场景。离线结果不代表实机射频验证。

保留 OpenGD77 原许可证及第三方许可；上游许可证含非商业使用限制。本仓库不是 OpenGD77 官方发行，不提供 AMBE 声码器 donor。
