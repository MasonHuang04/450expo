# 固件构建入口

当前使用的主工程是 `../../STM32G474RBT3_FW`，仅距离、Chirp I/Q、原始 ADC 和其他调试模式共用这一个工程。

本目录中的 `STM32G474RBT3_FW` 是历史独立副本，未继续同步算法和测温修正。CubeIDE 请打开主工程，并使用主工程内的 DAPLink 下载配置。

保留的 `tools/build_firmware.py` 已转调 `../../tools/build_firmware.py`，所有参数原样传递，支持方法 0–13 和 `--czt-points`。未指定 `--output` 时，ELF/HEX 生成在仓库根目录的 `build/`；不会编译本目录的历史源码。

`tools/check_schedule.py` 也验证主工程的调度代码，不访问板卡。
