# tool_disonly

双击 `tool_disonly.cmd` 启动本地网页服务并打开 Chrome。页面地址是 [http://127.0.0.1:8767/](http://127.0.0.1:8767/)，串口由 Python 读取。通过启动脚本打开的命令窗口需要保持运行。

## 在 CubeIDE 构建和烧录

1. 在 CubeIDE 打开根目录的 `STM32G474RBT3_FW` 主工程，选择 **Debug** 构建配置。需要切换算法时，修改 [mcu_acquisition_control.h](../STM32G474RBT3_FW/Core/Inc/mcu_acquisition_control.h#L50) 中的 `APP_CHIRP_METHOD`。
2. 保存后右键原工程，点 **Build Project**。生成的 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf` 支持网页的五种模式。
3. 用 `STM32G474_DAPLink_DistanceOnly` 烧录。直接启动 Debug 时，CubeIDE 会按需构建原工程。

固件统一使用仓库根目录的 `STM32G474RBT3_FW`。`tool_disonly/firmware/STM32G474RBT3_FW` 保留为历史源码；其旧位置的 `tools/build_firmware.py` 现已转调根目录构建工具，支持方法 0–13，默认输出到根目录 `build/`。两个 DAPLink 配置都使用主工程的 `Debug/STM32G474RBT3_FW.elf`，并在启动下载前按需编译。

主工程固件包含 PC8 的测距指示灯。终端编译命令、HEX/ELF 路径和亮灭规则见 [PC8 测距指示灯](../README.md#pc8-测距指示灯)。

## 网页测距和波形调试

1. 如果旧查看器正在占用串口，先点「断开」。在本网页选择「USB-SERIAL CH340 (COM10)」并连接。
2. 选「仅距离」，再点「开始连续」。上一轮收发和距离计算结束后，主循环立即开始准备下一轮。UART4 在后台依次发送上一轮的距离与计时。所有算法共用这个流程，耗时超过 100 ms 的轮次也照常发出结果。
3. 停止连续后可选择 I/Q、原始 ADC、仅接收或短脉冲模式，按原工具的方式采集波形并查看频谱或削顶统计。

页面显示「发射到距离发完」的毫秒数、按该耗时换算的 Hz、本次最快有效轮次，以及电脑的「串口实收」Hz。板上计时从启动发射定时器到 UART 发完距离帧结束。下一轮采集准备可与上一轮 UART 发送重叠。串口实收 Hz 表示电脑实际收到距离帧的速率。

每个结果由 12 字节 `DR` 距离帧和同帧号的 14 字节 `DT` 计时记录组成。115200/8N1 下，两包共占用约 2.26 ms 的发送时间。`DT` 的耗时为 0 时表示板卡已停止。本页也能读取旧固件的距离帧，旧帧只有串口实收速率。

「保存距离记录 CSV」可保存最近 650 帧，包括算法编号、`round_us`（发射到距离帧发完的微秒数）和 `round_hz`（1000000 / round_us）。无效距离留空，其耗时仍记录。停止、断开或迟迟没有新帧后，页面标注「上次距离」。串口断流超过 2.5 秒会结束这次采集。

`firmware/tools/check_schedule.py` 用模拟时钟验证 14 种方法共用的测距流程、UART 与下一轮的重叠、温度更新、停止和发送错误。`tests/test_distance_stream.py` 和 `tests/test_web.py` 验证距离与计时的 CRC、按序号配对、页面与 CSV。实板耗时以下载后记录为准。更新后请重启 Python 服务并刷新网页。

关闭最后一个查看器页面后，后台约 1.3 秒释放串口。刷新页面时，新页面会接续连接。浏览器异常退出时，后台在约 6 秒未收到页面轮询后释放串口。
