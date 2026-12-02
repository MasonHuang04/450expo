# tool_disonly

双击 `tool_disonly.cmd` 启动本地网页服务并打开 Chrome。页面地址是 [http://127.0.0.1:8767/](http://127.0.0.1:8767/)，串口由 Python 读取。通过启动脚本打开的命令窗口需要保持运行。

## 在 CubeIDE 构建和烧录

1. 在 CubeIDE 的原工程 `STM32G474RBT3_FW` 中修改 [mcu_acquisition_control.h](../STM32G474RBT3_FW/Core/Inc/mcu_acquisition_control.h#L47) 的 `APP_CHIRP_METHOD`。方法 8 对应 `CHIRP_METHOD_KAISER_BLUESTEIN_1024`。
2. 保存后右键原工程，点 **Build Project**。生成的 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf` 支持网页的五种模式。
3. 用 `STM32G474_DAPLink_DistanceOnly` 烧录。直接启动 Debug 时，CubeIDE 会按需构建原工程。

固件统一使用仓库根目录的 `STM32G474RBT3_FW`。`tool_disonly/firmware/STM32G474RBT3_FW` 保留为历史源码；其旧位置的 `tools/build_firmware.py` 现已转调根目录构建工具，支持方法 0–11，默认输出到根目录 `build/`。两个 DAPLink 配置都使用主工程的 `Debug/STM32G474RBT3_FW.elf`，并在启动下载前按需编译。

## 网页测距和波形调试

1. 如果旧查看器正在占用串口，先点「断开」。在本网页选择「USB-SERIAL CH340 (COM10)」并连接。
2. 选「仅距离 · 10 Hz」，再点「开始连续」。固件以 100 ms 为启动周期，上一轮完成后才开始下一轮；每轮从启动到距离输出的 100 ms 预算单独检查，超时会停止连续测距。每轮发 12 字节距离帧。页面显示实际接收频率、最近 60 秒趋势和无效帧数，支持拟合及 CSV 导出。
3. 停止连续后可选择 I/Q、原始 ADC、仅接收或短脉冲模式，按原工具的方式采集波形并查看频谱或削顶统计。

无效距离在 CSV 中留空。网页显示的是串口实收速率，板卡整轮耗时可通过 CubeIDE 的 `app_distance_max_us` 和 `app_distance_deadline_misses` 检查。

12 字节在 115200/8N1 下的线路发送时间约 1.04 ms。距离以整数微米传输，网页保留毫米小数；无效值和整轮超时有单独标记。停止、断开或连续 0.5 秒未收到新帧时，页面把最后的数值标为“上次距离／历史结果”，不把它继续当作当前测量；历史和 CSV 保留。重新收到帧后恢复实时显示，断流超过 2.5 秒时停止测距。

离线检查：`tests/test_distance_stream.py` 用实际 C 编码器验证 10000 帧的拆包、粘包、CRC 错误恢复，并用模拟时钟验证 10000 帧的 10 Hz 接收、精度、心跳、无效值、序号回绕和断流。`tests/test_web.py` 检查页面的历史结果标注与恢复。`firmware/tools/check_schedule.py` 分别检查约 100 ms 启动间隔（HAL Tick 分辨率 1 ms）和严格小于 100 ms 的整轮耗时，并检查发送超时及发送结束后才超预算的停止行为。这些测试不替代实板耗时验证。

12 字节仅距离帧不携带算法编号，页面显示“算法信息未随本帧上报。”。确认当前方法时，请采集一帧 I/Q 或原始 ADC；这两种帧包含编号。新增方法 10 为 Hann + FFT + 33 点 Local CZT，11 为 Kaiser β=4 + FFT + 33 点 Local CZT。方法 2、5 的直接 CZT 和方法 6、7 的 Bluestein 仍为 65 点，8、9 仍为 1024 点。更新查看器后请重启 Python 服务并刷新网页。

关闭最后一个查看器页面后，后台约 1.3 秒释放串口。刷新页面时，新页面会接续连接。浏览器异常退出时，后台在约 6 秒未收到页面轮询后释放串口。
