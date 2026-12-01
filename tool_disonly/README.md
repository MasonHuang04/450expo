# tool_disonly

双击 `tool_disonly.cmd` 启动本地网页服务并打开 Chrome。页面地址是 [http://127.0.0.1:8767/](http://127.0.0.1:8767/)，串口由 Python 读取。通过启动脚本打开的命令窗口需要保持运行。

## 在 CubeIDE 构建和烧录

1. 在 CubeIDE 的原工程 `STM32G474RBT3_FW` 中修改 [mcu_acquisition_control.h](../STM32G474RBT3_FW/Core/Inc/mcu_acquisition_control.h#L47) 的 `APP_CHIRP_METHOD`。方法 8 对应 `CHIRP_METHOD_KAISER_BLUESTEIN_1024`。
2. 保存后右键原工程，点 **Build Project**。生成的 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf` 支持网页的五种模式。
3. 用 `STM32G474_DAPLink_DistanceOnly` 烧录。直接启动 Debug 时，CubeIDE 会按需构建原工程。

## 网页测距和波形调试

1. 如果旧查看器正在占用串口，先点「断开」。在本网页选择「USB-SERIAL CH340 (COM10)」并连接。
2. 选「仅距离 · 10 Hz」，再点「开始连续」。新版固件以 83 ms 为启动目标，上一轮完成后才开始下一轮，100 ms 整轮保护继续有效。每轮发 12 字节距离帧。页面显示实际接收频率、最近 60 秒趋势和无效帧数，支持拟合及 CSV 导出。
3. 停止连续后可选择 I/Q、原始 ADC、仅接收或短脉冲模式，按原工具的方式采集波形并查看频谱或削顶统计。

无效距离在 CSV 中留空。网页显示的是串口实收速率，板卡整轮耗时可通过 CubeIDE 的 `app_distance_max_us` 和 `app_distance_deadline_misses` 检查。

12 字节仅距离帧不携带算法编号，页面显示“算法信息未随本帧上报。”。确认当前方法时，请采集一帧 I/Q 或原始 ADC；这两种帧包含编号。新增方法 10 为 Hann + FFT + 33 点 Local CZT，11 为 Kaiser β=4 + FFT + 33 点 Local CZT。方法 2、5 的直接 CZT 和方法 6、7 的 Bluestein 仍为 65 点，8、9 仍为 1024 点。更新查看器后请重启 Python 服务并刷新网页。

关闭最后一个查看器页面后，后台约 1.3 秒释放串口。刷新页面时，新页面会接续连接。浏览器异常退出时，后台在约 6 秒未收到页面轮询后释放串口。
