# 450expo · STM32 超声波 Chirp 测距

STM32G474RBT3 发射 38–42 kHz 的线性扫频，采集超声回波并在 MCU 上估计往返时间和距离。Python 上位机通过 UART 接收测距结果和波形，在本地浏览器中显示距离、温度、波形和频谱。

## 工作原理

1. **发射与采样。** MCU 先启动 ADC1 的 DMA 采集，由 TIM15 以 500 kS/s 触发 ADC，每帧采 16,384 个 12 位点，时长约 32.77 ms。随后 HRTIM1 Timer B 通过 DMA 更新周期和比较寄存器，生成 20 ms 的发射扫频。固件用接收 DMA 的已采样点数记录发射起点，供后续解调对齐。
2. **解调与滤波。** MCU 对回波去均值，用本地扫频参考做正交混频。回波延迟为 $\tau$ 秒时，低频拍频的绝对值满足 $|f_b| \approx S\tau$，其中 $S=(42\,000-38\,000)/0.02=200\,000\ \mathrm{Hz/s}$。I、Q 分别经过 129 抽头、5 kHz FIR，再抽取 16 倍，得到 31.25 kS/s 的 1,024 对 I/Q。
3. **估计距离。** 给 I/Q 加 Kaiser 窗（$\beta=4$），做 1,024 点 FFT，在对应 100–1,500 mm 的频带内寻找功率峰，再用峰及相邻两格的对数功率做三点插值。用公式 $R=c|f_b|/(2S)$ 得到单程候选距离，分母中的 2 来自超声往返。
4. **温度补偿。** ADC5 默认通过 PB14/OPAMP5 读取 NTC2，按 1 秒周期调度，声学收发忙时延后。每帧开始时锁存温度和声速，以 $c=331.3+0.606T$（m/s，$T$ 为摄氏度）换算距离。外部温度不可用时，默认按 343 m/s 估算并标记未温补。
5. **串口回传。** UART4 使用 115200、8N1。默认 Chirp 帧由帧头、1,024 对有符号时域 I/Q 和 CRC16 校验值组成。帧头带 MCU 估计的拍频、声速和温度。网页用拍频与声速保留距离的小数位，并显示本帧使用的温度。

| 要看什么 | 代码 |
| --- | --- |
| 主循环、收发调度和 UART 回传 | [main.c](STM32G474RBT3_FW/Core/Src/main.c) · [mcu_acquisition_control.c](STM32G474RBT3_FW/Core/Src/mcu_acquisition_control.c) |
| 混频、滤波、FFT、测距 | [rx_processing.c](STM32G474RBT3_FW/Core/Src/rx_processing.c) |
| ADC5 测温与声速换算 | [temperature_monitor.c](STM32G474RBT3_FW/Core/Src/temperature_monitor.c) · [temperature_compensation.c](STM32G474RBT3_FW/Core/Src/temperature_compensation.c) |
| 串口帧解析、本地服务和网页 | [rx_protocol.py](tools/rx_waveform/rx_protocol.py) · [rx_viewer.py](tools/rx_waveform/rx_viewer.py) · [viewer.html](tools/rx_waveform/viewer.html) |

## 用 STM32CubeIDE 编译固件

1. 克隆仓库并打开 STM32CubeIDE。用 **File → Import… → General → Existing Projects into Workspace**，在 **Select root directory** 选择仓库中的 `STM32G474RBT3_FW/`。
2. 勾选 `STM32G474RBT3_FW` 工程后点击 **Finish**。项目配置和 HAL/CMSIS 源码已随仓库提供，直接构建现有工程即可。
3. 右键工程，选 **Build Configurations → Set Active → Debug**，再点 **Build Project**。生成 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf`。选择 **Release** 时，产物位于 `Release/`。
4. 工程目标为 STM32G474RBTx，使用 Cortex-M4 硬浮点。CubeIDE 的 Debug、Release 和命令行构建对 `rx_processing.c`、`chirp_bluestein.c` 使用 `-O2`，其余 C 文件使用 `-Os`。使用随仓库提供的 `STM32G474RBTX_FLASH.ld`，应用位于从 `0x08000000` 开始的首个 64 KiB Flash 区间。[STM32CubeIDE 工程文档](https://dev.st.com/stm32cube-docs/stm32cubeide/2.3.0/en/docs/markup/QuickStart_Guide/QuickStart_Workspace.html)

## 在终端手动编译固件

需要 Python 3.10 或更高版本和带 Newlib Nano 的 Arm GNU Toolchain。可使用独立安装的工具链，也可使用 CubeIDE 随附的 `arm-none-eabi-gcc`、`arm-none-eabi-objcopy`、`arm-none-eabi-size`。[Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)

在仓库根目录运行。

```sh
python tools/build_firmware.py
```

若编译器尚未加入 `PATH`，用 `--gcc` 指定该工具链的 `arm-none-eabi-gcc` 可执行文件。Windows 示例中的路径请替换为自己的安装位置。

```powershell
python tools/build_firmware.py --gcc "<工具链 bin 目录>/arm-none-eabi-gcc.exe"
```

脚本从 C/汇编源码编译并链接，在 `build/` 生成 `STM32G474RBT3_FW.elf`、`STM32G474RBT3_FW.hex` 和链接映射文件 `STM32G474RBT3_FW.map`。编译阶段只需要电脑上的工具链。

## PC8 测距指示灯

LED1 接在 PC8，高电平点亮。上电时熄灭，完成第一帧 Chirp 测距后点亮，之后每完成一帧翻转一次。连续 2 秒没有新帧就熄灭，再完成一帧后重新点亮。仅距离、Chirp I/Q 和 Chirp 原始 ADC 模式都使用这套规则。计时由主循环处理。 [PC8 和超时逻辑](STM32G474RBT3_FW/Core/Src/gpio.c)

按上文的 CubeIDE 流程构建主工程，产物位于 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf`，随后可用 [DAPLink](#通过-daplink-烧录) 下载。

也可以在仓库根目录用以下命令将产物放在独立目录。工具链未加入 `PATH` 时，按上文加 `--gcc`。

```powershell
python tools/build_firmware.py --output build/rx_activity_led
```

生成文件为 `build/rx_activity_led/STM32G474RBT3_FW.hex` 和同目录的 `STM32G474RBT3_FW.elf`。

## Local CZT：蝶形 FFT 粗搜与直接 DFT 细搜

方法 2（Hann）和方法 5（Kaiser β=4）的 `CHIRP_CZT_POINTS` 默认 **65**，包含两端共 64 个间隔。方法 10、11 固定为 33 点。方法 6、7 的 Bluestein 保持 65 点，8、9 保持 1024 点。当前选中的 `APP_CHIRP_METHOD` 保留。

计算流程为：1024 对 I/Q → 加窗 → 1024 点基 2 蝶形 FFT 粗搜 → 粗峰附近逐频点直接 DFT 细搜。细搜恢复原实现：每个候选频率遍历 1024 个加窗样本，使用 Q15 正余弦查表与 64 位整数累加，比较频谱功率选峰。细搜不使用蝶形归并，也不调用 Bluestein；两种方法保持独立。每帧只生成一次加窗输入的既有优化保留。

65 点在完整一个粗 FFT bin 内的步长约 0.4768 Hz，对应 343 m/s 下约 0.4089 mm 的距离网格；这不是实测精度保证。直接 DFT 的工作量仍随点数近似线性增长，65 点版本能否满足整轮 100 ms 必须实板计时，不能由网格间距推断。

```powershell
python tools/build_firmware.py --method 2 --output build/hann_local_czt65
python tools/build_firmware.py --method 5 --output build/kaiser_local_czt65
```

编译时可用 `--czt-points` 覆盖方法 2、5。帧头只携带方法编号，没有细搜点数，须以实际下载固件为准。可用 `tools/verify_local_czt.py` 验证当前直接 DFT；此前浮点蝶形归并的试验已撤回，其速度与数值报告不代表当前代码。

修改前版本仍保存在 [GitHub 备份分支](https://github.com/MasonHuang04/450expo/tree/backup/pre-local-czt-fft-20261202-171112)。这次恢复只改源码与说明，没有编译或烧录 MCU 固件。原有 100 mm 下限可能因整数截断得到 99 mm 并判无效，相关门限保持原样。

## 新增固定 33 点 Local CZT：方法 10、11

| 编号 | `APP_CHIRP_METHOD` | 窗口 | 细搜点数 |
| --- | --- | --- | ---: |
| 10 | `CHIRP_METHOD_HANN_CZT_33` | Hann | 33 |
| 11 | `CHIRP_METHOD_KAISER_CZT_33` | Kaiser β=4 | 33 |

两种方法沿用同一套混频、低通、抽取及 1024 点粗 FFT，在粗峰附近 ±0.5 bin 内直接计算 33 个 CZT 频点。33 点包含两端，共 32 个间隔；完整区间的步长约为 0.9537 Hz，在 343 m/s 下对应约 0.8178 mm 的距离网格。接近测距上下限时，搜索区间会被裁窄。网格间距不等于实际精度。

方法 10、11 的点数固定为 `CHIRP_CZT_FIXED33_POINTS`，不受方法 2、5 的 `CHIRP_CZT_POINTS` 配置影响。方法 2、5 默认 65 点，方法 6、7 仍为 65 点，方法 8、9 仍为 1024 点。选择新方法时只计算一次 33 点直接细搜。默认选中的 `APP_CHIRP_METHOD` 不因新增方法而改变。

```powershell
python tools/build_firmware.py --method 10 --output build/hann_local_czt33
python tools/build_firmware.py --method 11 --output build/kaiser_local_czt33
```

CubeIDE 中在 `STM32G474RBT3_FW/Core/Inc/mcu_acquisition_control.h` 选择相应宏后构建。I/Q 与原始 ADC 帧携带编号，两个查看器会显示 `Hann / Kaiser β=4 · FFT + 局部 CZT (33)`；更新后需重启查看器并刷新网页。12 字节仅距离帧没有算法字段，页面会显示算法信息未上报，不能据此判断正在运行哪种方法。

当前使用 `tools/verify_local_czt.py` 检查直接 DFT 细搜；`verify_local_czt33_methods.py` 可对照相同点数配置的历史快照检查方法选择与 I/Q。33 点版本的整轮耗时仍需实板测量，不能仅依据点数宣称达到 10 Hz。

## 先前的 CZT 提速记录（2026-12-02）

直接 Local CZT（方法 2、5、10、11）现在每轮细搜只生成一次 1024 点加窗 I/Q，再复用它计算各个频点。原来 33/65 点方法会分别重复加窗 33/65 次。粗 FFT 的峰值和噪声统计先保存，随后复用原有 FFT 缓冲区，不额外分配 8 KiB RAM。Q15 正弦插值中有界的乘法改为 32 位整数，舍入规则保持一致。

Bluestein（方法 6–9）的 2048 点 FFT 旋转系数保存为约 8 KiB Flash 常量，省去每次 FFT 的 2047 组三角函数计算。卷积核的 FFT 按“带方向的频率步长 + 输出点数”复用；首次调用或网格参数变化时仍计算三次 FFT，命中缓存时只需两次。缓存包含数学系数，不包含上一帧回波；每次重新清零信号缓冲区并读取当前 I/Q。33/65/1024 点、窗函数、搜索范围与 1024 点方法的双精度峰顶复核保持现有设置。

验证报告 `build/local_czt33_methods_verification.json` 中，原有方法和六方法比较入口的 253 组结果/IQ 与新增前一致；新增方法的 46 组输出与旧实现的 33 点配置一致，216 组独立 NumPy DFT 选峰一致。`build/czt_speed_verification.json` 检查了 28 组缓存命中/失效序列频谱和 80 组交替帧，均与不缓存的提速前实现逐项一致。`build/czt_speed_bluestein_verification.json` 包含 SciPy CZT 频谱对照以及方法 6–9 各 705 帧合成输入验证。

主机耗时只用于判断实现趋势。实板请用「仅距离」记录首次测量、目标变化和温度更新期间的耗时，并用连续收到的有效结果计算更新率。

## 仅距离模式温度更新修正（2026-12-02）

Kaiser 33 点（方法 11）的一次固定目标实测中，I/Q 帧的拍频持续为 496.864 Hz，距离末位的变化来自温补声速；切到仅距离后，108 个连续帧均为 435.586 mm。两条路径调用同一 DSP，距离换算也等价，仅距离保留 0.001 mm、页面显示两位小数，因此这不是取整成毫米或页面不刷新。

原因是仅距离的测温启动条件要求剩余时间大于 `APP_TEMPERATURE_ADC_TIMEOUT_MS + 2`，即 12 ms。实测 DSP 约 62.29 ms，采集加处理和输出已经接近 100 ms，帧间一直没有这段余量，温度采集被持续推迟。温度尚未过期时，系统反复使用同一份温度，拍频又落在相同网格上，距离便保持不变。

现在仅距离帧在 RX/TX 都停止后、DSP 开始前尝试启动到期的 ADC5 扫描。ADC5 通过中断完成采样，CPU 同时计算当前距离。DSP 完成后发布温度供下一帧使用，当前帧使用发射前保存的温度。测温周期为 1000 ms。

## 仅距离连续测量

每轮完成后即进入下一轮流程，原来的 100 ms 启动间隔和整轮停流限制已移除。MCU 在 UART 发完距离帧后记录从发射开始的耗时，并发送带同一序号及算法编号的计时记录。网页显示该轮耗时、换算频率及串口实收频率，CSV 可直接保存这些数据。用 CubeIDE 的 `app_distance_frame_us` 和 `app_distance_max_us` 可查看最近一轮及本次连续测量的最慢轮次。详细说明见 [tool_disonly](tool_disonly/README.md)。

## 选择新增的 Bluestein CZT

算法编号 6 为 Kaiser β=4 + FFT 粗搜 + Bluestein CZT，编号 7 为 Hann + FFT 粗搜 + Bluestein CZT。每种方法的粗搜和细搜使用同一组 Q15 窗系数。两者当前在粗峰附近 ±0.5 bin 内计算 65 个频点，输入为 1024 对 I/Q，卷积在首次调用时使用两个正向 2048 点 FFT 和一个逆 FFT；卷积核缓存有效时省去核的正向 FFT。含两端的细搜网格共有 64 个间隔，频率步长约 0.4768 Hz，对应 343 m/s 下约 0.4089 mm 的距离网格。实际精度还取决于回波、噪声和标定。

另设算法 8（Kaiser β=4）和算法 9（Hann），使用 FFT 粗搜后的 1024 点 Bluestein 细搜。含两端的 1024 个频点形成 1023 个间隔，步长约 0.02983 Hz，在 343 m/s 下对应约 0.02558 mm。它们在峰顶附近至多五个网格点用双精度复核功率，以减小密集网格上的舍入影响。

算法 12（Kaiser β=4）和算法 13（Hann）使用同一卷积实现，在相同细搜区间内取 33 点。完整区间的步长约 0.954 Hz，在 343 m/s 下对应约 0.818 mm 的距离网格。线性卷积长为 1024 + 33 − 1 = 1056，仍使用 2048 点 FFT。

| 编号 | `APP_CHIRP_METHOD` | 窗口 | 细搜点数 |
| --- | --- | --- | ---: |
| 6 | `CHIRP_METHOD_KAISER_BLUESTEIN` | Kaiser β=4 | 65 |
| 7 | `CHIRP_METHOD_HANN_BLUESTEIN` | Hann | 65 |
| 8 | `CHIRP_METHOD_KAISER_BLUESTEIN_1024` | Kaiser β=4 | 1024 |
| 9 | `CHIRP_METHOD_HANN_BLUESTEIN_1024` | Hann | 1024 |
| 12 | `CHIRP_METHOD_KAISER_BLUESTEIN_33` | Kaiser β=4 | 33 |
| 13 | `CHIRP_METHOD_HANN_BLUESTEIN_33` | Hann | 33 |

按需要构建对应方法，必要时加上前文的 `--gcc` 参数。

```powershell
python tools/build_firmware.py --method 6 --output build/kaiser_bluestein
python tools/build_firmware.py --method 7 --output build/hann_bluestein
python tools/build_firmware.py --method 8 --output build/kaiser_bluestein_1024
python tools/build_firmware.py --method 9 --output build/hann_bluestein_1024
python tools/build_firmware.py --method 12 --output build/kaiser_bluestein_33
python tools/build_firmware.py --method 13 --output build/hann_bluestein_33
```

各目录分别生成 `STM32G474RBT3_FW.elf` 和同名 HEX。在 CubeIDE 中可把 `Core/Inc/mcu_acquisition_control.h` 的 `APP_CHIRP_METHOD` 设为表中的宏后构建。网页根据算法编号显示相应名称，算法 7、9、13 的频谱绘图使用 Hann 窗。编号 8、9 显示 `(1024)`，编号 12、13 显示 `(33)`。运行中的查看器需要重启 Python 服务并刷新网页，才能加载新增的方法显示。

默认方法由头文件的 `APP_CHIRP_METHOD` 选择，原六方法比较入口仍填充结果槽 0–5，其中方法 2、5 使用 `CHIRP_CZT_POINTS` 配置。Bluestein 方法通过单算法入口选择 6–9、12、13，其卷积在独立的 `chirp_bluestein.c` 中使用浮点运算。历史六方法的逐字段回归使用 33 点兼容配置，当前 Local CZT 已恢复为默认 65 点的直接 DFT 细搜。

六种 Bluestein 方法共用 32 KiB RAM 工作区，调用时还使用 2 KiB 栈空间存放窗系数。实板运行时间和测距精度需要下载后测量。

主机验证可在安装 NumPy、SciPy 和主机 GCC 后运行。

```powershell
python tools/verify_bluestein.py --baseline-ref 35e6046 --output build/bluestein_33_65_1024_verification.json
```

2026-12-01 的早期 257 点版本验证包含 24 组复数频谱与 SciPy CZT 的对照，以及原六种方法和六方法入口的 147 组逐字段对照。另以 100–1500 mm、10 mm 步长、每位置 5 个种子进行 705 帧单目标仿真，回波峰值 40 ADC 码，混频前高斯白噪声 SNR 为 20 dB。下表三种窗共用同一批 I/Q 和 Kaiser 粗峰搜索区间，均用 257 点 Bluestein CZT。

| 窗口 | RMSE / mm | 最大绝对误差 / mm |
| --- | ---: | ---: |
| 矩形窗 | 0.093 | 0.336 |
| Hann | 0.053 | 0.230 |
| Kaiser β=4 | 0.059 | 0.196 |

这批仿真中加窗降低了误差。窗口通过抑制旁瓣来减小泄漏，也会展宽主瓣。算法 6 和 7 分别沿用现有 Kaiser β=4 和 Hann 的窗系数。原 33 点细搜与 257 点 CZT 的误差还受网格密度影响，在相同频率网格上 Bluestein 和直接 DFT 计算同一个单位圆变换。上述数据描述本次静止单目标模型，硬件回波的多径、驱动和模拟链延迟需要另外验证。

算法 7 的早期 257 点版本独立验证采用原 Hann 实现的 Q15 系数进行粗搜和细搜，同样的 705 帧中 RMSE 为 0.05255 mm，最大绝对误差为 0.23024 mm，全部帧有效。额外核对了正负拍频、重复运行、温补声速边界、削顶与空输入。与新增算法 7 前的源码比较，算法 6 的 42 组输出和 I/Q 数据逐项一致。数值报告见 `build/hann_bluestein_verification.json`。

曾测试的 1025 点版本通过 28 组完整复数频谱与 SciPy 的对照，覆盖首样点和末样点脉冲，并检查正负频率区间的两个端点。原六方法的 147 组结果逐项一致。相同 705 帧仿真中，算法 6 的 RMSE 为 0.05079 mm，算法 7 为 0.04516 mm，两种方法的有效帧数均为 705。实验报告见 `build/bluestein_1025_verification.json`。

历史记录：编号 6、7 曾恢复为 257 点版本和原来的浮点频谱最大值选峰，当时通过 28 组频谱对照、147 组原六方法回归，以及算法 6、7 各 705 帧的整帧验证。报告见 `build/bluestein_257_restored_verification.json`。当前 65 点默认值取代该点数设置。

独立新增算法 8、9 后，编号 0–7 与新增前的源码完成 189 组逐字段对照，所有结果及 I/Q 数据一致。新方法各通过 705 帧单目标仿真，算法 8 的 RMSE 为 0.05029 mm，算法 9 为 0.04496 mm。257 点和 1024 点频谱均与 SciPy CZT 对照，并核对了正负频率、范围端点和重复调用。报告见 `build/bluestein_257_1024_verification.json`。

[Rabiner、Schafer、Rader 的 CZT 原始论文](https://web.ece.ucsb.edu/Faculty/Rabiner/ece259/Reprints/015_czt.pdf) · [SciPy CZT](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.CZT.html) · [Kaiser 窗](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.windows.kaiser.html)

## 通过 DAPLink 烧录

板子**只使用 DAPLink（CMSIS-DAP）通过 SWD 烧录**。给目标板按设计供电，用 DAPLink 连接以下信号。配置使用 DAPLink 标准 USB VID/PID `0D28:0204`。[DAPLink 项目](https://github.com/ARMmbed/DAPLink) · [DAPLink USB 配置](https://github.com/ARMmbed/DAPLink/blob/main/source/hic_hal/stm32/stm32f103xb/usb_config.c)

| DAPLink | 目标板 |
| --- | --- |
| SWDIO | PA13 / SWDIO |
| SWCLK | PA14 / SWCLK |
| GND | GND |
| VTref（若探针有此引脚） | 目标板的 3.3 V 逻辑参考 |

烧录前在查看器停止连续测量，并结束已有的调试会话。

### STM32CubeIDE 中设置 DAPLink

1. 打开 **Run → Debug Configurations… → GDB Hardware Debugging**，新建配置。在 **Main** 页选项目 `STM32G474RBT3_FW`、构建配置 **Debug**、应用程序 `Debug/STM32G474RBT3_FW.elf`，可启用 **Build before launching**。
2. 在 **Debugger** 页将 **GDB Command** 指向 CubeIDE 随附的 `arm-none-eabi-gdb`，勾选 **Use remote target**，在 **JTAG Device** 选择 **OpenOCD (via pipe)**，协议填 `remote`。在 **Connection** 中填写下列结构，保留开头的 `|`，把尖括号内容替换为实际路径。

   ```text
   | "<OpenOCD 可执行文件>" -s "<OpenOCD 脚本目录>" -f "<工程目录>/debug_support/daplink_pipe.cfg"
   ```

   使用 CubeIDE 随附工具时，在安装目录的 `plugins/` 查找。GDB 位于 `com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin/`，OpenOCD 位于 `com.st.stm32cube.ide.mcu.externaltools.openocd.*/tools/bin/`，脚本目录为 `com.st.stm32cube.ide.mcu.debug.openocd_*/resources/openocd/st_scripts/`。[OpenOCD 的 GDB 管道模式](https://openocd.org/doc/html/GDB-and-OpenOCD.html)

3. 在 **Startup** 页的 **Initialization Commands** 填 `monitor reset halt`，勾选 **Load Image** 和 **Load Symbols**，两项都选 **Use project binary**。在 **Run Commands** 填 `monitor reset halt`，勾选 **Resume**。首次运行可清除已有断点并取消入口断点选项。
4. 点 **Apply → Debug**。在 GDB 控制台确认 ELF 的加载输出，随后确认目标状态为 **Running**。若命中断点，点击 **Resume**。

### 在终端用 DAPLink 烧录

先按上文完成手动编译，再从仓库根目录运行，使用支持 CMSIS-DAP 和 STM32G4 的 OpenOCD 0.12 或兼容版本。使用 CubeIDE 随附的 OpenOCD 时，在命令中加入 `-s "<OpenOCD 脚本目录>"`。使用 IDE 生成的镜像时，将 `program` 的 ELF 路径换成 `STM32G474RBT3_FW/Debug/STM32G474RBT3_FW.elf`。

```sh
openocd -f STM32G474RBT3_FW/debug_support/daplink_swd.cfg -c "program build/STM32G474RBT3_FW.elf verify reset exit"
```

完成时 OpenOCD 会校验镜像并复位运行。确认日志包含 `Verified OK`。[OpenOCD 烧录命令](https://openocd.org/doc/html/Flash-Programming.html)

## 启动串口网页查看器

网页由本地 Python 服务直接提供。Windows 可在 `tools/rx_waveform/` 运行 `install_dependencies.cmd`，然后运行 `start_viewer.cmd`。

也可手动安装和启动。在仓库根目录打开终端，先执行。

```sh
cd tools/rx_waveform
python -m venv .venv
```

Windows PowerShell。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe rx_viewer.py
```

Linux 或 macOS。

```sh
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python rx_viewer.py
```

默认打开 [本地查看器](http://127.0.0.1:8765/)。给 `rx_viewer.py` 加 `--demo` 可离线查看模拟波形。若默认端口被占用，可加 `--port 0` 并打开终端输出的地址。

实测时使用 **3.3 V TTL USB-UART**。转换器 RXD 接板子 PC10（UART4_TX），TXD 接 PC11（UART4_RX），两端 GND 共地。根据设备描述选择数据串口，点击 **连接**。选择 **Chirp 测距 · 1024 I/Q 点**，再点 **采集一帧** 或 **开始连续**。温补有效时，候选距离下方会显示本帧的摄氏温度。

`Drivers/` 中保留了 STM32 HAL 和 CMSIS 的许可文件。
