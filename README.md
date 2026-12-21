# Balance_Car_RTOS —— 基于 STM32F103 的两轮自平衡小车（FreeRTOS 版）

本项目是把本人原有的裸机平衡小车（[Balance_Car](https://github.com/baozhenhao/Balance_Car)）迁移到 **FreeRTOS（CMSIS-RTOS v2）** 的版本。

硬件仍然是 STM32F103C8T6 + MPU6050 + TB6612FNG + 双 N20 编码器电机；软件上把原来的裸机主循环拆成两个任务：高优先级的控制任务和低优先级的通信任务，UART 接收中断只负责把完整命令行投递到 FreeRTOS 队列。

## 主要特性

- **串级 PID 平衡控制**：直立环 PD（10 ms）+ 速度环 PI（50 ms）
- **FreeRTOS 多任务**：
  - 控制任务：最高优先级，10 ms 周期执行直立环，每 5 次执行一次速度环
  - 通信任务：较低优先级，每 50 ms 发送 VOFA+ 遥测，同时处理蓝牙调参命令与回显
- **中断与任务解耦**：USART1 接收中断用 `xQueueSendFromISR()` 投递完整命令行，任务用 `xQueueReceive()` 取走并解析
- **蓝牙在线调参**：HC-05 / JDY-31，9600 8N1；支持直立环 Kp/Kd、目标倾角、速度环 Kp/Ki
- **VOFA+ 波形**：每 50 ms 输出 6 个通道（pitch、roll、直立环输出、角度修正、左右轮速）
- **可复现工程**：CubeMX 生成外设初始化 + CMake 构建，可直接用 STM32CubeIDE 自带的 arm-none-eabi-gcc 编译

## 硬件清单

| 模块 | 型号 / 接口 |
|---|---|
| 主控 | STM32F103C8T6 核心板 |
| 姿态传感器 | MPU6050（I2C1：PB8/PB9） |
| 电机驱动 | TB6612FNG |
| 电机 | N20 减速电机（带编码器）× 2 |
| 编码器 | TIM3（PB4/PB5）、TIM4（PB6/PB7）编码器接口 |
| 电机 PWM | TIM2 CH1/CH2（PA0/PA1） |
| 方向控制 | PA4、PA5、PB0、PB1（GPIO 输出） |
| 蓝牙 | HC-05 / JDY-31，USART1（PA9/PA10），9600 8N1 |
| 调试 | ST-Link（SWD：PA13/PA14）、VOFA+ 上位机 |

## 软件环境

- STM32CubeMX 6.17（生成 CMake 工程与 FreeRTOS 配置）
- CMake + Ninja
- arm-none-eabi-gcc（使用 STM32CubeIDE 1.19.0 自带工具链）
- FreeRTOS CMSIS-V2（CubeMX 内置版本）
- VS Code（CMake Tools + C/C++ 扩展）或 STM32CubeIDE
- VOFA+（FireWater 协议）

## 任务设计

| 任务 | 优先级 | 栈大小 | 周期 / 触发 | 职责 |
|---|---|---|---|---|
| `defaultTask`（控制任务） | `osPriorityHigh` | 256 × 4 = 1024 B | 10 ms | 读 MPU6050、互补滤波、直立环 PD、输出电机；每 5 次执行速度环（50 ms） |
| `commTask`（通信任务） | `osPriorityNormal` | 512 × 4 = 2048 B | 50 ms | 从队列取蓝牙命令行并解析、发送回显、发送 VOFA+ 遥测 |
| IDLE | 最低 | 内核默认 | 空闲时运行 | FreeRTOS 自动创建 |
| Timer Service | 自动 | 自动 | 软件定时器 | `configUSE_TIMERS=1` 时由内核自动创建 |

> 说明：`defaultTask` 是 CubeMX 生成的默认任务名，迁移时直接把它作为控制任务使用。控制任务周期用 `osDelayUntil()`，实际 `dt` 用 `osKernelGetTickCount()` 实测并限幅 1~20 ms。

## 系统架构

```
                    ┌──────────────────┐
MPU6050 ──I2C1──────► 互补滤波姿态解算 │
                    └────────┬─────────┘
                             │ pitch / gyro
                             ▼
                 ┌──────────────────────┐
                 │  控制任务 defaultTask │  ← 最高优先级，10 ms
                 │  直立环 PD (10 ms)     │
                 │  速度环 PI (50 ms)     │
                 └──────────┬───────────┘
                            │ PWM
                            ▼
                       TB6612FNG → N20 电机
传感器/编码器 ──► 控制任务（速度环每 5 次采样一次）

USART1 RX 中断 ──xQueueSendFromISR()──► btLineQueue ──► commTask（低优先级）
                                                               │
                                                               ├─ BT_ParseLine() 修改 PID 参数
                                                               ├─ BT_AckTask() 发送回显
                                                               └─ printf() 输出 VOFA+ 遥测
```

## 关键 RTOS 配置

| 配置 | 值 | 说明 |
|---|---|---|
| `configTICK_RATE_HZ` | 1000 | 1 tick = 1 ms |
| `configMAX_PRIORITIES` | 56 | CMSIS-RTOS v2 的 `osPriority*` 枚举需要 56 个优先级槽 |
| `configTOTAL_HEAP_SIZE` | 8192 | FreeRTOS heap_4 堆大小 |
| `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` | 5 | 调用 `...FromISR` 的中断优先级数值必须 ≥ 5 |
| HAL Timebase | TIM1 | SysTick 专供 FreeRTOS 调度；TIM2/TIM3/TIM4 被 PWM/编码器占用 |
| USART1 NVIC 优先级 | 5 | 接收中断里会调用 `xQueueSendFromISR` |
| TIM2 PWM | PSC = 71, ARR = 999 | 72 MHz / 72 / 1000 = 1 kHz PWM |

## 编译与烧录

### 用 VS Code（推荐）

1. 用 VS Code 打开本目录（`car_rtos`）。
2. 安装 C/C++ 与 CMake Tools 扩展；选择预设 **Debug**。
3. 配置后编译：

```powershell
cmake --preset Debug
cmake --build build/Debug
```

4. 生成物：`build/Debug/car_rtos.elf`。

也可以直接双击工程里的脚本：

- `build.cmd`：只编译（已在脚本里临时把 CubeIDE 的 arm-none-eabi-gcc 加进 PATH）
- `run.cmd`：编译 + 通过 ST-Link 烧录

> 脚本里的工具链路径是当前机器的路径，换电脑时请改成自己的 `arm-none-eabi-gcc` 和 `STM32_Programmer_CLI.exe` 路径。

### ST-Link 接线

```
ST-Link GND   ── 板子 GND
ST-Link SWDIO ── PA13
ST-Link SWCLK ── PA14
ST-Link 3.3V / 5V ── 不接（板子用自身 USB/电池供电）
```

> 注意：**不要同时用 ST-Link 的电源和板子的 USB/电池供电**，避免双电源对灌导致板子发热损坏。

## 蓝牙命令协议

USART1：9600 8N1，每条命令以换行符结尾（`\r\n`）。

| 命令 | 示例 | 说明 |
|---|---|---|
| 直立环 Kp/Kd | `kp=9900,kd=100` | 实际 Kp=99.00，Kd=1.00（×0.01） |
| 目标倾角 | `tr=-60` | -0.60°（×0.01） |
| 速度环 Kp/Ki | `skp=0.5,ski=0.5` | Kp=0.005，Ki=0.005（×0.01） |

成功回显示例：

```
KP=99.00 KD=1.00 OK
TR=-0.60 OK
SKP=0.0050 SKI=0.0050 OK
```

> 发送命令会调用 `PID_SetGains()`，会清零积分和历史误差，参数生效瞬间车身可能抖动，这是正常现象。

## VOFA+ 遥测

- 数据引擎：**FireWater**
- 串口：JDY-31 / HC-05 对应串口（如 COM5），**9600**
- 格式：每 50 ms 一帧

```
pitch,roll,balance_out,angle_cmd,left_speed,right_speed\r\n
```

示例：

```
-1.07,11.52,-90,-1.12,-28,-40
-0.10,11.27,-171,-1.21,-90,-73
```

## 从裸机到 FreeRTOS 的改动

- 原裸机的 TIM1 10 ms 控制中断改为 **控制任务 + `osDelayUntil()`**
- 原主循环中的 50 ms 速度环合并到控制任务，每 5 个 10 ms 周期执行一次
- 原主循环中的 50 ms 遥测移到低优先级 `commTask`
- 原 UART 接收中断里直接解析命令，改为 **中断投递队列 → 任务解析**
- 修复 newlib-nano 默认不支持浮点 `printf/sscanf` 的问题：在 CMake 链接选项中加入 `-Wl,-u,_printf_float` 与 `-Wl,-u,_scanf_float`
- 修复 `sscanf("skp=%f,ski=%f")` 写入 `int` 变量的未定义行为，改为 `float`
- 修复遥测 `printf` 与蓝牙回显共用 UART 的发送竞态：回显改为排队后由任务统一发送
- FreeRTOS 中断优先级规则：USART1 中断优先级设为 5（调用 `xQueueSendFromISR` 必须 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`）

## 目录结构

```
car_rtos/
├── Core/
│   ├── Inc/      # 应用头文件与 CubeMX/FreeRTOS 头文件
│   └── Src/      # main.c、freertos.c、外设初始化、控制/通信应用模块
├── Drivers/      # STM32 HAL 驱动
├── Middlewares/  # FreeRTOS 源码与 CMSIS-RTOS v2
├── cmake/        # CubeMX 生成的 CMake 工具链配置
├── build/        # 编译输出（不提交）
├── car_rtos.ioc  # CubeMX 工程配置
├── CMakeLists.txt
├── CMakePresets.json
├── build.cmd     # 一键编译
└── run.cmd       # 一键编译 + 烧录
```

## 已知限制

- 目前没有速度指令/位置环，不能通过蓝牙控制前进后退（后续扩展项）
- 没有倾倒保护（|pitch| > 阈值断电机）与急停
- 9600 波特率下 50 ms 遥测 + 回显共用 UART，极端情况下可能丢帧
- 控制周期抖动和任务栈余量尚未在车上做系统测量，仅完成了功能验证
- 未实现优先级反转、软件定时器等进阶示例

## Roadmap

- [ ] 蓝牙前进/后退/停止速度指令与速度目标
- [ ] 位置环 / 定点驻留
- [ ] 倾倒保护与急停
- [ ] 控制周期抖动测量（裸机 vs FreeRTOS）
- [ ] 任务栈高水位与 CPU 占用统计
- [ ] 清理未使用的蓝牙调参命令或扩展为完整遥控协议

## License

MIT
