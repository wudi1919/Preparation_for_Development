# 更新日志

## 2026-12-09

### 新增
- 独立看门狗 IWDG1：参数写在 `H7_prepared_Development.ioc`（Prescaler 32 / Reload 1999 ≈ 2 s 超时），
  由 CubeMX 生成 `Core/Inc/iwdg.h`、`Core/Src/iwdg.c`（`MX_IWDG1_Init()`），并自动打开
  `HAL_IWDG_MODULE_ENABLED`、使能 LSI、把 `iwdg.c` 加进 `cmake/stm32cubemx/CMakeLists.txt`
- 喂狗集中在 `Core/bsp/My_Tim.c`：TIM14 的 1 ms 中断分频到 10 ms 调 `My_WDG_Feed()`；
  Debug 下额外 `__HAL_DBGMCU_FREEZE_IWDG1()`，打断点时看门狗暂停

### 关键修复
- `main.c` 的 `while(1)` 少了 `/* USER CODE END WHILE */` 和 `/* USER CODE BEGIN 3 */`，
  用 CubeMX 重新生成会把主循环里的代码**整段删掉**；已补齐标记（代码本身没变）

## 2026-11-22

### 完成
- 移植 BMI088 驱动（Core/BMI1088）+ 四元数解算（Mahony 滤波，imu_quaternion）
- TIM14 配置为 1ms 定时器，驱动 IMU 解算（My_Tim）
- 串口打印欧拉角（UART7, 115200, FireWater 格式）
- 开启 `-u _printf_float` 支持浮点打印
- 移植底盘控制代码（PID_Calculator、MecSolve、Serial、Power_Contral 等）
- 陀螺仪零偏标定 + 温度补偿（IMU_Gyro_Calibrate / IMU_Gyro_Compensate，缓解 yaw 漂移）
- 重构：把 IMU 初始化/标定/补偿统一移到 imu_quaternion 模块，新增 IMU_Init() 在 main 调用
- FDCAN：bsp_can_init/can_filter_init 改为带 FDCAN_HandleTypeDef* 形参，接收改 watermark 中断，缓冲区 8→64 字节
- 新增蜂鸣器驱动（Buzzer，TIM12 PWM）+ 非阻塞 Beep
- 新增非阻塞延时（bsp_delay / Delay_NonBlock）
- 目录调整：MecSolve → Chassis_Solve，HW_Config → Hardware

### 关键修复
- **SPI2 CLKPolarity 必须 High**（CubeMX 默认 Low，会导致 BMI088 读到乱码/全 0）
- **SPI2_SCK = PB13**（不是 PB10）
- FDCAN 引脚按参考板：FDCAN1 = PD0/PD1，FDCAN2 = PB5/PB6，FDCAN3 = PD12/PD13

### 待办
- yaw 轴无磁力计会漂移，需加磁力计或做零偏标定
- FDCAN 引脚需在 CubeMX 中改成参考板的引脚
