# 更新日志

## 2026-12-18

### FreeRTOS 移植
- 从裸机工程（TIM14/TIM17 中断 + `main` 主循环）迁移到 FreeRTOS + CMSIS-RTOS2
- 在 `.ioc` 中配置 5 个任务：MotorCtrl（20ms）、RC、IMU（100ms）、Monitor（100ms）、Console（10ms）；
  `configTOTAL_HEAP_SIZE` 设为 24 KiB
- 原主循环内容迁入 Console 任务；TIM14/TIM17 不再启动，原 `My_Tim.c` 的回调删除
- CAN 发送收口到 MotorCtrl 任务，成为唯一发送者；串口 PID 调参改为通过 `motor_cmd_q` 入队
- IMU/RC 数据采集与串口/CRSF 解析改为任务处理；UART RX 使用中断 + stream buffer
- IWDG 改由 Monitor 任务喂狗，初始化阶段在关键阻塞段前后显式补喂

### 修复
- DM 电机链路监视：取消周期性使能重发，改为无 `ERR=1` 反馈时补发一次；仍无已使能反馈则置失效标志
  （检查已并入 `Mo_Time_Callback_DM()` 的现有电机遍历，不再额外遍历配置表）
- DM 失效报警：Monitor 任务检测到失效标志后蜂鸣器响 4 次并停顿，Buzzer 任务内延时改用 `osDelay`
- DM 失效恢复：故障电机连续收到 2 帧 `ERR=1` 才清除其 `link_fault`；全局失效标志由周期回调重新汇总，全部恢复后自动停止报警
- DM 掉线补发：掉线后每 100ms 重发一次使能，在线时不发送使能帧；避免掉线电机（包括断电重启后）无法自动恢复
- DJI C610/C620 支持一路 CAN 任意 8 台混装：类型表改为按 CAN+ID 存储，反馈/PID 按 ID 选择；控制缓冲拆成 ID1~4 / 5~8 两个半区；串口调参与 Console 遥测跟随目标 ID 的实际类型
- 注意：GM6020 反馈 ID（0x205~0x20B）与 C610/C620（0x201~0x208）有重叠，同一路混接需避开冲突 ID
- Console 的 DM 遥测改为读取配置表第一个 DM 电机，不再固定看 CAN1/ID1
- 串口 PID 调参目标由旧 `C620`（CAN1/ID5）修正为当前调试电机 `C610`（CAN1/ID5）
- BMI088 微秒延时改用 DWT 周期计数器，修复 FreeRTOS 调度器启动前 SysTick 未启动导致的初始化卡死
  （上电实测卡在 `BMI088_delay_us`）
- 同步更新 README 的 FreeRTOS 任务架构、串口调参目标、看门狗和 CRSF 解析说明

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
