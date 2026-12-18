# 电机控制使用说明（大疆 C610 / C620 / GM6020 + 达妙 DM，FreeRTOS 版）

本工程对两类电机提供独立但一致的接口：

- **大疆**（C610 / C620 / GM6020）：MCU 侧串级 PID
  「位置环（增量式）→ 目标转速 → 速度环（位置式）→ 电流/电压」
- **达妙**（DM 系列，MIT 协议）：
  - 定速 → 发 `0x200+ID` 速度帧，**用电机内部速度环**
  - 定角度 / 增量 → MCU **只做轨迹斜坡**，位置保持由**电机内部 Kp/Kd** 完成

> 核心调用模型：你只在任意函数里**设置目标/参数**；真正的计算与 CAN 发送由
> `MotorCtrl` 任务（20ms 周期）里的 `Mo_Time_Callback_DJI()` / `Mo_Time_Callback_DM()` 自动完成，
> **不要在别的任务或中断里手动发 CAN**。
> 所有配置（选型、PID、量程、目标）都写在 [HW_Config.c](Core/Hardware/HW_Config.c)，
> 由 MotorCtrl 任务调用一次 `Mo_Init()`。

---

## 0. FreeRTOS 任务架构

当前版本已经从裸机工程（TIM14/TIM17 中断 + `main` 主循环）迁移到 FreeRTOS + CMSIS-RTOS2。
原有五个任务的参数配置在 [H7_prepared_Development.ioc](H7_prepared_Development.ioc) 的
`FREERTOS.Tasks01` 中；CubeMX 生成的 `StartXxx()` 只是入口包装，任务体在
[rtos_tasks.c](Core/rtos/rtos_tasks.c)。按键任务由 freertos.c 的 RTOS_THREADS 用户区创建，任务体在 [button_task.c](Core/rtos/button_task.c)。

| 任务 | 触发/周期 | 优先级（CMSIS） | 栈 | 主要职责 |
|---|---|---|---|---|
| MotorCtrl | 20 ms，`osDelayUntil` | `osPriorityHigh` (40) | 768 词 / 3072 B | `Mo_Time_Callback_DJI/DM`、PID/轨迹；**所有 CAN 发送的唯一所有者**；消费 `motor_cmd_q`；DM 链路监视（掉线期间每 100ms 补发使能，在线时不发；两帧 ERR=1 恢复） |
| RC | 每 1 ms 非阻塞读取 USART10 字节流 | `osPriorityAboveNormal` (32) | 512 词 / 2048 B | CRSF 解析、链路超时状态 |
| IMU | 每 1 ms 推进，5 ms 采样（200 Hz） | `osPriorityNormal` (24) | 512 词 / 2048 B | BMI088 采样、零偏补偿、姿态解算 |
| Monitor | 20 ms | `osPriorityBelowNormal` (16) | 256 词 / 1024 B | 每 20 ms 检查心跳，健康时约 100 ms 喂 IWDG1；DM 失效时蜂鸣器报警（4 次 + 停顿） |
| Music | 上电一次，约 25 s | `osPriorityBelowNormal` (16) | 256 词 / 1024 B | 按表播放后退出，空表不创建 |
| Button | 10 ms | `osPriorityBelowNormal` (16) | 256 词 / 1024 B | PA15 用户键消抖、静音和清错 |
| Console | 10 ms | `osPriorityLow` (8) | 1024 词 / 4096 B | UART7 调参帧解析、遥测打印、调参入队 |

- 6 个常驻业务任务栈合计 13,312 B，播放时另加 1,024 B，`configTOTAL_HEAP_SIZE = 24,576`；此外还有 FreeRTOS 的 Idle、Timer Service 系统任务。
- 队列/缓冲：`motor_cmd_q`（CMSIS 消息队列，深 8，Console → MotorCtrl，当前用于 PID 调参）；UART7、USART10 各一个 512 B 静态 stream buffer（中断 → 任务）。
- IMU 任务和四元数积分共用 `IMU_SAMPLE_HZ`（Core/BMI1088/imu_quaternion.h），频率需能整除 FreeRTOS 节拍频率。上电静止标定独立执行。
- 外设归属：SPI2 → IMU、UART7 → Console、USART10 → RC、CAN1/2/3 发送 → MotorCtrl。各外设目前都是单任务所有，因此没有引入互斥锁；电机遥测用短 `taskENTER_CRITICAL` 读取快照。
- 原来的 TIM14/TIM17 不再启动，TIM4 只作为 CubeMX 生成的 HAL 时基；原 `My_Tim.c` 的回调已被任务替代。
- FreeRTOS 节拍为 1 ms。SPI2 中断依次读取加速度、陀螺仪和温度。每笔采样超过 5 ms 未完成则复位 SPI2，传输错误或读回异常时延后 250 ms 重试初始化。观察 `bmi088_samples`、`bmi088_errors` 和 `imu_calibrated` 可检查进度。
- 上电请保持静止。调度器启动后，IMU 按寄存器表分步配置，按 2 ms 间隔累计 500 个有效样本。完成标定后 MotorCtrl 打开电源并初始化电机。若标定未完成，MotorCtrl 在 1600 ms 后仍会独立启动，IMU 继续重试。两声提示结束后进入周期控制并开始播放音乐，提示音不代表 IMU 已标定。
- UART7 发送使用 1024 字节环形队列和发送完成中断。队列空间不足时整次写入丢弃，`uart7_tx_dropped` 递增。接收回调复制数据后立即重启 DMA，Console 每轮最多解析 256 字节。USART10 保持 DMA + IDLE。
- 以后如果新增第二个 SPI 设备，或有多个任务都要打印/发 CAN，再给对应总线加事务级互斥锁或日志队列。

---

## 1. 电机类型与指令单位

| 类型 | 常量 | 控制量 | OutMax 建议 |
|------|------|--------|-------------|
| C610 (M2006) | `C610` | 电流指令 | `1000`（约 ±1A，保守） |
| C620 | `C620` | 电流指令 | `1000` |
| GM6020 | `GM6020` | 电压指令 | `30000`（约 ±30V 满量程） |

- DJI 按型号、CAN 通道和电机 ID 分开累计角度、维护运动状态。单圈绝对位置和重力前馈使用编码器角度（0 ≤ θ < 360°）。累计角以首帧为零，供测速、增量运动和 Mo_Move_Absolute 使用。首帧前位置模式输出零电流。仅已登记的电机参与 PID 计算，分组 CAN 发送方式不变。
- GM6020 支持 ID 1~7。相同编号的 GM6020 和 C610/C620 可以独立控制，仍须避开反馈报文 ID 冲突。用 `DJI_ReadAngles(GM6020, 1, 1, &encoder_deg, &total_deg)` 同时读取单圈角和累计角，返回 0 表示未配置或尚无首帧。仅读取累计角用 `DJI_Angle_ByType_Deg(GM6020, 1, 1)`（型号、CAN、ID）。旧接口 `DJI_Angle_MultiTurn_Deg(1, 1)` 同号时优先返回 C610/C620 的角度。
- C610/C620 用 `Mo_Select_DJI(can_ch, id, type)` 按每个电机 ID 选择类型；同一路 CAN 的 8 个 ID 可以任意混装 C610/C620，也可以全是其中一种。
- 同一路 CAN 上每个 ID 必须唯一；C610/C620 共用帧 ID，类型不改变 CAN ID。
- 速度环 PID 输出限幅（`OutMax`）必须按上表设置，否则扭矩/电压量级不对。

---

## 2. 控制模式

```c
typedef enum {
    DJI_CTRL_POSITION  = 0,   // 绝对位置环（0~360°，取最短路径，默认）
    DJI_CTRL_SPEED     = 1,   // 速度环
    DJI_CTRL_INCREMENT = 2    // 相对增量角度环（可超 360°，多圈累计）
} DJI_CtrlMode;
```

---

## 3. API 一览

```c
// 【配置函数】电机初始化 + PID 参数配置统一入口，由 MotorCtrl 在启动阶段调用一次
void Mo_Init_DJI(void);

// 电机控制周期回调：由 MotorCtrl 任务调用，做 PID 计算 + CAN 发送
void Mo_Time_Callback_DJI(void);

// 按 CAN 通道 + 电机 ID 设置 C610/C620 类型（同一路可混装）
void Mo_Select_DJI(uint8_t can_ch, uint8_t id, uint8_t type);

// 查询某个 ID 的 C610/C620 类型（未配置返回 0）
uint8_t Mo_Get_C610C620_Type(uint8_t can_ch, uint8_t id);

// 速度环目标（RPM，带符号），进入速度环模式
void Mo_PID_Speed_Control_DJI(uint8_t type, uint8_t id, int16_t speed, uint8_t can_ch);

// 绝对位置目标（0~360°，度），进入位置环模式
void Mo_PID_Position_Control_DJI(uint8_t type, uint8_t id, float angle_deg, uint8_t can_ch);

// 相对增量角度（度，可超 360），以当前位置为起点，进入增量模式
void Mo_PID_Increment_Control_DJI(uint8_t type, uint8_t id, float delta_deg, uint8_t can_ch);

/* ---- 精确增量运动（推荐）：梯形规划 + 到位锁定 + 堵转保护 ---- */
// 绝对多圈目标（以多圈计数为基准，可超 360°，与当前误差无关，天然不累积）
void Mo_Move_Absolute(uint8_t type, uint8_t id, float target_deg, float v_limit_RPM, uint8_t can_ch);
// 相对运动：内部换算成「当前多圈角 + delta」
void Mo_Move_Relative(uint8_t type, uint8_t id, float delta_deg, float v_limit_RPM, uint8_t can_ch);
// 查询状态：0=空闲 1=运动中 2=到位保持 3=堵转卸力；remain 返回剩余角度（可传 NULL）
uint8_t Mo_Move_Status(uint8_t type, uint8_t id, float *remain_deg, uint8_t can_ch);

// 配置位置环（增量式 PID），out_max 为目标转速上限（RPM）
void Mo_PID_Position_Config_DJI(uint8_t type, uint8_t id, float kp, float ki, float kd, float out_max, uint8_t can_ch);

// 重力前馈：F = k * sin(角度 + phase_deg)，直接加在力矩上
void Mo_Set_Gravity_FF_DJI(uint8_t type, uint8_t id, float k, float phase_deg, uint8_t can_ch);

// 手动切模式
void Mo_Set_CtrlMode_DJI(uint8_t type, uint8_t id, uint8_t mode, uint8_t can_ch);

// 速度环参数（位置式 PID）：kp, ki, kd, out_max, int_max
void PID_config(PID_Data *pid, float kp, float ki, float kd, float out_max, float int_max);
```

电机编号约定：C610/C620 每路 CAN 最多 8 台，`id` 为 1~8，可以混合类型；
`id 1~4` 走第一帧（C610/C620 为 `0x200`），`id 5~8` 走第二帧（`0x1FF`）。
GM6020 使用 `0x1FE/0x2FE`，但反馈 ID 与 C610/C620 有重叠，同一路混接需避免冲突 ID。

---

## 4. 例程

### 4.0 初始化与周期回调

MotorCtrl 在启动阶段调用一次 `Mo_Init()`，`Mo_Time_Callback_DJI()`（回调函数）由 MotorCtrl 任务每 20 ms 自动调用：

```c
Mo_Init();       // 电机全部初始化：DJI + 达妙 + 通道使能（由 MotorCtrl 调用）
```

`Mo_Init()` 依次调用 `Mo_Init_DJI()` / `Mo_Init_DM()`，再按电机表自动打开对应 CAN 通道。
具体选型、PID、量程、初始目标全部写在 [HW_Config.c](Core/Hardware/HW_Config.c)，主函数不参与配置。

**使用规则**：
- 换电机 / 改参数 / 改初始目标，都在 `HW_Config.c` 的配置表里改，**不要往 `main.c` 里堆初始化**。
- 多路 CAN 电机：在表里加一行（`can_ch` 填 2 或 3），通道使能会自动打开。
- GM6020：`OutMax` 改 `30000`（电压指令）、数组用 `GM6020_stat`，其余同理。
- 上电不想让电机就动：把表中 `mode` 设为 `DJI_CTRL_SPEED`、`target = 0`。
- 原来的主循环已经搬到 FreeRTOS 的 Console 任务：它只做遥测打印与串口调参，不再放控制逻辑；MotorCtrl 任务只做控制和 CAN 发送。

**① `Mo_Init_DJI()` / `Mo_Init_DM()`** —— 各自遍历配置表（C610 电调范例在 `HW_Config.c`）：

```c
// 大疆表：一行一台
{ .can_ch = 1, .id = 5, .type = C610,
  .spd_kp = 3.0f, .spd_ki = 2.0f, .spd_kd = 0.45f,
  .spd_out_max = 1000.0f, .spd_int_max = 3000.0f,
  .pos_kp = 2.0f, .pos_ki = 0.3f, .pos_kd = 0.0f, .pos_rpm_max = 120.0f,
  .grav_k = 0.0f, .grav_phase = 0.0f,
  .mode = DJI_CTRL_POSITION, .target = 90.0f },   // 上电转到 90°
```

**② `Mo_Time_Callback_DJI()` / `Mo_Time_Callback_DM()`** —— 周期回调（MotorCtrl 任务里调用）：

```c
void Mo_Time_Callback_DJI(void) {
    Mo_PID_Callbakc_DJI(1, 1, 2);   // 其他 CAN 通道见函数内注释
}
void Mo_Time_Callback_DM(void) { /* 遍历使能通道，定速/定位分别发帧 */ }
```

> 回调在 `Core/rtos/rtos_tasks.c` 的 `MotorCtrl_Task()` 里按 20 ms 周期调用，其他任务不要直接调用。

---

### 4.1 C610 速度环

初始化（选型 + PID）已在 `Mo_Init_DJI()` 里完成，运行时只需设目标：

```c
Mo_PID_Speed_Control_DJI(C610, 5, 120, 1);   // CAN1, ID5, 120 RPM
```

### 4.2 C610 绝对位置（0~360°）

初始化已在 `Mo_Init_DJI()` 里完成，运行时只需设目标：

```c
Mo_PID_Position_Control_DJI(C610, 5, 90.0f, 1);   // 转到 90°
```

### 4.3 C610/C620 相对增量角度（可超 360°，多圈）

```c
// 从当前位置再转 2 圈（720°），多圈累计不丢圈
Mo_PID_Increment_Control_DJI(C610, 5, 720.0f, 1);
```

#### 需要精确圈数 + 停住保持时，用 `Mo_Move_*`

`Mo_PID_Increment_Control_DJI` 只负责“以当前实际位置为起点发一段增量”，
到位判定和保持要上层自己做，多次往返会因到位残差逐次累积。底层另有
一套完整的运动接口，适合“转 N 圈 → 精确停住 → 保持”的场合：

```c
// 转到绝对多圈角 24480°（68 圈），限速 240 RPM
Mo_Move_Absolute(C620, 5, 24480.0f, 240.0f, 1);

// 或相对当前再转 3.4 圈（12240°）
Mo_Move_Relative(C620, 5, 12240.0f, 240.0f, 1);

// 查状态：0 空闲 / 1 运动中 / 2 到位保持 / 3 堵转卸力
float remain;
if (Mo_Move_Status(C620, 5, &remain, 1) == 2) { /* 已到位并锁定 */ }
```

底层每个控制周期自动完成四件事：

| 环节 | 行为 |
|---|---|
| 梯形规划 | 速度上限 = min(设定限速, √(2·a·剩余角))，末段自动减速，不会冲过头 |
| 到位锁定 | 剩余 < 10° 时把目标改成**当前实际角度**并切位置环，不往指令终点顶，因此不会堵转 |
| 堵转保护 | 输出饱和且剩余角 500 ms 内减少不到 20° → 就地卸力，状态置 3 |
| 误差不累积 | 目标始终是**绝对多圈角**，不用“当前 + 增量”反复重算 |

所有 DJI 电机（GM6020 / C610 / C620）语义一致，只换第一个参数即可。
应用层就退化成“给目标 + 查状态”，`Lift_Task.c` 之前的原点记忆、到位判定、
保持锁定都可以删掉。

**前提**：通道必须已被 `DJI_Can_Enabel()` 开启。`Mo_Move_*` 内部会检查
`DJI_Can_IsEnabled(can_ch)`，未使能的通道直接拒绝启动、状态保持 0，
不会出现“动作卡在运动中”的情况；运行中被关闭的通道，查询状态时会自动
复位为 0，重新开启不会续跑旧动作。

### 4.4 GM6020 位置环

初始化里改用 `GM6020_stat`、`OutMax=30000`（电压指令），运行时设目标：

```c
Mo_PID_Position_Control_DJI(GM6020, 1, 90.0f, 1);   // 转到 90°
```

### 4.5 机械臂夹取任务（状态机示例）

```c
typedef enum { MOVE_TO_GRIP, GRIP, LIFT, DONE } TaskState;
static TaskState st = MOVE_TO_GRIP;

void Arm_Task(void) {
    switch (st) {
    case MOVE_TO_GRIP:
        Mo_PID_Position_Control_DJI(GM6020, 1, 30.0f, 1);   // 关节1 → 30°
        Mo_PID_Position_Control_DJI(GM6020, 2, 90.0f, 1);   // 关节2 → 90°
        if (fabsf(GM6020_stat[0][0].Pos.Error0) < 2.0f &&
            fabsf(GM6020_stat[0][1].Pos.Error0) < 2.0f) {
            st = GRIP;
        }
        break;
    case GRIP:
        Gripper_Close();      // 夹爪：舵机(PWM)或气动(IO)，不是这套 CAN 速度环
        st = LIFT;
        break;
    case LIFT:
        Mo_PID_Position_Control_DJI(GM6020, 2, 120.0f, 1); // 关节2 → 120°
        if (fabsf(GM6020_stat[0][1].Pos.Error0) < 2.0f) st = DONE;
        break;
    case DONE:
        break;
    }
}
```

把 `Arm_Task()` 放进独立的应用任务里周期调用即可（只设目标/读误差，不碰 CAN；不要放进中断）。

---

## 5. 到位判断

位置环的当前角度误差存在 `stat->Pos.Error0`（度，= 目标 − 实际）：

```c
// 到位：|误差| < 阈值（如 2°）
if (fabsf(C610_stat[0][4].Pos.Error0) < 2.0f) { /* 到位 */ }
```

> 该值在 MotorCtrl 任务里每 20 ms 更新一次，对机械臂到位判断足够。

---

## 6. 重力前馈标定（GM6020 机械臂）

位置环积分项能兜底消除稳态误差，但动态响应慢。标定前馈后响应更快：

```c
// F = k * sin(角度 + phase_deg)，加在电压指令上
Mo_Set_Gravity_FF_DJI(GM6020, 1, k, phase_deg, 1);
```

标定步骤（建议）：
1. `k=0, phase=0` 先跑位置环，记录稳定后的 `Pos.Error0`。
2. 逐步增大 `k`，直到静止时 `Pos.Error0` 接近 0 且不振荡。
3. `phase` 用于对齐「机构机械零点」与「电机电气零点」的相位差，按实际零点偏差整定。

---

## 7. 串口调参协议（速度环）

- 帧格式：`0x55 0xAA + Kp_hi Kp_lo + Ki_hi Ki_lo + Kd_hi Kd_lo`（8 字节）
- 三个 `int16` 大端，值为参数 ×100，范围 0~50
- 调参目标固定为 CAN1 / ID5，类型从配置表查；ID5 配置为 C610 时更新 `C610_stat[0][4].Speed`，配置为 C620 时更新 `C620_stat[0][4].Speed`
- 调参命令先进入 `motor_cmd_q`，由 MotorCtrl 任务在下一个 20 ms 周期应用中
- 成功回复 `OK Kp=... Ki=... Kd=...`

---

## 8. 注意事项

- C610/C620 混装时每个 ID 仍只能挂一台电机；C610 与 C620 的帧 ID 相同，不要给两台电机分配同一个 ID。
- GM6020 的反馈 ID（`0x205~0x20B`）与 C610/C620（`0x201~0x208`）重叠，同一路不要在这些重叠 ID 上混接 GM6020 和 C610/C620。
- 速度环 `OutMax` 必须匹配电机类型（C610/C620=1000 电流 / GM6020=30000 电压），否则量级错乱。
- 位置环参数（`Mo_PID_Position_Config_DJI`）和重力前馈（`Mo_Set_Gravity_FF_DJI`）当前为保守占位值，**需按实际负载/机构实测标定**。
- 只在 MotorCtrl 任务里调用 `Mo_PID_Callbakc_DJI` / `Mo_Time_Callback_DJI/DM`；其他任务不要直接操作 CAN 或调用周期回调。
- 增量角度环天然支持多圈（超 360°），由内部累计角度实现，不会丢圈。

---

## 9. 达妙电机（DM 系列 / MIT 协议）

### 9.1 三种模式

| 模式 | 下发帧 | 谁在闭环 | 适用 |
|------|--------|----------|------|
| 定速 | `0x200 + CAN ID`（float v_des） | **电机内部速度环** | 匀速转动、轮子 |
| 定角度 | `CAN ID`（MIT：p_des/v_des/Kp/Kd/t_ff） | **电机内部位置 PD** | 关节定位 |
| 增量角度 | 同上 | 同上 | 多圈相对运动 |

MIT 控制律：`τ = Kp·(p_des − p) + Kd·(v_des − v) + t_ff`（无积分，静差靠 `t_ff` 补）。

### 9.2 初始化与配置（全部在 HW_Config.c）

```c
// 统一入口，由 MotorCtrl 调用
Mo_Init();          // = Mo_Init_DJI() + Mo_Init_DM() + 通道使能
```

达妙电机用表驱动，加电机只是加一行：

```c
static const DM_Motor_Cfg_t dm_cfg[] = {
    { .can_ch = 1, .idx = 0,              // CAN1，槽位0 → CAN ID=1，反馈 ID=0x11
      .type = J4030, .enc = DM_ENC_2E,
      .p_max = 12.5f, .v_max = 20.0f, .t_max = 28.0f,   // 必须与调试助手一致
      .v_lim_dps = 240.0f, .mit_kp = 80.0f, .mit_kd = 3.0f,
      .grav_k = 0.0f, .grav_phase = 0.0f,
      .mode = DJI_CTRL_POSITION, .target = 90.0f },     // 上电转到 90°
};
```

### 9.3 API

```c
// 【配置函数】
void DM_Mo_Setting_Init(can_ch, idx, type, enc, p_max, v_max, t_max); // 协议+量程
void DM_Motion_Config(id, v_lim_dps, kp_mit, kd_mit, can_ch);         // 斜坡速度 + 内部 PD
void DM_Set_Gravity_FF(id, k, phase_deg, can_ch);                     // 重力前馈

// 运行时（随时可调，幂等）
void DM_PID_Speed_Control(id, rpm, can_ch);          // 定速
void DM_PID_Position_Control(id, angle_deg, can_ch); // 绝对角度（0~360°，最短路径）
void DM_PID_Increment_Control(id, delta_deg, can_ch);// 增量角度（可多圈）
void DM_Set_CtrlMode(id, mode, can_ch);
float DM_Pos_MultiTurn_Deg(id, can_ch);              // 读多圈累计角度
```

### 9.4 轨迹与保持的关系

```c
// 每 20ms 在 MotorCtrl 任务里执行：
step = v_lim_dps * 0.02f;                 // 本周最多走多少度
ref += clamp(target - ref, ±step);        // 目标做成斜坡
发 MIT(ref, v_ref, kp_mit, kd_mit, t_ff); // 位置保持交给电机
```

- MCU 只负责「让目标点平滑移动」，不承担保持。
- 位置保持由电机内部 kHz 级 PD 完成，**停止抖动远小于外部 50Hz 环**（实测稳态 SD = 0.00°）。

### 9.5 实测（DM-J4030 / CAN1 / 1 Mbps）

| 项 | 结果 |
|----|------|
| 定角度到位误差 | **0.1°** |
| 稳态标准差 | **0.00°** |
| 超调 | < 1° |
| 最大转速 | 5.6 rad/s（斜坡设 240°/s） |

### 9.6 达妙注意事项

- `p_max / v_max / t_max` 必须与调试助手「控制幅值」一致，否则反馈反算和 MIT 打包整体成比例偏。
- MIT 的 `p_des` 只能表示 **±p_max**（12.5 rad ≈ ±716°），**单次增量超过约 716° 会被截断**；多圈要分多次增量。
- 电机靠「收到帧才回反馈」。运行中按 `ERR=1` 的已使能反馈持续监视；超过 100ms 没有收到时视为掉线并补发一次使能，之后每 100ms 继续补发使能（在线时不发使能帧）；第二次超时仍未确认就置该电机的失效标志。失效后连续收到 2 帧 `ERR=1` 才会清除该电机的失效标志；全部电机恢复后全局失效标志归零、报警停止。Monitor 对未静音的报警响 4 次并停顿。按键清除报告不改变物理离线状态。
- 同一台电机不要同时开 MCU 侧 PID 和 `kp_mit/kd_mit`，两套环会互相打架。
- 达妙出厂是经典 CAN 1 Mbps 标准帧，总线配置用 `bsp_can_switch(&hfdcanX, CAN_CLASS, CAN_BR_1M)`。

---

## 10. 独立看门狗（IWDG）

看门狗走 CubeMX 配置，**不在生成代码里手写初始化**：

- 配置位置：`H7_prepared_Development.ioc` 的 IWDG1 → Prescaler `32`、Reload `1999`、Window `4095`
  （LSI 32 kHz ÷ 32 = 1 kHz，1 tick = 1 ms → 超时约 **2 s**；LSI 实际频率有 ±10% 偏差，超时随之浮动）
- 生成物：`Core/Inc/iwdg.h`、`Core/Src/iwdg.c`（`MX_IWDG1_Init()` / `hiwdg1`），由 `main.c` 自动调用
- CubeMX 会自动打开 `HAL_IWDG_MODULE_ENABLED`（`stm32h7xx_hal_conf.h`）、使能 LSI（`SystemClock_Config`）、把 `iwdg.c` 加进 CMake

启动阶段由 main 补喂。调度器启动后只有 Monitor 可喂狗。每 20 ms 检查一次心跳，关键任务正常时每约 100 ms 刷新 IWDG1。Monitor 首次检查为各任务提供一个完整的超时窗口。

| 任务 | 心跳超时 | 故障位 | 处理 |
|---|---:|---|---|
| MotorCtrl | 100 ms | 0x01 | 锁存并停止喂狗 |
| IMU | 100 ms | 0x02 | 锁存并停止喂狗 |
| RC | 200 ms | 0x04 | 锁存并停止喂狗 |
| Console | 1000 ms | 0x08 | 仅计数，恢复后 UART7 提示 |

- 心跳表示任务完成一轮处理。启动等待、IMU 标定或重试、没有遥控数据和电机掉线时仍更新。它不证明外设在线或运动安全。
- 超时后最多再等一个检查周期才会被发现。关键故障锁存后即使心跳恢复也不再喂狗。硬件复位时间从上次喂狗算起，标称约 2 秒。Monitor 自身卡死或无法运行时由硬件直接监督。
- 调试时查看 `wdg_timeout_mask`、`wdg_latched_mask`、`wdg_console_timeouts`。复位时保存 RCC 复位标志到 `wdg_reset_flags` 后清除硬件标志。关键任务故障记录保存在 DTCM 的 `.wdg_record` 段，启动时只在 IWDG1 复位且标记有效时读取并消费，结果见 `wdg_last_fault` 和 UART7。掉电不保留。无记录的 IWDG 复位只报告复位来源。
- Debug 断点暂停 IWDG1。心跳故障不会直接关闭电机输出，运动保护需单独设计。

---
## 10.1 FreeRTOS 内存故障

- `configCHECK_FOR_STACK_OVERFLOW=2` 在任务切换时检查任务栈边界的填充值。它覆盖所有 FreeRTOS 任务，不检查中断主栈，也不能保证捕获全部越界写入。Button 没有加入心跳表。
- `configUSE_MALLOC_FAILED_HOOK=1` 监测 heap_4 的分配失败，范围不包括标准库独立的 malloc 堆。
- 检测到上述故障后，钩子只写保留记录、屏蔽中断并等待 IWDG 复位。下次启动后查看 UART7 或 `wdg_last_fault`。0x10 表示任务栈溢出，`wdg_last_stack_task` 尽可能保留任务名；0x20 表示 FreeRTOS 堆分配失败。若故障持续发生在 Console 启动前，可能反复复位且没有串口输出。

## 11. ELRS 遥控器接收与解析（USART10 / CRSF）

工程已接入 ELRS 接收机的 CRSF 串口输出：可以解析 16 个遥控通道、链路统计，并维护遥控链路状态。

### 11.1 硬件与工程配置

- 串口：**USART10**，**420000 baud，8N1**
- 引脚：**PE2 = USART10_RX**，PE3 = USART10_TX（当前只做接收，未使用 TX）
- 接收方式：DMA + IDLE，`HAL_UARTEx_ReceiveToIdle_DMA`
- DMA：`DMA1_Stream1`，接收缓冲放在 `.dma_buffer` 段（RAM_D2）
- USART10 全局中断在 `RemoteControl_Init()` 中使能，`USART10_IRQHandler` 位于 [Remote_Control.c](Core/remote_control/Remote_Control.c)
- 外设初始化在 [usart.c](Core/Src/usart.c)，HAL 串口回调在 [Serial.c](Core/bsp/Serial.c) 中转发给 `remote_control`

### 11.2 支持的 CRSF 帧

| 类型 | 名称 | 解析内容 |
|------|------|----------|
| `0x16` | RC_CHANNELS_PACKED | 16 个通道 × 11 bit（LSB-first），22 字节负载 |
| `0x14` | LINK_STATISTICS | 上行 RSSI1/RSSI2、LQ、SNR、当前天线、RF mode、发射功率等 |

- 通道帧格式：`[0xC8][0x18][0x16][22 字节通道数据][CRC8]`，整帧 26 字节
- 帧长度、CRC 覆盖长度都由 `RC_CHANNEL_COUNT` 宏推导；当前 **16 个通道**
- CRC8：多项式 `0xD5`、初值 0，只覆盖 Type + Payload
- 通道 11-bit 值：`172 ≈ 988us`、`992 = 1500us`、`1811 ≈ 2012us`
- USART10 中断只把字节写入 stream buffer，解析器在 RC 任务中处理；支持拆包/粘包，收到合法 `0x16` 后更新 `g_rc`

### 11.3 遥控器状态与 API

```c
extern RemoteControl_t g_rc;

// g_rc.state            RC_STATE_DISCONNECTED / RC_STATE_CONNECTED
// g_rc.channels[16]     原始 11-bit 通道值
// g_rc.channel_norm[16] 归一化到 -1.0 ~ +1.0（×100 即 -100% ~ +100%）
// g_rc.lq / snr / rssi1 / rssi2 ...
```

状态机：

```
DISCONNECTED --收到合法 0x16 帧--> CONNECTED
CONNECTED    --超过 RC_LINK_TIMEOUT_MS(500ms) 没收到 0x16--> DISCONNECTED
```

- USART10 中断只把字节写入 stream buffer；CRSF 解析在 RC 任务中完成
- 超时由 RC 任务调用 `RemoteControl_Task(HAL_GetTick())` 判断
- RC 任务实现位于 `Core/rtos/rtos_tasks.c`

读取通道：

```c
if (RemoteControl_IsConnected()) {
    uint16_t raw = RemoteControl_GetChannel(1);            // CH1 原始 11-bit 值
    float    norm = RemoteControl_GetChannelNorm(1);       // -1.0 ~ +1.0
    float    pct  = g_rc.channel_norm[0] * 100.0f;         // -100% ~ +100%
}
```

### 11.4 相关文件

| 功能 | 文件 |
|------|------|
| 帧解析、遥控器状态机 | [Remote_Control.c](Core/remote_control/Remote_Control.c) / [Remote_Control.h](Core/remote_control/Remote_Control.h) |
| USART10 外设初始化 | [usart.c](Core/Src/usart.c) |
| 串口 HAL 回调转发 | [Serial.c](Core/bsp/Serial.c) |
| RC 任务 / CRSF 解析 | [rtos_tasks.c](Core/rtos/rtos_tasks.c) / [Remote_Control.c](Core/remote_control/Remote_Control.c) |

---

## 12. 报警类型（蜂鸣器）

### 启动音乐《兰花草》

每次上电或复位后，蜂鸣器先响两声，再完整播放一次《兰花草》（含尾奏，约 25 秒）。最后一个音符结束后，`Music` 任务恢复报警频率并退出。

换曲时只需修改 [Buzzer.c 顶部的 startup_music](Core/Hardware/Buzzer.c)，重新编译并烧录。每项依次填写频率（Hz）和时长（ms）。例如下面的乐谱先播放 440 Hz，再休止 100 ms，最后播放 523 Hz。

```c
static const Note startup_music[] = {
    {440, 300}, {0, 100}, {523, 300},
};
```

将乐谱清空为 `static const Note startup_music[] = {};` 即可跳过音乐，保留两声启动提示。

### 播放期间的报警

音乐播放期间控制、掉线检测、按键和喂狗照常执行。掉线报警声音等乐曲结束后才开始，已静音、清除或恢复的故障不响。短按静音只作用于故障报警。需要立即听到故障时请留空乐谱。

| 报警类型 | 触发条件 | 声音节奏 | 解除/结束 |
|---|---|---|---|
| 上电提示音 | MotorCtrl 完成电机初始化后 | `Buzzer_Alarm(100, 2)`：响 100ms、停 100ms，共 2 次，约 400ms，异步播放 | 自动结束 |
| 启动音乐 | 两声提示结束且乐谱非空 | 《兰花草》单声部旋律含尾奏，约 25 秒 | 播放一次，恢复报警频率并退出任务 |
| DM 链路故障报警 | 已配置的 DM 电机连续两个 100ms 窗口没有收到 `ERR=1` 反馈，置该电机 `link_fault=1`；存在未清除的掉线报告时 `g_dm_motor_fault=1` | Monitor 任务执行 `Buzzer_Alarm(100, 4)`：响 100ms、停 100ms，共 4 次，然后停顿 500ms；存在未静音故障则重复 | 故障电机连续收到 2 帧 `ERR=1` 后清除 `link_fault`；全部清除后 `g_dm_motor_fault=0`，Monitor 在下次检查时停止 |
| DJI 电机掉线报警 | 当前未实现 | 无 | — |

- DM 报警只在 `Core/rtos/rtos_tasks.c` 的 Monitor 任务中触发；蜂鸣器驱动在 `Core/Hardware/Buzzer.c`（TIM12_CH2 / PB15），上电默认静音。
- 如果 `HW_Config.c` 的 DM 配置表为空，不会产生 DM 报警；DJI 没有未接/掉线报警。
- 报警节奏宏：`DM_ALARM_BEEP_MS=100`、`DM_ALARM_BEEP_TIMES=4`、`DM_ALARM_PAUSE_MS=500`。
- 启动音和报警均由 Monitor 调用 `Buzzer_Process()` 推进。`Buzzer_Beep()` 和 `Buzzer_Alarm()` 立即返回。

## 13. 板载用户键

使用开发板配套 KEY 例程中的 PA15（低电平按下），不要按复位键。每 10 ms 采样，消抖 20 ms。

| 操作 | 蜂鸣器 | 掉线状态 |
|---|---|---|
| 短按松开 | 当前故障静音 | 保留每台电机的 link_fault 和全局 g_dm_motor_fault |
| 长按满 2 秒 | 当前故障静音，持续按住不重复触发 | 清除全部已登记报警报告，DM 标志在下个控制周期同步 |
| 同一台恢复后再掉线，或另一台新增掉线 | 重新报警 | 每台按 CAN 和 ID 独立记录 |

`link_offline` 表示实际掉线。按键不影响每 100 ms 补发使能、两帧 ERR=1 恢复、启动提示音或看门狗。清错不会伪造有效反馈、复位 MCU 或清除硬件故障。静音与清除状态不跨复位保留。

新增报警源可在 [Alarm.h](Core/Hardware/Alarm.h) 分配独立位，任务中调用 `Alarm_Update(来源掩码, 当前故障位)`，恢复时也要上报 0。低 24 位属于 DM，剩余 8 位预留。用 `Alarm_Reported()` 查看未清除报告，`Alarm_Audible()` 查看当前需要发声的故障。
