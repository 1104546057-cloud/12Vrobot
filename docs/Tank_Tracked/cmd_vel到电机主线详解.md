# 履带坦克：从 ROS `/cmd_vel` 到电机

这份文档只讲一条主线：

**ROS 发出整车速度指令 → 串口送到 STM32 → STM32 拆成左右两条履带的目标速度 → PI 闭环算出 PWM → 驱动芯片带动左右电机。**

读完后，你应该能顺着源码把这条路走通，并且知道每一站数据长什么样、在哪个文件、哪个函数。

本文针对资料目录 `E:\BaiduNetdiskDownload\坦克小车开发手册` 里的 **履带式坦克**。这套资料是两驱底盘：左右各一条履带，靠两侧速度差转向。`linear.y` 对它没有意义。

源码仓库：

https://github.com/1104546057-cloud/12Vrobot

---

## 车型图片

下面这些图用来确认本文写的是履带坦克。请对照你手上的车：左右各一条履带，左右各一个驱动电机，OLED 应显示 `Tank`。

图 1. T800S Pro 履带式移动机器人外观。左右各一条履带，靠两侧速度差转向。出自《T800S Pro 航模遥控器操作说明书》封面。

![T800S Pro 履带车外观](images/01_t800_tracked.jpg)

图 2. 车上的 STM32F407 控制板。ROS 串口在板子上方，编码器接口在下方。

![履带车控制板](images/02_tank_board.jpg)

图 3. 控制板接口说明。电位器用来选车型，ROS 串口对应串口 3。履带车只用编码器 1 和编码器 2。出自 24V 操作说明书第 3 页。

![履带车控制板接口](images/03_tank_board_labeled.jpg)

图 4. 24V 电源分配板。电池进总输入，再分给左右电机驱动器。

![24V 电源分配板](images/04_power_board.png)

图 5. 左右电机、驱动器和编码器接线。左电机接编码器 1，右电机接编码器 2。出自 24V 操作说明书第 4 页。

![左右电机接线](images/05_motor_wiring.jpg)

图 6. 电池、电源板、控制板和左右驱动器的供电关系。出自 24V 操作说明书第 6 页。

![履带车供电接线](images/06_power_wiring.jpg)

图 7. 履带车 OLED 显示内容。这一页同时列出了履带车和阿克曼，请看履带车一栏，第一行应出现 `Tank`。出自开发手册第 15 页。

![履带车 OLED](images/07_tank_oled.png)

---

## 0. 先看整条路

```mermaid
flowchart TD
    A["键盘 / 导航节点<br/>发布 /cmd_vel"] --> B["底盘驱动节点<br/>Cmd_Vel_Callback"]
    B --> C["11 字节串口帧<br/>115200"]
    C --> D["STM32 串口3 接收中断<br/>USART3_IRQHandler"]
    D --> E["全局变量<br/>Move_X Move_Z"]
    E --> F["Balance_task 每 10ms<br/>Drive_Motor"]
    F --> G["左右履带目标速度<br/>MOTOR_A/B.Target"]
    H["左右编码器<br/>Read_Encoder"] --> I["实际履带速度<br/>MOTOR_A/B.Encoder"]
    G --> J["增量式 PI<br/>Incremental_PI_A/B"]
    I --> J
    J --> K["MOTOR_A/B.Motor_Pwm"]
    K --> L["Set_Pwm 写定时器"]
    L --> M["左右履带电机"]
```

这条路可以分成两大段：

1. **下行控制**：`/cmd_vel` 一路传到电机。这是本文主线。
2. **上行回传**：电机转起来后，编码器把实际速度报回 ROS。它不负责让电机转，但能证明主线是闭环的。

和前面两款车比：

- M500 四驱要把速度拆成四个轮子。
- L150Pro 阿克曼要算后轮速度和前轮舵机。
- 这辆履带车只拆 **左右两条履带**。`Move_Z` 是绕竖直轴的角速度，单位 rad/s。

最重要的分工是：

- ROS **不知道** 左右履带，也 **不知道** PWM。
- STM32 **才负责** 分左右速度、测速度、算 PWM、输出到驱动芯片。

---

## 1. 源码根目录

后文路径都按 GitHub 仓库写。点开链接即可看到对应文件。

仓库首页：

https://github.com/1104546057-cloud/12Vrobot

本车目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/Tank_Tracked

### 1.1 下位机 STM32 源码

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/Tank_Tracked/STM32

后文把这个目录简写成 `STM32/`。

资料包 `坦克小车开发手册` 里有手册、串口协议、CAN 协议和 ROS 驱动包，**没有单独的 STM32 工程**。本机上能对上这辆履带车、并且实现 ROS 串口 3 协议的固件，是：

`D:\BaiduNetdiskdownload\小车（12V）\stm32代码\stm32_F407VET6_6250_bluetooth.rar`

这份固件和上一辆 M500 用的是同一套多车型程序。区别在电位器档位：

- M500 要拨到四驱，`Car_Mode == 4`。
- 履带坦克要拨到履带，`Car_Mode == 5`，也就是 `Tank_Car`。

头文件里 `T800S_PRO` 为 `1`，履带档会装入 T800S Pro 的轮距、轮径、减速比和编码器线数。

同目录还有一份 `T800S_PRO_MC6.rar`。那是航模 MC 遥控专用固件，左右履带运动学相同，但遥控接收走 SBUS。本文主线按 ROS 串口 3 来写，所以上传的是蓝牙/ROS 这份固件。

### 1.2 ROS1 底盘驱动

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/Tank_Tracked/ROS1

后文简写成 `ROS1/`。

资料包里的 `ROS1底盘驱动包.rar` 与上一辆 12V 车的 ROS1 包字节相同。

### 1.3 ROS2 底盘驱动

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/Tank_Tracked/ROS2

后文简写成 `ROS2/`。

ROS2 包里有专门的履带启动文件 [`tank.launch.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS2/launch/tank.launch.py)。它把 `akm_cmd_vel` 设成 `none`，订阅的仍是 `/cmd_vel`。

ROS1 和 ROS2 发给 STM32 的串口协议相同。下面以 ROS1 为主，ROS2 只标出对应文件。

### 1.4 键盘遥控

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/Tank_Tracked/keyboard

---

## 2. 主线上每一站的数据形态

用一条具体命令贯穿全文：

```text
/cmd_vel
  linear.x  = 0.30 m/s
  linear.y  = 0.00 m/s
  angular.z = 0.50 rad/s
```

含义：车以 0.30 m/s 前进，同时以 0.50 rad/s 左转。

| 站点 | 所在位置 | 数据形态 | 这条命令此时的样子 |
|---|---|---|---|
| 1 | ROS 话题 `/cmd_vel` | `geometry_msgs/Twist` 浮点数 | `0.30`，`0.50` |
| 2 | ROS 底盘驱动 | 11 字节串口帧 | `300`，`500` |
| 3 | STM32 串口 3 中断 | `Move_X` / `Move_Z` | `0.30`，`0.50` |
| 4 | `Drive_Motor()` | 左右履带 `Target` | 左 `0.222`，右 `0.378` |
| 5 | 编码器 + PI | 左右 `Motor_Pwm` | 带符号整数，约 `-15960~15960` |
| 6 | `Set_Pwm()` | 定时器 PWM / 电机电压 | 左慢右快，车向左前方走 |

后面每一章都按这张表往下走。

左右履带速度是这样算出来的：

```text
轮距 Wheel_spacing = 0.312 m
左履带 = Vx - Vz * 轮距 / 2 = 0.30 - 0.50 * 0.312 / 2 = 0.222 m/s
右履带 = Vx + Vz * 轮距 / 2 = 0.30 + 0.50 * 0.312 / 2 = 0.378 m/s
```

左转时左履带慢、右履带快，车头向左偏。

---

## 3. 主线开始前，下位机必须先具备的条件

这些条件不满足时，后面即使 `/cmd_vel` 发对了，电机也不会转。

先看这张总图。它画的是履带底下位机从上电到允许输出 PWM 的整条启动链。后面 3.1 到 3.5 再按源码把每个节点拆开。

图 8. STM32 履带底盘启动与电机使能流程。对应 T800S Pro、ROS 串口控制。

![STM32 履带底盘启动与电机使能流程](images/08_startup_enable_flow.png)

### 3.0 这张流程图在讲什么

这张图分成三段：

1. **硬件初始化与任务启动**：先把串口、车型参数、编码器和 PWM 准备好，再让 FreeRTOS 开始跑任务。
2. **开机保护与指令接收**：前约 10 秒丢掉 ROS 指令，并锁住电机；10 秒后才接收速度帧，并解开软件锁。
3. **周期控制与输出保护**：`Balance_task` 每 10 ms 检查一次总闸。总闸通过，才按控制量输出 PWM。

图上的数据可以分成三条：

| 数据 | 从哪里来 | 到哪里去 | 作用 |
|---|---|---|---|
| ROS 速度帧 | 串口 3，`PD8` / `PD9`，115200 | `USART3_IRQHandler` 拆成 `Move_X`、`Move_Z` | 告诉底盘整车要前进多快、转多快 |
| 软件失能标志 `Flag_Stop` | `MPU6050_task` 按开机计时改写 | `Turn_Off()` 读取 | 前 10 秒强制为 1，电机不能动 |
| PWM | `Balance_task` 在总闸通过后计算 | 定时器比较寄存器，再进电机驱动 | 真正带动左右履带 |

还有一条回传，画在图底部：`data_task` 每 50 ms 把实际速度送回 ROS。它不负责让电机转，只负责告诉上位机车现在走得怎样。

下面按图上的节点说明。

#### 01 硬件初始化与任务启动

**节点：上电 · `main()` · `systemInit()`**

作用：程序入口。上电后先进入 `main()`，立刻调用 `systemInit()` 做硬件初始化。这时还没有任务调度，电机控制也还没开始。

数据：此时还没有 `Move_X` / `Move_Z`。`Flag_Stop` 的初值是 `1`，表示软件先锁住电机。

**节点：初始化 USART3**

作用：打开 ROS 串口。引脚是 `PD8`、`PD9`，波特率 115200，并打开接收中断 `RXNE`。板子上标着 `ROS串口` 的那个口，就是这一路。

数据：后面 ROS 发来的 11 字节速度帧，都从这里进入 STM32。初始化只是把路打开，这一步还不会改 `Move_X`。

**节点：`Robot_Select()` 选择履带档**

作用：读电位器，决定当前车型。履带车必须选到 `Car_Mode == 5`，也就是 `Tank_Car`。OLED 应显示 `Tank`。

数据：选中后装入 T800S Pro 参数：左右履带间距 `0.312 m`，主动轮直径 `0.0517 m`。随后算出每圈计数 `2600`、轮周长约 `0.1624 m`。后面编码器换算实际速度要用这两个量。如果 OLED 还显示 `4WD`，后面会按四驱拆四个轮速，履带车就会走错。

**节点：初始化编码器与 PWM**

作用：打开测速和出力的硬件。编码器走 `TIM2` / `TIM3` / `TIM4` / `TIM5`。当前走板载驱动，PWM 频率 10 kHz。

数据：编码器负责把履带转了多少，变成实际速度。PWM 负责把控制量变成驱动板上的电压。履带车真正驱动的是电机 A 和电机 B；电机 C、D 的目标速度后面会被写成 0。

**节点：启动 FreeRTOS 调度器**

作用：`main()` 创建 `start_task`，再启动调度器。`start_task` 再创建真正干活的任务：

- `Balance_task`：每 10 ms 做一次电机控制
- `MPU6050_task`：每 10 ms 读 IMU，并管理开机 10 秒锁
- `data_task`：每 50 ms 把实际速度回传 ROS

数据：从这里开始，接收中断、IMU 任务、控制任务可以并行跑。主线后面的周期控制，都建立在这一步之后。

#### 02 开机保护与指令接收

这一段左右两条路同时进行。左边管 ROS 指令能不能进来，右边管电机软件锁能不能解开。两边都用 `CONTROL_DELAY = 1000`。两个计数器都按 100 Hz 增加，所以大约 10 秒。

**节点：`USART3_IRQHandler` · 串口接收中断**

作用：每收到 1 个字节就进一次中断。它先看 `Time_count < CONTROL_DELAY` 是否成立。`Time_count` 由 `Balance_task` 每 10 ms 加 1。

**左边红框：丢弃本次数据，中断直接返回**

条件：开机还不到约 10 秒。

作用：保护。这期间即使 ROS 已经在发 `/cmd_vel`，STM32 也把字节读掉后直接丢掉。

数据：`Move_X`、`Move_Z` 保持原值，通常是 0。指令进不了主线。

**左边绿框：处理有效速度帧，更新 `Move_X` / `Move_Z`**

条件：开机已经达到约 10 秒。

作用：把 11 字节帧拼起来，检查帧头、帧尾和校验。通过后写成整车目标速度。

数据：

```text
ROS 串口帧
  → Move_X  前进速度，m/s
  → Move_Z  绕竖直轴角速度，rad/s
```

履带车不用 `Move_Y`。这两个量会一直留在全局变量里，等下一个 10 ms 控制周期来取。

**节点：`MPU6050_task` · 100 Hz**

作用：每 10 ms 读一次 IMU，并用 `Deviation_Count` 计时。它同时负责开机锁。

**右边红框：保持电机锁定，`Flag_Stop = 1`**

条件：`Deviation_Count < CONTROL_DELAY`。

作用：开机前约 10 秒，软件失能标志一直为 1。后面 `Turn_Off()` 看到它，就会禁止输出 PWM。

数据：`Flag_Stop = 1` 流向第 03 段的总闸。

**右边绿框：仅在等于阈值时解锁，`Flag_Stop = 0`**

条件：计数刚好到达 `CONTROL_DELAY`。

作用：只在这一拍把 `Flag_Stop` 改成 0。之后电机才有机会按控制量转。

数据：`Flag_Stop = 0` 同样流向第 03 段。图上的虚线就是这条标志位。它不是速度，只是一把软件锁。

#### 03 周期控制与输出保护

**节点：`Balance_task` · 每 10 ms 调用 `Turn_Off()` 检查**

作用：这是运动控制的总闸。每个 10 ms 周期里，它会先取编码器实际速度，再根据当前模式得到目标速度。ROS 模式下，目标来自 `Move_X`、`Move_Z`，由 `Drive_Motor()` 拆成左右履带目标速度。然后调用 `Turn_Off()`，检查三件事：

- 电池电压是否 `< 10`
- 使能开关 `PD3` 是否在 ON
- `Flag_Stop` 是否仍为 1

数据进入这个节点的有：

```text
Move_X / Move_Z     来自串口 3
左右履带实际速度     来自编码器
Flag_Stop           来自 MPU6050_task
电池电压、PD3        来自硬件采样
```

**节点：PWM 清零，禁止电机驱动**

条件：上面三条里任意一条成立。

作用：立刻把 PWM 清零，电机驱动被禁止。这时即使 `Move_X` 已经有速度，电机也不会转。

数据：输出到定时器的 PWM 变成 0。

**节点：允许按控制量输出 PWM**

条件：电压正常、使能开关在 ON、`Flag_Stop == 0`。

作用：进入速度闭环，按左右履带的目标速度和实际速度算出 PWM，再写到定时器。

数据：

```text
Move_X / Move_Z
  → 左履带目标速度 MOTOR_A.Target
  → 右履带目标速度 MOTOR_B.Target
  → 电机 C、D 目标速度写成 0
  → PI 比较目标速度和实际速度
  → MOTOR_A.Motor_Pwm / MOTOR_B.Motor_Pwm
  → Set_Pwm() 写定时器
  → 左右履带电机
```

图上写的“履带使用电机 A、B，C、D 目标速度为 0”，就是这个意思。

**图底部：速度反馈**

`data_task` 每 50 ms 跑一次。它用左右履带实际速度做运动学正解，得到整车 `X_speed`、`Z_speed`，再经串口 3 回传 ROS。履带按每转 `2600` 计数、轮周长 `0.1624 m` 换算速度。

把整张图串起来，数据是这样走的：

```text
上电
  → 初始化串口 3、履带参数、编码器、PWM
  → 启动 Balance_task / MPU6050_task / data_task
  → 前 10 秒：串口丢指令，Flag_Stop = 1，PWM 清零
  → 10 秒后：串口写入 Move_X / Move_Z，Flag_Stop = 0
  → 每 10 ms：Turn_Off() 检查电压、PD3、Flag_Stop
  → 通过后：拆左右履带速度，PI 算出 PWM，驱动电机
  → 每 50 ms：把实际速度回传 ROS
```

后面 3.1 到 3.5 是这张图对应的源码位置。第 4 节以后，才从 `/cmd_vel` 开始走主线。

### 3.1 程序入口

文件：[`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/USER/main.c)

```c
int main(void)
{ 
    systemInit();
	xTaskCreate(... start_task ...);
	vTaskStartScheduler();
}
```

对应位置：[`main.c` 第 16~27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/USER/main.c#L16-L27)

`main()` 先做硬件初始化，再启动 FreeRTOS。真正控制电机的任务在 `start_task()` 里创建：

文件：[`STM32/USER/main.c` 第 36~41 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/USER/main.c#L36-L41)

```c
   	xTaskCreate(Balance_task,  "Balance_task",  ...);
	xTaskCreate(MPU6050_task,  "MPU6050_task",  ...);
    xTaskCreate(show_task,     "show_task",     ...);
    xTaskCreate(led_task,      "led_task",      ...);
    xTaskCreate(pstwo_task,    "PSTWO_task",    ...);
    xTaskCreate(data_task,     "DATA_task",     ...);
```

和主线直接相关的是：

| 任务 / 中断 | 文件 | 作用 |
|---|---|---|
| `Balance_task` | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c) | 每 10 ms 做一次电机控制 |
| `USART3_IRQHandler` | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c) | 接收 ROS 下发的速度帧 |
| `data_task` | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c) | 每 50 ms 把实际速度回传 ROS |
| `MPU6050_task` | [`STM32/HARDWARE/MPU6050/MPU6050.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/MPU6050/MPU6050.c) | 开机 10 秒内锁住电机 |

### 3.2 串口 3 必须先初始化

文件：[`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c) 的 `systemInit()`

```c
	//串口3初始化，通信波特率115200，串口3为默认用于与ROS端通信的串口
	uart3_init(115200);
```

对应位置：[`system.c` 第 148~149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L148-L149)

`uart3_init()` 本身在：

文件：[`STM32/HARDWARE/usartx.c` 第 343~385 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L343-L385)

关键信息：

- 引脚：`PD8`、`PD9`
- 波特率：115200
- 打开接收中断：`USART_IT_RXNE`

资料包里的《STM32F407开发手册》和《串口协议》都写明：ROS 和底盘控制器走 **串口 3**，波特率 115200。板子上标着 `ROS串口` 的那个口，就是这一路。

同一份 `systemInit()` 还会初始化 CAN，波特率 1M：

[`system.c` 第 167 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L167)

```c
	CAN1_Mode_Init(1,7,6,3,0);
```

CAN 不是本文主线。资料包《履带车CAN协议》里，上位机用标准帧 `0x181` 下发同样的三轴速度。收到后也会写成 `Move_X` / `Move_Z`，后面仍走 `Drive_Motor()`。

### 3.3 电位器必须选到履带

文件：[`STM32/BALANCE/system.c` 第 172 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L172) 调用 `Robot_Select()`。

文件：[`STM32/BALANCE/robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.c)

```c
	Divisor_Mode=2048/CAR_NUMBER+5;
	Car_Mode=(int) ((Get_adc_Average(Potentiometer,10))/Divisor_Mode);
  if(Car_Mode>5)Car_Mode=5;
```

对应位置：[`robot_select_init.c` 第 18~20 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.c#L18-L20)

`Car_Mode` 的枚举在 [`system.h` 第 43~50 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.h#L43-L50)：

```c
	Mec_Car = 0, 
	Omni_Car, 
	Akm_Car, 
	Diff_Car, 
	FourWheel_Car, 
	Tank_Car
```

所以 `Tank_Car == 5`。OLED 应显示 `Tank`。如果还显示 `4WD`，后面会按四驱拆四个轮速，履带车就会走错。

履带档装参在 [`robot_select_init.c` 第 70~87 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.c#L70-L87)：

```c
		case Tank_Car:  
			#elif T800S_PRO
			Robot_Init(Tank_wheelSpacing,        0,                        0,                     GEAR_50F, Hall_13, Tank_WheelDiameter);  break;
```

对应参数在 [`robot_select_init.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h)：

| 参数 | 位置 | 数值 |
|---|---|---|
| 车型开关 `T800S_PRO` | [第 45 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L45) | `1` |
| 左右履带间距 | [第 118 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L118) | `0.312 m` |
| 主动轮直径 | [第 300 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L300) | `0.0517 m` |
| 减速比 / 编码器线数 | [`robot_select_init.c` 第 87 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.c#L87) | `50` / `13` |

装参函数 `Robot_Init()` 在 [`robot_select_init.c` 第 113~149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.c#L113-L149)。它会算出：

```text
Encoder_precision = 4 × 13 × 50 = 2600
Wheel_perimeter   = 0.0517 × π ≈ 0.1624 m
```

后面编码器换算履带速度要用这两个量。

资料包《24V直流无刷电机控制操作说明书》写的是增量式光电编码器。当前这份固件在履带档装的是霍尔 13 线。如果实车编码器线数和这里不一致，速度闭环的实际速度会算错。

### 3.4 编码器和 PWM 必须先初始化

文件：[`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c)

- 编码器初始化：[第 176~185 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L176-L185)，`Encoder_Init_TIM2/3/4/5()`
- PWM 初始化：[第 200~211 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L200-L211)

当前 `HIGH_POWER_DRIVER_V2` 和 `HIGH_POWER_DRIVER_V3` 都是 `0`，见 [`robot_select_init.h` 第 221~222 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L221-L222)。所以走板载驱动，PWM 初始化参数是 `TIM1/TIM9/TIM10/TIM11_PWM_Init(16799, 0)`，频率 10 kHz。

编码器初始化函数在 [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/encoder.c)。  
PWM 引脚宏在 [`STM32/HARDWARE/motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/motor.h)。

履带车真正用到的是电机 A 和电机 B。电机 C、D 的目标速度在履带分支里被写成 0。

### 3.5 开机 10 秒内电机被锁住

文件：[`STM32/HARDWARE/MPU6050/MPU6050.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/MPU6050/MPU6050.c)

```c
	if(Deviation_Count<CONTROL_DELAY) //开机前10秒
		{
			Flag_Stop=1;
		}
	else
		{  
			if(Deviation_Count==CONTROL_DELAY)
				Flag_Stop=0;
```

对应位置：[`MPU6050.c` 第 476~485 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/MPU6050/MPU6050.c#L476-L485)

`CONTROL_DELAY` 定义在 [`STM32/BALANCE/system.h` 第 110 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.h#L110)，值为 `1000`。IMU 任务 100 Hz，所以大约 10 秒。开发手册也写了：上电后 10 秒内电机强制失能，这期间串口 1 和串口 3 不接收数据。

这 10 秒里，串口 3 中断也会直接丢弃数据：

文件：[`STM32/HARDWARE/usartx.c` 第 656~659 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L656-L659)

```c
		if(Time_count<CONTROL_DELAY)
			//开机10秒前不处理数据
		  return 0;	
```

同时，运动任务里还有总闸 `Turn_Off()`：

文件：[`STM32/BALANCE/balance.c` 第 471~485 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L471-L485)

下面任意一条成立，PWM 都会被清零：

- 电池电压 `< 10`
- 使能开关 `PD3` 不在 ON
- `Flag_Stop == 1`

---

## 4. 第 1 站：谁往 `/cmd_vel` 发速度

主线的起点不是底盘驱动，而是 **发布 `/cmd_vel` 的节点**。常见来源有两个：

1. 键盘遥控节点
2. 导航 / 路径跟踪节点

它们发布的都是同一种消息：`geometry_msgs/Twist`。

履带车真正有用的字段只有两个：

| 字段 | 含义 | 本例 |
|---|---|---|
| `linear.x` | 前进速度，m/s，向前为正 | `0.30` |
| `angular.z` | 绕竖直轴角速度，rad/s，逆时针为正 | `0.50` |

`linear.y` 是横移。开发手册写明：差速车、阿克曼、履带车、四驱车都不支持 Y 轴移动。键盘节点即使填了 `linear.y`，STM32 的履带逆解也不会用它。

### 4.1 键盘节点怎样发出这条命令

ROS1 启动文件：

[`keyboard/ros1/launch/keyboard_teleop.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros1/launch/keyboard_teleop.launch)

```xml
    <remap from="turtlebot_teleop_keyboard/cmd_vel" to="/cmd_vel"/>
```

它把键盘节点自己的 `cmd_vel` 重映射到全局 `/cmd_vel`。

键盘脚本：

[`keyboard/ros1/scripts/turtlebot_teleop_key.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros1/scripts/turtlebot_teleop_key.py)

- 发布者：[第 100 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros1/scripts/turtlebot_teleop_key.py#L100)
- 默认前进速度 `0.2` m/s、转向速度 `0.5` rad/s：[第 89~90 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros1/scripts/turtlebot_teleop_key.py#L89-L90)
- 真正发布：[第 197 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros1/scripts/turtlebot_teleop_key.py#L197)

开发手册里的启动方式是：

```text
roslaunch dlrobot_robot base_serial.launch
roslaunch dlrobot_robot_rc keyboard_teleop.launch
```

ROS2 键盘脚本在 [`keyboard/ros2/dlrobot_keyboard.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/keyboard/ros2/dlrobot_keyboard.py)。

---

## 5. 第 2 站：ROS 把速度打包成 11 字节

底盘驱动节点订阅 `/cmd_vel`，回调函数是 `Cmd_Vel_Callback()`。

ROS1 订阅位置：[`ROS1/src/dlrobot_robot.cpp` 第 488 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS1/src/dlrobot_robot.cpp#L488)

```cpp
  Cmd_Vel_Sub     = n.subscribe("cmd_vel",     100, &turn_on_robot::Cmd_Vel_Callback, this);
```

ROS1 回调：[`dlrobot_robot.cpp` 第 47~86 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS1/src/dlrobot_robot.cpp#L47-L86)

ROS2 对应回调：[`ROS2/src/dlrobot_robot.cpp` 第 52~92 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS2/src/dlrobot_robot.cpp#L52-L92)

打包规则和手册一致：速度先乘 1000，变成 mm/s 或 0.001 rad/s，再拆成高 8 位和低 8 位。

```cpp
  Send_Data.tx[0]=FRAME_HEADER; //帧头0X7B
  Send_Data.tx[1] = 0;
  Send_Data.tx[2] = 0;

  transition = twist_aux.linear.x*1000;
  Send_Data.tx[4] = transition;
  Send_Data.tx[3] = transition>>8;

  transition = twist_aux.linear.y*1000;
  Send_Data.tx[6] = transition;
  Send_Data.tx[5] = transition>>8;

  transition = twist_aux.angular.z*1000;
  Send_Data.tx[8] = transition;
  Send_Data.tx[7] = transition>>8;

  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK);
  Send_Data.tx[10]=FRAME_TAIL; //帧尾0X7D
```

本例代入后：

```text
linear.x  = 0.30  -> 300  = 0x012C
linear.y  = 0.00  -> 0    = 0x0000
angular.z = 0.50  -> 500  = 0x01F4
```

11 字节帧：

| 字节 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 内容 | 帧头 | 预留 | 预留 | X 高 | X 低 | Y 高 | Y 低 | Z 高 | Z 低 | BCC | 帧尾 |
| 本例 | `7B` | `00` | `00` | `01` | `2C` | `00` | `00` | `01` | `F4` | 前 9 字节异或 | `7D` |

然后通过串口发给 STM32：

```cpp
    Stm32_Serial.write(Send_Data.tx,sizeof (Send_Data.tx));
```

ROS1 启动文件 [`ROS1/launch/base_serial.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS1/launch/base_serial.launch) 默认串口 `/dev/ttyACM0`、波特率 `115200`。ROS2 履带启动文件 [`tank.launch.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS2/launch/tank.launch.py) 也是这两个值。

---

## 6. 第 3 站：STM32 串口 3 中断拆出 Move_X 和 Move_Z

文件：[`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c)

函数：`USART3_IRQHandler()`，[第 648~707 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L648-L707)

它做这些事：

1. 开机 10 秒内直接返回。
2. 等到帧头 `0x7B`，收满 11 字节。
3. 检查帧尾 `0x7D` 和 BCC。
4. 清掉 APP、PS2、CAN 等模式标志，进入串口 3 控制。
5. `RosCmdUpdate++`，表示刚收到一帧新命令。
6. 把 3 个 short 还原成 `Move_X`、`Move_Y`、`Move_Z`。

还原函数是 `XYZ_Target_Speed_transition()`，[第 817~828 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L817-L828)：

```c
	transition=((High<<8)+Low); 
	return 
		transition/1000+(transition%1000)*0.001; //单位转换, mm/s->m/s
```

本例还原后：

```text
Move_X = 0.30
Move_Y = 0.00
Move_Z = 0.50
```

履带分支里，`Move_Z` **就是角速度 rad/s**。这一点和阿克曼车不同：阿克曼车会把 `Vz` 再换成前轮转角。履带车在 [`usartx.c` 第 700~703 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L700-L703) 直接保存角速度。

如果大约 2 秒没有新的 ROS 帧，`Balance_task` 会把速度清零：

[`balance.c` 第 196~205 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L196-L205)

```c
			if(i++ == 200){
			    i= 0;
	            if(RosCmdUpdate == 0)
	            {
	               Move_X=0;
				   Move_Y=0;
				   Move_Z=0;
				}
				RosCmdUpdate = 0;
		   	}
```

控制周期 10 ms，数到 200 就是 2 秒。所以上位机要持续发 `/cmd_vel`，停发后车会停。

---

## 7. 第 4 站：Drive_Motor 把整车速度拆成左右履带速度

`Balance_task` 每 10 ms 跑一次。只要当前不是 APP 或 PS2 模式，就会调用：

[`balance.c` 第 230 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L230)

```c
				else                      Drive_Motor(Move_X, Move_Y, Move_Z);
```

`Drive_Motor()` 从 [第 27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L27) 开始。履带分支在 [第 164~177 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L164-L177)：

```c
		else if (Car_Mode==Tank_Car) 
		{
			MOTOR_A.Target  = Vx - Vz * (Wheel_spacing) / 2.0f;    //计算出左轮的目标速度
		    MOTOR_B.Target =  Vx + Vz * (Wheel_spacing) / 2.0f;    //计算出右轮的目标速度
			
		    MOTOR_A.Target=target_limit_float( MOTOR_A.Target,-amplitude,amplitude); 
	        MOTOR_B.Target=target_limit_float( MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=0;
			MOTOR_D.Target=0;
		}
```

这就是开发手册里两轮差速模型的代码形式：

```text
左 = Vx - Vz * D / 2
右 = Vx + Vz * D / 2
```

`D` 就是左右履带间距 `Wheel_spacing`。`Vy` 没有进入这两行。

限幅 `amplitude` 在函数开头，值为 `3.5` m/s：

[`balance.c` 第 29 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L29)

本例结果：

```text
MOTOR_A.Target = 0.222 m/s
MOTOR_B.Target = 0.378 m/s
MOTOR_C.Target = 0
MOTOR_D.Target = 0
```

到这里，ROS 的整车速度已经变成左右两条履带各自该转多快。

---

## 8. 第 5 站前半：编码器测出左右履带实际速度

同一个 10 ms 周期里，先读编码器：

[`balance.c` 第 220 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L220)

```c
			Get_Velocity_Form_Encoder();
```

函数在 [`balance.c` 第 857~898 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L857-L898)。

它先调用 `Read_Encoder()` 读 TIM2~TIM5 的计数，读完清零。`Read_Encoder()` 在 [`encoder.c` 第 196~208 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/encoder.c#L196-L208)。

履带档的方向处理：

[`balance.c` 第 877 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L877)

```c
			case Tank_Car:      Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr= -OriginalEncoder.B;                                                                       break;
```

随后四个 `HALL*_REVERSE` 都是 `1`，见 [`robot_select_init.h` 第 214~217 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L214-L217)，所以 A、B 还会再取一次反。

速度换算：

```c
		MOTOR_A.Encoder= Encoder_A_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;
		MOTOR_B.Encoder= Encoder_B_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;
```

含义：

```text
实际速度 m/s = 这 10 ms 的计数 × 100 × 轮周长 / 每圈计数
```

`MOTOR_A.Encoder`、`MOTOR_B.Encoder` 就是左右履带当前实际速度。PI 下一步拿它们和 `Target` 比较。

---

## 9. 第 5 站后半：PI 把速度误差变成 PWM

电压、使能开关、`Flag_Stop` 都正常时，进入速度闭环：

[`balance.c` 第 246~249 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L246-L249)

```c
					 MOTOR_A.Motor_Pwm=Incremental_PI_A(MOTOR_A.Encoder, MOTOR_A.Target);
					 MOTOR_B.Motor_Pwm=Incremental_PI_B(MOTOR_B.Encoder, MOTOR_B.Target);
					 MOTOR_C.Motor_Pwm=Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
					 MOTOR_D.Motor_Pwm=Incremental_PI_D(MOTOR_D.Encoder, MOTOR_D.Target);
```

履带车真正起作用的是 A 和 B。C、D 的目标是 0。

`Incremental_PI_A()` 在 [`balance.c` 第 524 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L524) 起。履带车走差速/履带这一支，[第 528~532 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L528-L532)：

```c
      if(Car_Mode == Diff_Car || Car_Mode == Tank_Car)
      	{
            if(Target == 0 && (MOTOR_A.Encoder * MOTOR_B.Encoder  > 0)) Pwm+= Zero_Velocity_KP*(Bias-Last_bias)+Zero_Velocity_KI*Bias;
	        else   Pwm+= Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;
     	}
```

增量式 PI：

```text
Bias = Target - Encoder
Pwm += Kp * (Bias - Last_bias) + Ki * Bias
```

参数在 [`system.c` 第 32~33 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/system.c#L32-L33)：

```c
float Velocity_KP=1000,Velocity_KI=1000;
float Zero_Velocity_KP=800,Zero_Velocity_KI=800;
```

目标速度为 0、并且左右履带实际速度同号时，改用较小的零速 PI，让车停稳。

PI 输出会被限制在 `-15960~15960`。随后 `Limit_Pwm(15960)` 再限一次，见 [`balance.c` 第 266 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L266)。

本例里，左履带目标更低、右履带目标更高。闭环稳定后，左边 PWM 绝对值通常小于右边，车才会一边前进一边左转。

---

## 10. 第 6 站：Set_Pwm 把 PWM 写到定时器

履带档输出极性：

[`balance.c` 第 307 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L307)

```c
						 case Tank_Car:      Set_Pwm(MOTOR_A.Motor_Pwm, -MOTOR_B.Motor_Pwm, 0, 0, 0);   break;
```

注意右履带在这里取了负号。电机 C、D 和舵机都传 0。

`Set_Pwm()` 在 [`balance.c` 第 338~420 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L338-L420)。

`M1_REVERSE`、`M2_REVERSE` 当前都是 `0`，见 [`robot_select_init.h` 第 209~210 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/robot_select_init.h#L209-L210)。

板载驱动的写法在 [第 397~405 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c#L397-L405)：

```c
		if(motor_a<0)			PWMA1=16799,PWMA2=16799+motor_a;
		else 	                PWMA2=16799,PWMA1=16799-motor_a;

		if(motor_b<0)			PWMB1=16799,PWMB2=16799+motor_b;
		else 	                PWMB2=16799,PWMB1=16799-motor_b;
```

这些宏最终写到定时器比较寄存器，定义在 [`motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/motor.h)：

| 电机 | PWM 宏 | 定时器 |
|---|---|---|
| A 左履带 | `PWMA1` / `PWMA2` | `TIM10->CCR1` / `TIM11->CCR1` |
| B 右履带 | `PWMB1` / `PWMB2` | `TIM9->CCR1` / `TIM9->CCR2` |

定时器输出接到电机驱动，驱动再给左右履带电机供电。到这里，`/cmd_vel` 已经变成电机上的电压。

资料包操作说明书写的是：STM32 主控板连接直流无刷电机驱动板，左右电机各带编码器。控制板上仍能看到编码器电机接口。软件这一侧，STM32 负责的是 PWM 和编码器闭环；无刷驱动板内部怎样换相，不在这份 STM32 主线里。

---

## 11. 上行回传：电机转起来之后，速度怎样回到 ROS

下行主线到电机就结束了。回传用来确认车真的按目标在走。

`data_task` 以 20 Hz 运行：

[`usartx.c` 第 18~33 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c#L18-L33)

```c
			data_transition(); 
			USART1_SEND();
			USART3_SEND();
			CAN_SEND();
```

`data_transition()` 把当前三轴实际速度、IMU 和电压打包成 24 字节，帧头 `0x7B`、帧尾 `0x7D`。串口协议和 CAN 协议里的上传格式与此相同。

ROS 驱动收到后发布：

- `/odom`
- `/imu`
- `/PowerVoltage`

这些话题不参与“让电机转”，但导航要用它们。

---

## 12. 其他控制方式停在哪一站

它们不是本文主线，但都会在某一站并进同一条电机闭环。

| 控制方式 | 进入点 | 之后是否还走 Drive_Motor / PI / Set_Pwm |
|---|---|---|
| ROS 串口 3 | `USART3_IRQHandler` 写出 `Move_X/Z` | 是 |
| CAN `0x181` | [`can.c` 第 317~335 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/can.c#L317-L335) | 是 |
| 蓝牙 APP | `Get_RC()` 写出 `Move_X/Z` | 是 |
| PS2 手柄 | `PS2_control()` | 是 |

资料包操作说明书还讲了 2.4G 航模遥控：左摇杆前后，右摇杆左右。当前上传的 ROS 固件里，串口 2 初始化为 9600，给蓝牙 APP 用，没有把航模 SBUS 接进这条主线。若板上实际烧的是 `T800S_PRO_MC6`，遥控走 SBUS，但 ROS 串口 3 的 11 字节协议仍然相同。

---

## 13. 建议的阅读顺序

1. [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/ROS1/src/dlrobot_robot.cpp) 的 `Cmd_Vel_Callback()`  
   看 `0.30` 和 `0.50` 怎样变成 11 字节。
2. [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/usartx.c) 的 `USART3_IRQHandler()`  
   看 11 字节怎样变回 `Move_X=0.30`、`Move_Z=0.50`。
3. [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/BALANCE/balance.c) 的 `Drive_Motor()` 履带分支  
   看怎样得到左 `0.222`、右 `0.378`。
4. 同文件的 `Balance_task()`  
   看 10 ms 循环怎样测速、做 PI、调用 `Set_Pwm()`。
5. [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/encoder.c) 的 `Read_Encoder()`  
   再看 `Get_Velocity_Form_Encoder()`。
6. 同文件的 `Set_Pwm()`  
   再对照 [`motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/Tank_Tracked/STM32/HARDWARE/motor.h)，看左右履带 PWM 写到哪个定时器。

调试时可以同时盯这几个变量：

```text
Car_Mode, Move_X, Move_Z
MOTOR_A.Target, MOTOR_A.Encoder, MOTOR_A.Motor_Pwm
MOTOR_B.Target, MOTOR_B.Encoder, MOTOR_B.Motor_Pwm
```

本例里，正常时应看到：

```text
Car_Mode = 5
Move_X ≈ 0.30
Move_Z ≈ 0.50
MOTOR_A.Target ≈ 0.222
MOTOR_B.Target ≈ 0.378
随后 MOTOR_A/B.Encoder 逐渐靠近对应 Target
```

---

## 14. 一句话收束

这辆履带坦克的 ROS 主线是：上位机发布 `/cmd_vel`，底盘驱动把它打包成 11 字节串口帧，STM32 串口 3 还原成前进速度和角速度，再按左右履带间距拆成两条履带的目标速度。编码器测回实际速度，PI 算出 PWM，最后驱动左右电机。左转时左履带慢、右履带快。

整条主线就是：

**`/cmd_vel` → 串口 3 → `Move_X` 和 `Move_Z` → 左右履带目标速度 → PI → PWM → 电机。**
