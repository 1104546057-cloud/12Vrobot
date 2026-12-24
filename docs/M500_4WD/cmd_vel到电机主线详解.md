# 从 ROS `/cmd_vel` 到电机：主线数据怎么传

这份文档只讲一条主线：

**ROS 发出整车速度指令 → 串口送到 STM32 → STM32 拆成四个轮速 → PI 闭环算出 PWM → 驱动芯片带动电机。**

读完后，你应该能顺着源码把这条路走通，并且知道每一站数据长什么样、在哪个文件、哪个函数。

本文针对 **M500 四驱轮式车**。APP、PS2、CAN 不在这条主线上，文中只在必要时提一句。

源码仓库：

https://github.com/1104546057-cloud/12Vrobot

---

## 车型图片

下面这些图用来确认本文写的是 M500 四驱轮式车。请对照你手上的车：四个驱动轮，控制板是 STM32F407 12V 板，OLED 应显示 `4WD`。

图 1. M500 高配版四驱外观。出自《Hello Maker 2.4G 航模遥控器 M500 四驱轮式小车操作说明书》封面。右下是橡胶轮四驱，左上是麦克纳姆轮版本。本文按四驱轮式车来写。

![M500 四驱外观](images/01_m500_cover.png)

图 2. 橡胶轮四驱近景。四个橡胶轮分别由四个电机驱动。

![M500 橡胶轮四驱](images/02_m500_rubber.jpg)

图 3. STM32F407 12V 控制板。正面能看到电位器、ROS 串口、四个编码器接口；背面是 AT8236 和四个电机接口。

![M500 控制板](images/03_m500_board.png)

图 4. 四驱车电机编号。车头朝上时，左后是电机 A，左前是电机 B，右前是电机 C，右后是电机 D。出自《STM32F407 开发手册 V2.4》第 25 页。

![M500 四驱电机编号](images/04_m500_motor_map.png)

图 5. 四驱车 OLED 显示内容。这一页同时列出了差速、全向、麦轮和四驱，请看最下面的四驱一栏，第一行应出现 `4WD`。出自开发手册第 16 页。

![M500 四驱 OLED](images/05_m500_oled.png)

---

## 0. 先看整条路

```mermaid
flowchart TD
    A["键盘 / 导航节点<br/>发布 /cmd_vel"] --> B["底盘驱动节点<br/>Cmd_Vel_Callback"]
    B --> C["11 字节串口帧<br/>115200"]
    C --> D["STM32 串口3 接收中断<br/>USART3_IRQHandler"]
    D --> E["全局变量<br/>Move_X Move_Y Move_Z"]
    E --> F["Balance_task 每 10ms<br/>Drive_Motor"]
    F --> G["四个轮子目标速度<br/>MOTOR_A~D.Target"]
    H["四个编码器<br/>Read_Encoder"] --> I["实际轮速<br/>MOTOR_A~D.Encoder"]
    G --> J["增量式 PI<br/>Incremental_PI_A~D"]
    I --> J
    J --> K["MOTOR_A~D.Motor_Pwm"]
    K --> L["Set_Pwm 写定时器"]
    L --> M["AT8236 驱动四个电机"]
```

这条路可以分成两大段：

1. **下行控制**：`/cmd_vel` 一路传到电机。这是本文主线。
2. **上行回传**：电机转起来后，编码器把实际速度报回 ROS。它不负责让电机转，但能证明主线是闭环的。

最重要的分工是：

- ROS **不知道** 四个轮子，也 **不知道** PWM。
- STM32 **才负责** 分轮速、测速度、算 PWM、输出到驱动芯片。

---

## 1. 源码根目录

后文路径都按 GitHub 仓库写。点开链接即可看到对应文件。

仓库首页：

https://github.com/1104546057-cloud/12Vrobot

### 1.1 下位机 STM32 源码

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/M500_4WD/STM32

后文把这个目录简写成 `STM32/`。

### 1.2 ROS1 底盘驱动

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/M500_4WD/ROS1

后文简写成 `ROS1/`。

### 1.3 ROS2 底盘驱动

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/M500_4WD/ROS2

后文简写成 `ROS2/`。

ROS1 和 ROS2 发给 STM32 的串口协议相同。下面以 ROS1 为主，ROS2 只标出对应文件。

### 1.4 键盘遥控

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/M500_4WD/keyboard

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
| 4 | `Drive_Motor()` | 四个轮子 `Target` | 左 `0.139`，右 `0.461` |
| 5 | 编码器 + PI | 四个 `Motor_Pwm` | 带符号整数，约 `-15960~15960` |
| 6 | `Set_Pwm()` + AT8236 | 定时器 PWM / 电机电压 | 左慢右快，车向左前方走 |

后面每一章都按这张表往下走。

---

## 3. 主线开始前，下位机必须先具备的条件

这些条件不满足时，后面即使 `/cmd_vel` 发对了，电机也不会转。

### 3.1 程序入口

文件：[`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c)

```c
int main(void)
{ 
    systemInit();
	xTaskCreate(... start_task ...);
	vTaskStartScheduler();
}
```

对应位置：[`main.c` 第 16~27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c#L16-L27)

`main()` 先做硬件初始化，再启动 FreeRTOS。真正控制电机的任务在 `start_task()` 里创建：

文件：[`STM32/USER/main.c` 第 36 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c#L36)

```c
   	xTaskCreate(Balance_task,  "Balance_task",  ...);
	xTaskCreate(MPU6050_task,  "MPU6050_task",  ...);
    xTaskCreate(show_task,     "show_task",     ...);
    xTaskCreate(led_task,      "led_task",      ...);
    xTaskCreate(pstwo_task,    "PSTWO_task",    ...);
    xTaskCreate(data_task,     "DATA_task",     ...);
```

对应位置：[`main.c` 第 36~41 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c#L36-L41)

和主线直接相关的是：

| 任务 / 中断 | 文件 | 作用 |
|---|---|---|
| `Balance_task` | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | 每 10 ms 做一次电机控制 |
| `USART3_IRQHandler` | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | 接收 ROS 下发的速度帧 |
| `data_task` | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | 每 50 ms 把实际速度回传 ROS |
| `MPU6050_task` | [`STM32/HARDWARE/MPU6050/MPU6050.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/MPU6050/MPU6050.c) | 开机 10 秒内锁住电机 |

### 3.2 串口 3 必须先初始化

文件：[`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c) 的 `systemInit()`

```c
	//串口3初始化，通信波特率115200，串口3为默认用于与ROS端通信的串口
	uart3_init(115200);
```

对应位置：[`system.c` 第 148~149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L148-L149)

`uart3_init()` 本身在：

文件：[`STM32/HARDWARE/usartx.c` 第 343~385 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L343-L385)

关键信息：

- 引脚：`PD8`、`PD9`
- 波特率：115200
- 打开接收中断：`USART_IT_RXNE`

也就是说，ROS 的串口线要接到控制板的 **串口 3**，不是蓝牙用的串口 2。

### 3.3 电位器必须选到四驱

文件：[`STM32/BALANCE/system.c` 第 172 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L172) 调用 `Robot_Select()`。

文件：[`STM32/BALANCE/robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c)

```c
	Divisor_Mode=2048/CAR_NUMBER+5;
	Car_Mode=(int) ((Get_adc_Average(Potentiometer,10))/Divisor_Mode);
  if(Car_Mode>5)Car_Mode=5;
```

对应位置：[`robot_select_init.c` 第 18~20 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c#L18-L20)

`Car_Mode == 4` 才是四驱，OLED 应显示 `4WD`。

M500 四驱参数在：

文件：[`STM32/BALANCE/robot_select_init.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h)

| 参数 | 位置 | 数值 |
|---|---|---|
| 车型开关 `M500_4WD` | [第 59 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L59) | `1` |
| 轮距 | [第 96 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L96) | `0.306 m` |
| 轴距 | [第 177 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L177) | `0.338 m` |
| 轮径 | [第 278 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L278) | `0.13 m` |
| 减速比 / 编码器线数 | [`robot_select_init.c` 第 64 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c#L64) | `50` / `11` |

装参函数：[`STM32/BALANCE/robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c) 的 `Robot_Init()`，[第 113~149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c#L113-L149)。它会算出：

```text
Encoder_precision = 4 × 11 × 50 = 2200
Wheel_perimeter   = 0.13 × π
```

后面编码器换算轮速要用这两个量。

### 3.4 编码器和 PWM 必须先初始化

文件：[`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c)

- 编码器初始化：[第 176~185 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L176-L185)，`Encoder_Init_TIM2/3/4/5()`
- PWM 初始化：[第 200~210 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L200-L210)，`TIM1/TIM9/TIM10/TIM11_PWM_Init(16799, 0)`

编码器初始化函数在 [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c)。  
PWM 初始化函数在 [`STM32/HARDWARE/motor.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c)。  
PWM 引脚宏在 [`STM32/HARDWARE/motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.h)。

### 3.5 开机 10 秒内电机被锁住

文件：[`STM32/HARDWARE/MPU6050/MPU6050.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/MPU6050/MPU6050.c)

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

对应位置：[`MPU6050.c` 第 476~485 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/MPU6050/MPU6050.c#L476-L485)

`CONTROL_DELAY` 定义在 [`STM32/BALANCE/system.h` 第 110 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.h#L110)，值为 `1000`。IMU 任务 100 Hz，所以大约 10 秒。

这 10 秒里，串口 3 中断也会直接丢弃数据：

文件：[`STM32/HARDWARE/usartx.c` 第 656~659 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L656-L659)

```c
		if(Time_count<CONTROL_DELAY)
			//开机10秒前不处理数据
		  return 0;	
```

同时，运动任务里还有总闸 `Turn_Off()`：

文件：[`STM32/BALANCE/balance.c` 第 471~485 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L471-L485)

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

四驱车真正有用的字段只有两个：

| 字段 | 含义 | 单位 |
|---|---|---|
| `linear.x` | 前进速度 | m/s |
| `angular.z` | 转弯角速度 | rad/s |

`linear.y` 是横移速度。四驱车不能横移，后面 STM32 会忽略它。

### 4.1 键盘节点在哪

ROS1 键盘包：

[`keyboard/ros1/scripts/turtlebot_teleop_key.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros1/scripts/turtlebot_teleop_key.py)

ROS2 键盘包：

[`keyboard/ros2/dlrobot_keyboard.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros2/dlrobot_keyboard.py)

ROS2 里创建发布者的位置：

[`dlrobot_keyboard.py` 第 131 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros2/dlrobot_keyboard.py#L131)

```python
    pub = node.create_publisher(Twist, 'cmd_vel', qos)
```

ROS1 启动方式见说明书：先开底盘驱动，再开：

```text
roslaunch dlrobot_robot_rc keyboard_teleop.launch
```

对应文件：

[`keyboard/ros1/launch/keyboard_teleop.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros1/launch/keyboard_teleop.launch)

这一站结束时，数据还是 ROS 话题里的浮点速度。

---

## 5. 第 2 站：底盘驱动把 `/cmd_vel` 打成 11 字节

### 5.1 节点怎样启动

ROS1 启动文件：

[`ROS1/launch/base_serial.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/launch/base_serial.launch)

```xml
  <node pkg="dlrobot_robot" type="dlrobot_robot_node" name="dlrobot_robot" output="screen" respawn="false">
    <param name="usart_port_name"    type="string" value="/dev/ttyACM0"/>  
    <param name="serial_baud_rate"   type="int"    value="115200"/>
```

对应位置：[`base_serial.launch` 第 3~6 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/launch/base_serial.launch#L3-L6)

ROS1 程序入口：

文件：[`ROS1/src/dlrobot_robot.cpp` 第 11~17 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L11-L17)

```cpp
int main(int argc, char** argv)
{
  ros::init(argc, argv, "dlrobot_robot");
  turn_on_robot Robot_Control;
  Robot_Control.Control();
```

构造函数里订阅 `cmd_vel`，并打开串口：

文件：[`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp)

- 订阅话题：[第 488 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L488)
- 打开串口：[第 495~499 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L495-L499)
- 默认串口名：[第 476 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L476)，`/dev/dlrobot_controller`
- 默认波特率：[第 477 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L477)，`115200`

串口别名规则在：

[`ROS1/scripts/dlrobot_udev.sh`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/scripts/dlrobot_udev.sh)

它把 USB 串口映射成 `/dev/dlrobot_controller`。launch 文件当前写的是 `/dev/ttyACM0`，现场以实际能打开的设备名为准。

ROS2 对应位置：

| 动作 | 文件 | 行号 |
|---|---|---|
| 订阅 `cmd_vel` | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | [438~439](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L438-L439) |
| 默认串口 | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | [409](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L409) |
| 默认波特率 | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | [408](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L408) |
| 回调函数 | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | [52 起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L52) |

### 5.2 回调函数做了什么

文件：[`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp)  
函数：`turn_on_robot::Cmd_Vel_Callback()`  
行号：[第 47~86 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L47-L86)

它按固定顺序填 11 个字节：

```cpp
  Send_Data.tx[0]=FRAME_HEADER; //帧头0X7B
  Send_Data.tx[1] = 0;
  Send_Data.tx[2] = 0;
  transition = twist_aux.linear.x*1000;
  Send_Data.tx[4] = transition;     //低8位
  Send_Data.tx[3] = transition>>8;  //高8位
  transition = twist_aux.linear.y*1000;
  Send_Data.tx[6] = transition;
  Send_Data.tx[5] = transition>>8;
  transition = twist_aux.angular.z*1000;
  Send_Data.tx[8] = transition;
  Send_Data.tx[7] = transition>>8;
  Send_Data.tx[9]=Check_Sum(9,SEND_DATA_CHECK);
  Send_Data.tx[10]=FRAME_TAIL; //帧尾0X7D
  ...
    Stm32_Serial.write(Send_Data.tx,sizeof (Send_Data.tx));
```

对应位置：[`dlrobot_robot.cpp` 第 51~80 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L51-L80)

协议常量在：

文件：[`ROS1/include/dlrobot_robot.h` 第 32~35 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/include/dlrobot_robot.h#L32-L35)

```cpp
#define FRAME_HEADER      0X7B
#define FRAME_TAIL        0X7D
#define RECEIVE_DATA_SIZE 24
#define SEND_DATA_SIZE    11
```

校验函数：[`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) 的 `Check_Sum()`，[第 177 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L177)。发送时对前 9 字节做异或。

### 5.3 这条示例命令打包后的样子

```text
linear.x  = 0.30  ->  300  ->  0x01 0x2C
linear.y  = 0.00  ->    0  ->  0x00 0x00
angular.z = 0.50  ->  500  ->  0x01 0xF4
```

完整 11 字节：

| 下标 | 内容 | 示例值 |
|---|---|---|
| `tx[0]` | 帧头 | `0x7B` |
| `tx[1]` | 预留 | `0x00` |
| `tx[2]` | 预留 | `0x00` |
| `tx[3]` | `Vx` 高字节 | `0x01` |
| `tx[4]` | `Vx` 低字节 | `0x2C` |
| `tx[5]` | `Vy` 高字节 | `0x00` |
| `tx[6]` | `Vy` 低字节 | `0x00` |
| `tx[7]` | `Vz` 高字节 | `0x01` |
| `tx[8]` | `Vz` 低字节 | `0xF4` |
| `tx[9]` | BCC 校验 | 前 9 字节异或 |
| `tx[10]` | 帧尾 | `0x7D` |

为什么要乘 1000：串口一次只能发整数。先把 `0.30 m/s` 变成 `300 mm/s`，STM32 收到后再除回 `0.30`。

这一站结束时，数据已经离开 ROS，变成串口线上的 11 个字节。ROS 到这里就完成了下行任务。

节点退出时，析构函数还会再发一帧全 0 速度，让车停下：

文件：[`ROS1/src/dlrobot_robot.cpp` 第 516~545 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L516-L545)

---

## 6. 第 3 站：STM32 串口中断收下这 11 字节

### 6.1 中断函数在哪

文件：[`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c)  
函数：`USART3_IRQHandler()`  
行号：[第 648~709 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L648-L709)

每收到 1 个字节，硬件就进一次这个函数。它做的事情可以概括成：

```mermaid
flowchart TD
    A[收到 1 字节] --> B{开机是否已满 10 秒}
    B -->|否| C[丢弃]
    B -->|是| D[写入 Receive_Data.buffer]
    D --> E{是否收满 11 字节}
    E -->|否| A
    E -->|是| F{帧尾是否 0x7D}
    F -->|否| G[丢弃本帧]
    F -->|是| H{BCC 校验是否通过}
    H -->|否| G
    H -->|是| I[清掉 APP/PS2/CAN 标志]
    I --> J[还原 Move_X Move_Y Move_Z]
    J --> K[RosCmdUpdate++]
```

关键代码：

```c
		if (Count == 11)
		{   
				Count=0;
				if(Receive_Data.buffer[10] == FRAME_TAIL)
				{
					if(Receive_Data.buffer[9] ==Check_Sum(9,0))	 
				  {	
						PS2_ON_Flag=0;
						APP_ON_Flag=0;
						CAN_ON_Flag=0;
						Usart1_ON_Flag=0;
						Usart5_ON_Flag=0;
						RosCmdUpdate++;
						Move_X=XYZ_Target_Speed_transition(Receive_Data.buffer[3],Receive_Data.buffer[4]);
						Move_Y=XYZ_Target_Speed_transition(Receive_Data.buffer[5],Receive_Data.buffer[6]);
						Vz    =XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
						...
							Move_Z=XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
```

对应位置：[`usartx.c` 第 672~703 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L672-L703)

STM32 侧协议常量在：

文件：[`STM32/HARDWARE/usartx.h` 第 15~19 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.h#L15-L19)

```c
#define FRAME_HEADER 0X7B
#define FRAME_TAIL 0X7D
#define SEND_DATA_SIZE 24
#define RECEIVE_DATA_SIZE 11
```

校验函数：[`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) 的 `Check_Sum()`，[第 1007~1027 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L1007-L1027)。接收时 `Mode=0`，对 `Receive_Data.buffer` 前 9 字节异或。

### 6.2 高低字节怎样还原成速度

文件：[`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c)  
函数：`XYZ_Target_Speed_transition()`  
行号：[第 817~828 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L817-L828)

```c
float XYZ_Target_Speed_transition(u8 High,u8 Low)
{
	short transition; 
	transition=((High<<8)+Low); 
	return 
		transition/1000+(transition%1000)*0.001; // mm/s -> m/s
}
```

对应位置：[`usartx.c` 第 817~827 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L817-L827)

示例：

```text
High=0x01, Low=0x2C  ->  300  ->  0.30
High=0x01, Low=0xF4  ->  500  ->  0.50
```

还原后，全局变量变成：

```text
Move_X = 0.30
Move_Y = 0.00
Move_Z = 0.50
```

这三个变量定义在：

文件：[`STM32/BALANCE/system.c` 第 27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L27)

```c
float Move_X, Move_Y, Move_Z;   
int RosCmdUpdate;
```

声明在：[`STM32/BALANCE/system.h` 第 80 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.h#L80)。

### 6.3 这一站最容易误解的两点

1. **中断不驱动电机。** 它只把最新目标速度写进 `Move_X/Y/Z`。
2. **ROS 帧一到，控制权就被抢走。** `APP_ON_Flag`、`PS2_ON_Flag`、`CAN_ON_Flag` 都会被清 0。后面 `Balance_task` 就会走 ROS 这条默认分支。

这一站结束时，数据已经从“串口字节”变成了“STM32 内存里的车体目标速度”。

---

## 7. 第 4 站：10 ms 控制循环把整车速度拆成四个轮速

### 7.1 控制循环在哪

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)  
函数：`Balance_task()`  
行号：[第 187~329 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L187-L329)

它是 FreeRTOS 任务，固定 100 Hz：

```c
			//此任务以100Hz的频率运行（10ms控制一次）
			vTaskDelayUntil(&lastWakeTime, F2T(RATE_100_HZ)); 
```

对应位置：[`balance.c` 第 193~195 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L193-L195)

ROS 模式下，APP 和 PS2 标志都是 0，所以走这一句：

```c
				if (APP_ON_Flag)           Get_RC();
				else if (PS2_ON_Flag)      PS2_control();
				else                      Drive_Motor(Move_X, Move_Y, Move_Z);
```

对应位置：[`balance.c` 第 225~230 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L225-L230)

也就是说：

- 串口中断负责“更新最新命令”
- `Balance_task` 负责“按最新命令去控电机”

两者是异步的。ROS 可以 20 Hz 发一次，STM32 仍然每 10 ms 用当前最新的 `Move_X/Z` 控制一次。

### 7.2 超时停车也在这个循环里

文件：[`STM32/BALANCE/balance.c` 第 196~205 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L196-L205)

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

100 Hz 下，200 次大约是 2 秒。如果这 2 秒里串口中断一次都没把 `RosCmdUpdate` 加过，目标速度会被清零。上位机卡住或串口断开时，车会自己停。

### 7.3 四驱逆解函数

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)  
函数：`Drive_Motor()`  
行号：[第 27~178 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L27-L178)  
四驱分支：[第 149~161 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L149-L161)

```c
		else if(Car_Mode==FourWheel_Car) 
		{	
			MOTOR_A.Target  = Vx - Vz * (Wheel_spacing +  Axle_spacing) / 2.0f;
			MOTOR_B.Target  = Vx - Vz * (Wheel_spacing +  Axle_spacing) / 2.0f;
			MOTOR_C.Target  = Vx + Vz * (Wheel_spacing +  Axle_spacing) / 2.0f;
			MOTOR_D.Target  = Vx + Vz * (Wheel_spacing +  Axle_spacing) / 2.0f;
					
			MOTOR_A.Target=target_limit_float( MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float( MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=target_limit_float( MOTOR_C.Target,-amplitude,amplitude); 
			MOTOR_D.Target=target_limit_float( MOTOR_D.Target,-amplitude,amplitude); 	
		}
```

`amplitude=3.5`，定义在 `Drive_Motor()` [第 29 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L29)。单个轮子目标速度不超过 3.5 m/s。

四个电机结构体定义在：

文件：[`STM32/BALANCE/system.h` 第 54~61 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.h#L54-L61)

```c
typedef struct  
{
	float Encoder;     //编码器测到的实际速度
	float Motor_Pwm;   //电机 PWM
	float Target;      //电机目标速度
```

实例在：[`STM32/BALANCE/system.c` 第 44 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L44)

```c
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;  
```

### 7.4 四个轮子怎么对应

配置说明规定：四电机车从左下角顺时针为 `M1 M2 M3 M4`。

```text
            车头
     M2 ●            ● M3
        |            |
        |            |
     M1 ●            ● M4
            车尾
```

| 屏幕 | 变量 | 位置 | 本例目标速度 |
|---|---|---|---|
| M1 | `MOTOR_A` | 左后 | `0.139 m/s` |
| M2 | `MOTOR_B` | 左前 | `0.139 m/s` |
| M3 | `MOTOR_C` | 右前 | `0.461 m/s` |
| M4 | `MOTOR_D` | 右后 | `0.461 m/s` |

计算过程：

```text
半宽 L = (0.306 + 0.338) / 2 = 0.322 m
左轮 = 0.30 - 0.50 × 0.322 = 0.139 m/s
右轮 = 0.30 + 0.50 × 0.322 = 0.461 m/s
```

到这里，数据已经从“整车要怎么走”变成了“每个轮子要转多快”。  
注意：此时还只是目标，电机还没被通知。

---

## 8. 第 5 站：编码器测实际轮速，PI 算出 PWM

同一轮 `Balance_task` 里，先测速，再算目标，再做 PI。顺序是：

1. [第 220 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L220)：`Get_Velocity_Form_Encoder()`
2. [第 230 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L230)：`Drive_Motor()`
3. [第 246~249 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L246-L249)：四个 `Incremental_PI_*()`

### 8.1 读编码器脉冲

文件：[`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c)  
函数：`Read_Encoder()`  
行号：[第 196~208 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L196-L208)

```c
int Read_Encoder(u8 TIMX)
{
 int Encoder_TIM;    
 switch(TIMX)
 {
	case 2:  Encoder_TIM= (short)TIM2 -> CNT;   TIM2 -> CNT=0;  break;
	case 3:  Encoder_TIM= (short)TIM3 -> CNT;   TIM3 -> CNT=0;  break;
	case 4:  Encoder_TIM= (short)TIM4 -> CNT;   TIM4 -> CNT=0;  break;	
	case 5:  Encoder_TIM= (short)TIM5 -> CNT;   TIM5 -> CNT=0;  break;	
	default: Encoder_TIM=0;
 }
	return Encoder_TIM;
}
```

对应位置：[`encoder.c` 第 196~207 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L196-L207)

读完立刻清零，所以返回值就是 **这 10 ms 内新产生的脉冲数**。正负号表示转向。

硬件对应关系：

| 电机 | 编码器定时器 | 引脚 | 初始化函数位置 |
|---|---|---|---|
| M1 / A | TIM2 | PA15 / PB3 | [`encoder.c` 第 11 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L11) |
| M2 / B | TIM3 | PB4 / PB5 | [`encoder.c` 第 64 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L64) |
| M3 / C | TIM4 | PB6 / PB7 | [`encoder.c` 第 108 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L108) |
| M4 / D | TIM5 | PA0 / PA1 | [`encoder.c` 第 151 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L151) |

### 8.2 脉冲换算成轮速

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)  
函数：`Get_Velocity_Form_Encoder()`  
行号：[第 857~898 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L857-L898)

```c
		OriginalEncoder.A=Read_Encoder(2);	
		OriginalEncoder.B=Read_Encoder(3);	
		OriginalEncoder.C=Read_Encoder(4);	
		OriginalEncoder.D=Read_Encoder(5);
        ...
		    case FourWheel_Car: Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr= OriginalEncoder.B; Encoder_C_pr= -OriginalEncoder.C;  Encoder_D_pr= -OriginalEncoder.D;   break;
        ...
		MOTOR_A.Encoder= Encoder_A_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;  
		MOTOR_B.Encoder= Encoder_B_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;  
		MOTOR_C.Encoder= Encoder_C_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision; 
		MOTOR_D.Encoder= Encoder_D_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision; 
```

对应位置：[`balance.c` 第 862~897 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L862-L897)

公式：

```text
实际轮速 = 本周期脉冲数 × 100 × 轮周长 / 2200
```

方向修正宏在 [`STM32/BALANCE/robot_select_init.h` 第 214~217 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L214-L217)，当前四路 `HALL*_REVERSE` 都是 1。

换算后：

```text
MOTOR_A.Encoder  = 左后轮实际速度
MOTOR_B.Encoder  = 左前轮实际速度
MOTOR_C.Encoder  = 右前轮实际速度
MOTOR_D.Encoder  = 右后轮实际速度
```

### 8.3 PI 闭环

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)

| 函数 | 行号 |
|---|---|
| `Incremental_PI_A` | [524~550](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L524-L550) |
| `Incremental_PI_B` | [551~575](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L551-L575) |
| `Incremental_PI_C` | [576~600](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L576-L600) |
| `Incremental_PI_D` | [601~625](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L601-L625) |

调用位置：`Balance_task()` [第 246~249 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L246-L249)

```c
					 MOTOR_A.Motor_Pwm=Incremental_PI_A(MOTOR_A.Encoder, MOTOR_A.Target);
					 MOTOR_B.Motor_Pwm=Incremental_PI_B(MOTOR_B.Encoder, MOTOR_B.Target);
					 MOTOR_C.Motor_Pwm=Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
					 MOTOR_D.Motor_Pwm=Incremental_PI_D(MOTOR_D.Encoder, MOTOR_D.Target);
```

以电机 A 为例：

```c
int Incremental_PI_A (float Encoder,float Target)
{ 	
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;
      ...
            if(Target == 0 && (MOTOR_A.Encoder * MOTOR_D.Encoder  > 0)) Pwm+= Zero_Velocity_KP*(Bias-Last_bias)+Zero_Velocity_KI*Bias;
	        else   Pwm+= Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;
      ...
	 if(Pwm>15960)Pwm=15960;
	 if(Pwm<-15960)Pwm=-15960;
```

对应位置：[`balance.c` 第 524~542 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L524-L542)

PI 参数在 [`STM32/BALANCE/system.c` 第 32~33 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L32-L33)：

```c
float Velocity_KP=1000,Velocity_KI=1000;
float Zero_Velocity_KP=800,Zero_Velocity_KI=800;
```

用本例理解：

```text
左后轮 Target  = 0.139
左后轮 Encoder = 0.100   # 假设当前还没跟上
误差 Bias      = 0.039
```

PI 不会直接说“PWM 应该等于多少”，而是在当前 PWM 上继续修正。轮子慢了就加大，快了就减小。每秒修正 100 次，实际轮速就会贴近目标轮速。

随后还有两步收尾：

- 停车抖动处理：`Balance_task()` [第 258~265 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L258-L265)
- PWM 限幅：`Limit_Pwm(15960)`，函数在 [第 430~436 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L430-L436)，调用在 [第 266 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L266)

这一站结束时，数据已经从“轮速 m/s”变成了“带符号 PWM 整数”：

```text
MOTOR_A.Motor_Pwm
MOTOR_B.Motor_Pwm
MOTOR_C.Motor_Pwm
MOTOR_D.Motor_Pwm
```

---

## 9. 第 6 站：PWM 写到驱动芯片，电机转动

### 9.1 按车型决定输出极性

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)  
位置：`Balance_task()` [第 299~308 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L299-L308)

四驱走这一句：

```c
					     case FourWheel_Car: Set_Pwm(MOTOR_A.Motor_Pwm, MOTOR_B.Motor_Pwm,  -MOTOR_C.Motor_Pwm, -MOTOR_D.Motor_Pwm, 0    );   break; //四驱车
```

对应位置：[`balance.c` 第 306 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L306)

右侧 `M3/M4` 先取反，因为右侧电机安装方向和左侧相反。

### 9.2 `Set_Pwm()` 真正写硬件

文件：[`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c)  
函数：`Set_Pwm()`  
行号：[第 338~420 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L338-L420)

它先处理急停和方向宏：

```c
	if(force_stop || hall_stop ) motor_a=motor_b=motor_c= motor_d =0;
    #if M1_REVERSE
    motor_a = -motor_a;
    #endif
    ...
    #if M4_REVERSE
    motor_d = -motor_d;
    #endif
```

对应位置：[`balance.c` 第 342~354 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L342-L354)

方向宏在 [`STM32/BALANCE/robot_select_init.h` 第 209~212 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L209-L212)：

```c
#define   M1_REVERSE    0
#define   M2_REVERSE    0
#define   M3_REVERSE    1
#define   M4_REVERSE    1
```

当前使用板载驱动，所以走默认分支，[第 398~415 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L398-L415)：

```c
		if(motor_a<0)			PWMA1=16799,PWMA2=16799+motor_a;
		else 	                PWMA2=16799,PWMA1=16799-motor_a;
		...
		if(motor_d<0)			PWMD1=16799,PWMD2=16799+motor_d;
		else 	                PWMD2=16799,PWMD1=16799-motor_d;		
```

`PWMA1`、`PWMA2` 这些宏在 [`STM32/HARDWARE/motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.h)：

| 电机 | 宏 | 实际寄存器 | 引脚 |
|---|---|---|---|
| M1 | `PWMA1` / `PWMA2` | `TIM10->CCR1` / `TIM11->CCR1` | PB8 / PB9 |
| M2 | `PWMB1` / `PWMB2` | `TIM9->CCR1` / `TIM9->CCR2` | PE5 / PE6 |
| M3 | `PWMC1` / `PWMC2` | `TIM1->CCR2` / `TIM1->CCR1` | PE11 / PE9 |
| M4 | `PWMD1` / `PWMD2` | `TIM1->CCR4` / `TIM1->CCR3` | PE14 / PE13 |

每个电机有两路 PWM。正转时一路保持满值 16799，另一路写成 `16799 - PWM`；反转时对调。两路差值越大，电机电压越高，转得越快。

PWM 定时器初始化在 [`STM32/HARDWARE/motor.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c)：

- `TIM1_PWM_Init`：[第 23 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c#L23)，负责 M3/M4
- `TIM9_PWM_Init`：[第 96 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c#L96)，负责 M2
- `TIM10_PWM_Init`：[第 137 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c#L137)，负责 M1 一路
- `TIM11_PWM_Init`：[第 176 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c#L176)，负责 M1 另一路

定时器输出的 PWM 进入板载 **AT8236**，AT8236 再给四个电机供电。到这里，主线从 `/cmd_vel` 走到了电机。

### 9.3 输出前还会被保护逻辑拦住

这些保护都在 `Balance_task()` 里，属于主线上的闸门：

| 保护 | 位置 | 效果 |
|---|---|---|
| `Turn_Off()` | [第 239 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L239) 调用，函数在 [第 471 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L471) | 电压低、使能开关 OFF、开机 10 秒内，直接 `Set_Pwm(0,0,0,0,0)` |
| 堵转保护 | [第 283~294 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L283-L294) | PWM 打满但转向不对，持续约 1 秒后 `hall_stop=1` |
| `Set_Pwm()` 内急停 | [第 342 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L342) | `force_stop` 或 `hall_stop` 时四个电机 PWM 清零 |

---

## 10. 把 6 站串成一次完整执行

还是用这条命令：

```text
linear.x=0.30, angular.z=0.50
```

实际发生的事情是：

```mermaid
sequenceDiagram
    participant Pub as 发布者
    participant ROS as 底盘驱动
    participant UART as 串口3
    participant IRQ as USART3中断
    participant Task as Balance_task
    participant Enc as 编码器
    participant Mot as 电机

    Pub->>ROS: /cmd_vel 0.30 / 0.50
    ROS->>UART: 11字节帧 300 / 500
    UART->>IRQ: 逐字节接收
    IRQ->>IRQ: 校验通过，写入 Move_X=0.30 Move_Z=0.50
    Task->>Enc: 每10ms读取实际轮速
    Task->>Task: Drive_Motor 得到左0.139 右0.461
    Task->>Task: PI 根据目标与实际算出 PWM
    Task->>Mot: Set_Pwm 输出到 AT8236
    Mot-->>Enc: 轮子转动产生新脉冲
```

时间关系上要记住：

- `/cmd_vel` 什么时候来，ROS 回调就什么时候发串口。
- STM32 中断什么时候收齐一帧，就什么时候更新 `Move_X/Z`。
- 电机不是在中断里转的，而是在随后到来的 10 ms 控制周期里转的。

---

## 11. 上行回传：主线的另一半，但不是控电机的那条路

电机转起来后，ROS 还要知道车实际走得怎样。这条路方向相反：

```mermaid
flowchart LR
    A[四个轮子实际速度] --> B[data_transition 正运动学]
    B --> C[24字节状态帧]
    C --> D[USART3_SEND]
    D --> E[ROS Get_Sensor_Data_New]
    E --> F[发布 /odom]
```

### 11.1 STM32 打包实际速度

任务：`data_task()`  
文件：[`STM32/HARDWARE/usartx.c` 第 18~39 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L18-L39)  
频率：20 Hz

打包函数：`data_transition()`，[第 49 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L49)。  
四驱正运动学：[第 83~86 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L83-L86)

```c
		case FourWheel_Car:
        Send_Data.Sensor_Str.X_speed = ((MOTOR_A.Encoder+MOTOR_B.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/4)*1000; 
	    Send_Data.Sensor_Str.Y_speed = 0;
	    Send_Data.Sensor_Str.Z_speed = ((-MOTOR_B.Encoder-MOTOR_A.Encoder+MOTOR_C.Encoder+MOTOR_D.Encoder)/2/(Axle_spacing+Wheel_spacing))*1000;
```

发送函数：`USART3_SEND()`，[第 179~186 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L179-L186)，一次发 24 字节。

### 11.2 ROS 收回实际速度

文件：[`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp)

- 主循环 `Control()`：[第 425 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L425)
- 读串口并校验：`Get_Sensor_Data_New()`，[第 327 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L327)
- 还原速度：[第 370~375 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L370-L375)
- 发布 `/odom`：`Publish_Odom()`，[第 121 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L121)

回传帧里，车体实际速度在第 2~7 字节，同样是放大 1000 倍后的整数。

这条回传路能用来判断主线是否真的跑通：`/cmd_vel` 发出去以后，`/odom` 里的实际速度应逐渐跟上。

---

## 12. 按文件查找：主线源码地图

### 12.1 ROS 侧

| 要看什么 | 文件 | 函数 / 位置 |
|---|---|---|
| ROS1 节点入口 | [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) | `main()` [第 11 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L11) |
| 订阅 `/cmd_vel` | [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) | 构造函数 [第 488 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L488) |
| 打开串口 | [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) | [第 495~499 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L495-L499) |
| 速度回调、打包下发 | [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) | `Cmd_Vel_Callback()` [第 47 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L47) |
| 帧头帧尾常量 | [`ROS1/include/dlrobot_robot.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/include/dlrobot_robot.h) | [第 32~35 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/include/dlrobot_robot.h#L32-L35) |
| 校验函数 | [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) | `Check_Sum()` [第 177 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp#L177) |
| 启动串口参数 | [`ROS1/launch/base_serial.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/launch/base_serial.launch) | [第 4~6 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/launch/base_serial.launch#L4-L6) |
| 串口 udev 别名 | [`ROS1/scripts/dlrobot_udev.sh`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/scripts/dlrobot_udev.sh) | 全文 |
| ROS2 速度回调 | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | `Cmd_Vel_Callback()` [第 52 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L52) |
| ROS2 订阅与串口 | [`ROS2/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp) | [第 408~449 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS2/src/dlrobot_robot.cpp#L408-L449) |
| ROS1 键盘遥控 | [`keyboard/ros1/`](https://github.com/1104546057-cloud/12Vrobot/tree/main/M500_4WD/keyboard/ros1) | [`keyboard_teleop.launch`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros1/launch/keyboard_teleop.launch) |
| ROS2 键盘遥控 | [`keyboard/ros2/dlrobot_keyboard.py`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros2/dlrobot_keyboard.py) | [第 131 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/keyboard/ros2/dlrobot_keyboard.py#L131) 发布 `cmd_vel` |

### 12.2 STM32 侧

| 要看什么 | 文件 | 函数 / 位置 |
|---|---|---|
| 程序入口 | [`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c) | `main()` [第 16 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c#L16) |
| 创建控制任务 | [`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c) | `start_task()` [第 36 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/USER/main.c#L36) |
| 初始化串口 3 | [`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c) | `systemInit()` [第 149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L149) |
| 串口 3 底层初始化 | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | `uart3_init()` [第 343 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L343) |
| 选择四驱车型 | [`STM32/BALANCE/robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c) | `Robot_Select()` [第 14 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.c#L14) |
| M500 参数和方向宏 | [`STM32/BALANCE/robot_select_init.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h) | [第 59](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L59)、[96](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L96)、[177](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L177)、[209](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L209)、[278](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/robot_select_init.h#L278) 行 |
| 接收 ROS 帧 | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | `USART3_IRQHandler()` [第 648 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L648) |
| 字节还原速度 | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | `XYZ_Target_Speed_transition()` [第 817 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c#L817) |
| 车体目标速度变量 | [`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c) | `Move_X/Y/Z` [第 27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L27) |
| 10 ms 控制主循环 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Balance_task()` [第 187 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L187) |
| ROS 超时停车 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | [第 196~205 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L196-L205) |
| 四驱轮速分配 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Drive_Motor()` [第 149 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L149) |
| 读编码器脉冲 | [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c) | `Read_Encoder()` [第 196 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c#L196) |
| 脉冲换算轮速 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Get_Velocity_Form_Encoder()` [第 857 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L857) |
| PI 闭环 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Incremental_PI_A~D` [第 524 行起](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L524) |
| PI 参数 | [`STM32/BALANCE/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c) | [第 32~33 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/system.c#L32-L33) |
| PWM 限幅 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Limit_Pwm()` [第 430 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L430) |
| 四驱 PWM 极性 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | [第 306 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L306) |
| 写 PWM 寄存器 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Set_Pwm()` [第 338 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L338) |
| PWM 引脚宏 | [`STM32/HARDWARE/motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.h) | [第 6~46 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.h#L6-L46) |
| PWM 定时器初始化 | [`STM32/HARDWARE/motor.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.c) | `TIM1/9/10/11_PWM_Init` |
| 安全总闸 | [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) | `Turn_Off()` [第 471 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c#L471) |
| 开机 10 秒锁电机 | [`STM32/HARDWARE/MPU6050/MPU6050.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/MPU6050/MPU6050.c) | [第 476~485 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/MPU6050/MPU6050.c#L476-L485) |
| 回传实际速度 | [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) | `data_task()` / `data_transition()` / `USART3_SEND()` |

---

## 13. 建议的跟代码顺序

如果要在 GitHub 或编辑器里亲手把主线走一遍，按这个顺序打开文件即可：

1. [`ROS1/src/dlrobot_robot.cpp`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/ROS1/src/dlrobot_robot.cpp) 的 `Cmd_Vel_Callback()`  
   看 `/cmd_vel` 怎样变成 11 字节。
2. [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) 的 `USART3_IRQHandler()`  
   看 11 字节怎样变成 `Move_X/Z`。
3. [`STM32/BALANCE/balance.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/BALANCE/balance.c) 的 `Balance_task()`  
   看 10 ms 循环怎样调用后面所有函数。
4. 同文件的 `Drive_Motor()` 四驱分支  
   看整车速度怎样变成四个轮速。
5. [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/encoder.c) 的 `Read_Encoder()`  
   再看 `Get_Velocity_Form_Encoder()`。
6. 同文件的 `Incremental_PI_A()`  
   看目标轮速和实际轮速怎样变成 PWM。
7. 同文件的 `Set_Pwm()`  
   再对照 [`STM32/HARDWARE/motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/motor.h) 看 PWM 写到哪个定时器。
8. [`STM32/HARDWARE/usartx.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/M500_4WD/STM32/HARDWARE/usartx.c) 的 `data_transition()`  
   看实际速度怎样回到 ROS。

调试时可以同时盯这几个变量：

```text
Move_X, Move_Z
MOTOR_A.Target, MOTOR_A.Encoder, MOTOR_A.Motor_Pwm
MOTOR_C.Target, MOTOR_C.Encoder, MOTOR_C.Motor_Pwm
```

本例里，正常时应看到：

```text
Move_X ≈ 0.30
Move_Z ≈ 0.50
MOTOR_A.Target ≈ MOTOR_B.Target ≈ 0.139
MOTOR_C.Target ≈ MOTOR_D.Target ≈ 0.461
随后 MOTOR_x.Encoder 逐渐靠近对应 Target
```

---

## 14. 一句话收束

`/cmd_vel` 只送到 STM32 的 `Move_X` 和 `Move_Z`。  
STM32 再把这两个数拆成四个轮子的目标速度，用编码器测实际轮速，用 PI 算出 PWM，最后由 `Set_Pwm()` 写到定时器，经 AT8236 驱动电机。

整条主线就是：

**话题浮点速度 → 串口整数字节 → 车体目标速度 → 四轮目标速度 → PWM → 电机。**
