# S200 四驱：从 ROS `/cmd_vel` 到轮毂电机

这份文档只讲一条主线：

**ROS 发出整车速度指令 → 串口送到 C63A → STM32 拆成四个轮子的目标转速 → CAN 写给两块 ZLAC8015D → 驱动器自己做速度闭环，带动四个 8 寸轮毂电机。**

读完后，你应该能顺着源码把这条路走通，并且知道每一站数据长什么样、在哪个文件、哪个函数。

本文针对资料目录 `E:\BaiduNetdiskDownload\2.WHEELTEC S系列 T系列 ROS大型科研机器人运动底盘资料` 里的 **S200 无刷四驱**。车上是铝型材车架、四个橡胶轮、独立悬挂、两块红色双路驱动器 `ZLAC8015D`、绿色 C63A 控制板、`WHEELTEC 24V` 电池。电位器档位对应源码枚举 `S200`。户外版 `S200_OUTDOOR` 走同一套四驱逆解和同一套驱动映射，尺寸宏也相同；本文按标准 `S200` 来写。

源码仓库：

https://github.com/1104546057-cloud/12Vrobot

---

## 车型图片

下面这些图用来确认本文写的就是这辆 S200。请对照你手上的车：四个轮毂电机、两块红色双路驱动、中间是 C63A。

图 1. 你这辆车拆开上盖后的俯视。左右各一块红色 `ZLAC8015D`，中间是绿色控制板，电池标着 `WHEELTEC 24V`。

![你这辆车的俯视](images/01_user_car.jpg)

图 2. 车上的红色驱动器，丝印是 `ZLAC8015D`。一块驱动器带两个轮毂电机。

![车上的 ZLAC8015D](images/02_user_zlac8015d.png)

图 3. 车体中部：C63A 控制板、接线端子和 24V 电池。

![车体中部控制板](images/03_user_center.png)

图 4. 官方 S200 无刷四驱外观。四个 8 寸轮毂电机，带独立悬挂。

![官方 S200 外观](images/04_official_s200.png)

图 5. 开发手册里的 S200 底盘。手册写明 S200 轮毂尺寸是 8 寸。出自《S系列 T系列底盘使用与开发手册》第 14 页。

![手册中的 S200 底盘](images/05_manual_s200_chassis.png)

图 6. 手册中的 ZLAC8015D。S 系列默认走 CAN，波特率 500 kbps。出自开发手册第 12 页。

![手册中的 ZLAC8015D](images/06_manual_zlac8015d.png)

图 7. C63A 主控板接口。ROS 串口在这块板上，电机驱动走背面的 CAN。

![C63A 主控板](images/07_c63a_board.png)

图 8. 轮毂电机有两根线：编码器线和动力线。编码器进驱动器，不进 STM32。出自开发手册第 15 页。

![轮毂电机两根线](images/09_hub_motor_cables.png)

图 9. C63A 与两块驱动器的 CAN 接线。出自无刷四驱套件说明第 8 页。

![CAN 通信接线](images/10_can_wiring.png)

图 10. 四个轮子和两块驱动器的对应关系。地址 1 是后轮驱动，地址 2 是前轮驱动。出自无刷四驱套件说明第 11 页。

![电机与驱动器对应关系](images/11_motor_driver_map.png)

---

## 0. 先看整条路

```mermaid
flowchart TD
    A["键盘 / 导航节点<br/>发布 /cmd_vel"] --> B["上位机把速度打成<br/>11 字节串口帧"]
    B --> C["C63A UART4 接收中断<br/>HAL_UART_RxCpltCallback"]
    C --> D["SerialControlTask 解析<br/>Vx / Vy / Vz"]
    D --> E["WriteRobotControlQueue<br/>cmdsource = ROS_CMD"]
    E --> F["RobotControl_task 每 10ms<br/>Drive_Motor"]
    F --> G["四轮目标线速度<br/>再换成 rpm"]
    G --> H["set_MotorRPM 写 CANopen 0x60FF"]
    H --> I["CAN2 送到两块 ZLAC8015D"]
    I --> J["驱动器速度环<br/>带动 A/B/C/D 四个轮毂电机"]
    J --> K["TPDO 0x190 / 0x191<br/>回报实际 rpm"]
    K --> L["正解得到 feedbackVx / Vz<br/>UART4 回传 24+8 字节"]
```

这条路可以分成两大段：

1. **下行控制**：`/cmd_vel` 一路传到轮毂电机。这是本文主线。
2. **上行回传**：电机转起来后，驱动器把实际转速报回 STM32，STM32 再从 UART4 报回上位机。它不负责让电机转，但能证明主线是闭环的。

和前面几款车比，S200 的分工是：

- ROS **不知道** 四个轮子，也 **不知道** CAN 和 rpm。
- STM32 **负责** 把整车速度拆成四个轮子的目标转速，再通过 CAN 发给驱动器。
- 速度环、电流环、编码器读取都在 **ZLAC8015D** 里面完成。STM32 不输出电机 PWM。

这套 S 系列资料目录里有手册、接线和 STM32 源码，**没有单独的 ROS 底盘驱动包**。所以本文从 STM32 已经约定好的 11 字节串口帧写起。上位机只要按这个协议把 `/cmd_vel` 发到 UART4，后面的四轮分配和驱动器闭环都在下位机里完成。

---

## 1. 源码根目录

后文路径都按 GitHub 仓库写。点开链接即可看到对应文件。

仓库首页：

https://github.com/1104546057-cloud/12Vrobot

本车目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/S200_4WD

### 1.1 下位机 STM32 源码

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/S200_4WD/STM32

后文把这个目录简写成 `STM32/`。

资料包默认使用的源码是：

`1.STM32运动底盘源码\STM32运动底盘源码_ROS机器人控制板_C63A\S系列机器人C63A_2026.01.27\WHEELTEC.zip`

控制板是 C63A，芯片是 STM32F407VET6。同一份工程覆盖 S100、S200、S300、S300Mini、S260、S600。上电后 `Robot_Select()` 读电位器，决定当前是哪一款。S200 对应枚举值 `1`。OLED 首页应显示 `S200`。

仓库里只放了主线相关文件，已经从原来的 GBK 转成 UTF-8，方便直接打开阅读。完整工程仍以资料包里的 `WHEELTEC.zip` 为准。

### 1.2 这套资料里没有 ROS 驱动包

资料目录的一级目录是 STM32 源码、开发手册、芯片手册和原理图、无刷四驱套件补充资料。里面没有 `dlrobot_robot` 这类 ROS1 / ROS2 底盘驱动。

因此本文不把别的车的 ROS 包当成 S200 的驱动来引用。主线从 STM32 UART4 收到的 11 字节帧开始。帧格式由这份 C63A 固件自己定义：帧头 `0x7B`，帧尾 `0x7D`，速度放大 1000 倍，单位是 mm/s。

### 1.3 四个轮子分别叫什么

无刷四驱套件说明图 3-3 规定了编号。车头朝前时：

| 轮子 | 位置 | 接到哪块驱动器 | 驱动器通道 |
|---|---|---|---|
| A | 左后轮 | 地址 1，后轮驱动 `Driver1` | L |
| B | 左前轮 | 地址 2，前轮驱动 `Driver2` | L |
| C | 右前轮 | 地址 2，前轮驱动 `Driver2` | R |
| D | 右后轮 | 地址 1，后轮驱动 `Driver1` | R |

源码和这张图是对得上的：

```c
set_MotorRPM(&Driver1,RobotControlParam.MotorA.target,RobotControlParam.MotorD.target);
set_MotorRPM(&Driver2,RobotControlParam.MotorB.target,RobotControlParam.MotorC.target);
```

对应位置：[`RobotControl_task.c` 第 129~132 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L129-L132)

后文数值例子按标准 S200 来算：

- 半轮距 `S200_Wheelspacing = 0.23 m`
- 半轴距 `S200_axlespacing = 0.15 m`
- 轮径 `S200_Diameter = 0.205 m`
- 轮子型号 `SingleAxis_8inch`

---

## 2. 主线上每一站的数据形态

用一条具体命令贯穿全文：

```text
/cmd_vel
  linear.x  = 0.30 m/s
  linear.y  = 0.00 m/s
  angular.z = 0.50 rad/s
```

含义：车以 0.30 m/s 前进，同时以 0.50 rad/s 左转。`Vz` 为正表示逆时针。

| 站点 | 所在位置 | 数据形态 | 这条命令此时的样子 |
|---|---|---|---|
| 1 | ROS 话题 `/cmd_vel` | `geometry_msgs/Twist` 浮点数 | `0.30`，`0.50` |
| 2 | 上位机串口帧 | 11 字节，115200 | `300`，`500` |
| 3 | UART4 中断 + `SerialControlTask` | `cmd.Vx` / `cmd.Vz` | `0.30`，`0.50` |
| 4 | `Drive_Motor()` | 四轮目标线速度 | 左 `0.11`，右 `0.49` |
| 5 | `linearVel_to_rpm()` | 四轮目标 rpm | A/B 约 `10.25`，C/D 约 `-45.65` |
| 6 | `set_MotorRPM()` | CANopen `0x60FF` | 驱动器 1 收到 `10` 和 `-45`，驱动器 2 同样 |
| 7 | ZLAC8015D | 速度环输出到轮毂电机 | 左慢右快，车向左前方走 |

后面每一章都按这张表往下走。

四轮速度是这样算出来的。S200 用半轮距加半轴距作为转向半径：

```text
半轮距 WheelSpacing = 0.23 m
半轴距 AxleSpacing  = 0.15 m
转向半径           = 0.23 + 0.15 = 0.38 m

左轮 A/B = Vx - Vz * 0.38 = 0.30 - 0.50 * 0.38 = 0.11 m/s
右轮 C/D = Vx + Vz * 0.38 = 0.30 + 0.50 * 0.38 = 0.49 m/s
```

轮子周长：

```text
WheelPerimeter = 0.205 * PI ≈ 0.6440 m
左轮 rpm = 0.11 * 60 / 0.6440 ≈ 10.25 rpm
右轮 rpm = 0.49 * 60 / 0.6440 ≈ 45.65 rpm
```

右侧轮子安装方向和左侧相反，所以换成 rpm 后，C、D 要再取一次负号：

```text
MotorA.target ≈  10.25 rpm
MotorB.target ≈  10.25 rpm
MotorC.target ≈ -45.65 rpm
MotorD.target ≈ -45.65 rpm
```

`set_MotorRPM()` 的参数是 `short`，浮点转速会截成整数。本例实际写给驱动器的是：

```text
Driver1: 左 10 rpm，右 -45 rpm
Driver2: 左 10 rpm，右 -45 rpm
```

左转时左轮慢、右轮快，车头向左偏。`linear.y` 即使发了，S200 四驱逆解也不会用它。

串口帧本例是：

```text
7B 00 00 01 2C 00 00 01 F4 A3 7D
```

拆开看：

```text
7B          帧头
00          功能选择，0 表示正常速度指令
00          安全等级，0 表示丢指令后主动停车
01 2C       Vx = 300 mm/s
00 00       Vy = 0
01 F4       Vz = 500，也就是 0.50 rad/s
A3          前 9 字节异或校验
7D          帧尾
```

---

## 3. 主线开始前，下位机必须先具备的条件

这些条件不满足时，后面即使串口帧发对了，电机也不会按这条命令转。

### 3.1 程序入口和车型选择

文件：[`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/main.c)

上电后先初始化外设，再打开各路串口接收，最后读电位器确认车型：

```c
	HAL_UART_Receive_IT(&huart2,&BlueToothBuffer,1);
	HAL_UART_Receive_IT(&huart4,&rosbuffer,1);
	HAL_UART_Receive_IT(&huart1,&usart1_buffer,1);
	HAL_UART_Receive_IT(&huart3,&rs485_buffer,1);
	
	//通过电位器确认车型
	HAL_Delay(500);
	Robot_Select();
```

对应位置：[`main.c` 第 207~218 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/main.c#L207-L218)

`Robot_Select()` 在 [`robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/robot_select_init.c)：

```c
	RobotHardWareParam.CarType = USER_ADC_Get_AdcBufValue(userconfigADC_CARMODE_CHANNEL)/Divisor_Mode;
	
	if( RobotHardWareParam.CarType == S300 )      Robot_Init(S300_Wheelspacing,0,S300_Diameter,DoubleAxis_8inch);
	else if( RobotHardWareParam.CarType == S600 ) Robot_Init(S600_Wheelspacing,0,S600_Diameter,DoubleAxis_8inch);
	else if( RobotHardWareParam.CarType == S200 ) Robot_Init(S200_Wheelspacing,S200_axlespacing,S200_Diameter,SingleAxis_8inch);
```

对应位置：[`robot_select_init.c` 第 32~37 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/robot_select_init.c#L32-L37)

S200 会装入两块驱动器：

```c
		case S200:case S200_OUTDOOR:
			RobotHardWareParam.driveCounts=2;
			break;
```

对应位置：[`robot_select_init.c` 第 54~56 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/robot_select_init.c#L54-L56)

尺寸宏在 [`robot_select_init.h` 第 55~58 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/Inc/robot_select_init.h#L55-L58)：

```c
#define S200_Wheelspacing 0.23 //半轮距
#define S200_axlespacing  0.15//半轴距
#define S200_Diameter 0.205
```

车型枚举在同一文件第 75~83 行。`S200` 的值是 `1`。电位器拨错档时，OLED 不会显示 `S200`，后面的四驱逆解也不会走。

### 3.2 主线相关的 FreeRTOS 任务

文件：[`STM32/USER/freertos.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/freertos.c)

```c
  xTaskCreate(RobotControl_task,"robotcontrol",128*4,NULL,osPriorityNormal1,NULL);
  xTaskCreate(SerialControlTask,"SerialConTask",128*2,NULL,osPriorityNormal,NULL);
  xTaskCreate(RobotDataTransmitTask,"transmit_task",128*4,NULL,osPriorityNormal,NULL);
```

对应位置：[`freertos.c` 第 247、265、275 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/freertos.c#L247-L275)

- `SerialControlTask`：从 ROS 串口队列取字节，拼成 11 字节帧。
- `RobotControl_task`：每 10 ms 做一次逆解，并把 rpm 发给驱动器。
- `RobotDataTransmitTask`：每 50 ms 把当前速度从 UART4 发回去。

开机初始化任务 `StartInitTask()` 会先初始化 CAN1、CAN2，再按驱动器数量配置 ZLAC8015D：

```c
	HAL_Delay(1200);
	...
	for(uint8_t i=0;i<RobotHardWareParam.driveCounts;i++)
	{
		ServoDriver_Init(g_ServoDriveList[i]);
	}
```

对应位置：[`freertos.c` 第 322~335 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/freertos.c#L322-L335)

S200 的 `driveCounts` 是 2，所以会初始化 `Driver1` 和 `Driver2`。

### 3.3 UART4 必须先初始化

文件：[`STM32/HARDWARE/usart.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/HARDWARE/usart.c)

```c
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
```

对应位置：[`usart.c` 第 47~48 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/HARDWARE/usart.c#L47-L48)

引脚是 `PC10` 做 TX、`PC11` 做 RX。C63A 上 ROS 走的是 **UART4**，波特率 115200。USART1 也是 115200，可以进同一条解析队列，但优先级低于 UART4。USART3 是 RS485，给 S600 立柱用。蓝牙走 USART2，9600。

### 3.4 CAN2 必须先初始化

文件：[`STM32/HARDWARE/can.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/HARDWARE/can.c)

```c
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 12;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;
```

对应位置：[`can.c` 第 73~78 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/HARDWARE/can.c#L73-L78)

CAN2 引脚是 `PB12` / `PB13`。预分频 12、时间段 1+3+3，在 APB1 为 42 MHz 时正好是 **500 kbps**，和手册里 S 系列驱动器的默认 CAN 波特率一致。

电机驱动走 **CAN2**。CAN1 留给上位机用 `0x181` 发速度，以及把 24 字节状态拆成 `0x101~0x103` 发出去。

### 3.5 驱动器必须先配置成速度模式

文件：[`STM32/BSP/bsp_ServoDrive.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c)

`ServoDriver_Init()` 通过 CAN2 配置每一块驱动器。S200 用的是 8 寸单出轴轮：

```c
	if( RobotHardWareParam.wheeltype == SingleAxis_8inch )
	{
		comm_state += set_encoder_accuracy(driver,4096);
		comm_state += set_HallOffset(driver,0);
		comm_state += set_poles(driver,15);
	}
	...
	comm_state += set_ControlMode(driver,3); //设置速度控制模式
	...
	comm_state += set_MotorRPM(driver,0,0);
	comm_state += ServoDriver_MappingTPDO0(driver,(0x190+driver->NodeID-1));
	comm_state += ServoDriver_Enable(driver);
```

对应位置：[`bsp_ServoDrive.c` 第 1297~1357 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c#L1297-L1357)

这里做了四件和主线直接相关的事：

1. 按 8 寸轮毂写入编码器线数、霍尔偏移和极对数。
2. 把驱动器设成速度模式 `3`。后面 STM32 只要写目标 rpm。
3. 把转速反馈映射到 TPDO：1 号驱动器是 `0x190`，2 号是 `0x191`。
4. 使能电机。

`Driver1.NodeID = 1`，`Driver2.NodeID = 2`，见同一文件第 32~50 行。

### 3.6 电压、急停和驱动器在线

文件：[`STM32/APP/RobotControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c)

`robot_en_check()` 每 10 ms 检查一次。下面这些情况会把 `en_flag` 清零，随后 `Robot_DriverStop()` 给两块驱动器写 0 rpm：

- 电池电压低于 `20.0 V`，且没有开自动回充
- 急停开关按下，`Enkeystate == 0`
- 软件急停 `softwareEnflag == 1`
- 1 号或 2 号驱动器离线
- 1 号或 2 号驱动器报错

对应位置：[`RobotControl_task.c` 第 406~480 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L406-L480)

无刷四驱套件说明写的工作电压是 20~25.2 V。你这辆车用的是 24V 电池，正常上电后应高于 20 V。

---

## 4. 第 1 站：上位机把 `/cmd_vel` 打成 11 字节

ROS 节点发布的是：

```text
linear.x  = 0.30
angular.z = 0.50
```

上位机底盘驱动要做的事情很固定：

1. 把 m/s、rad/s 乘以 1000，变成整数。
2. 按手册表 6-1 填进 11 字节。
3. 用 115200 从串口发给 C63A 的 UART4。

开发手册第 54~55 页的下行帧是：

| 字节 | 0 | 1 | 2 | 3~4 | 5~6 | 7~8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|
| 内容 | `0x7B` | 功能选择 | 功能操作 | Vx | Vy | Vz | BCC | `0x7D` |
| 类型 | uint8 | uint8 | uint8 | short | short | short | uint8 | uint8 |

速度单位是 mm/s。`0.30 m/s` 变成 `300`，也就是 `01 2C`。`0.50 rad/s` 变成 `500`，也就是 `01 F4`。

BCC 是前 9 个字节逐字节异或。本例结果是 `A3`。

这套资料没有附带 ROS 驱动源码，所以上位机程序只要遵守这张表即可。功能选择位填 `0`，就是正常速度指令。

---

## 5. 第 2 站：UART4 收到字节，送进 ROS 队列

文件：[`STM32/APP/uart_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/uart_callback.c)

```c
	else if( huart == &huart4 )
	{
		extern QueueHandle_t g_xQueueROSserial;
		
		serial_control_lock = 1;
		
		if( g_xQueueROSserial!=NULL )
		{
			xQueueSendFromISR(g_xQueueROSserial,&rosbuffer,&xHigherPriorityTaskWoken);
			serial_control_tick = xTaskGetTickCountFromISR();
		}
			
		HAL_UART_Receive_IT(&huart4,&rosbuffer,1);
	}
```

对应位置：[`uart_callback.c` 第 36~49 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/uart_callback.c#L36-L49)

这一站只做三件事：

1. 确认是 UART4。
2. 把刚收到的 1 个字节送进 `g_xQueueROSserial`。
3. 再次打开 UART4 接收中断，准备收下一个字节。

队列在 [`freertos.c` 第 235 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/USER/freertos.c#L235) 创建，长度 50。

USART1 也能往这个队列写数据，但锁值是 2，低于 UART4 的 1。UART4 正在收 ROS 数据时，USART1 的字节会被丢掉。超过 2 秒没有 UART4 数据后，USART1 才可以接手。

---

## 6. 第 3 站：拼帧、校验、还原 Vx / Vz

文件：[`STM32/APP/SerialControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c)

`SerialControlTask()` 一直从队列里取字节。收到 `0x7B` 后开始计数，满 11 字节就检查帧尾和 BCC：

```c
			if( cmdLen==roscmdCount )
			{
				roscmdCount = 0;
				
				if( roscmdBuf[cmdLen-1]==0x7D && roscmdBuf[cmdLen-2]==Calculate_BCC(roscmdBuf,cmdLen-2) )
				{	
					RobotControlCMDType_t cmd = {
						.cmdsource = ROS_CMD,
						0,0,0
					};
```

对应位置：[`SerialControl_task.c` 第 88~105 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c#L88-L105)

速度还原：

```c
					if( roscmdBuf[1]<3 )
					{
						cmd.Vx = (float)((short)(roscmdBuf[3]<<8 | roscmdBuf[4]))/1000.0f;
						cmd.Vy = (float)((short)(roscmdBuf[5]<<8 | roscmdBuf[6]))/1000.0f;
						cmd.Vz = (float)((short)(roscmdBuf[7]<<8 | roscmdBuf[8]))/1000.0f;
					}
```

对应位置：[`SerialControl_task.c` 第 110~114 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c#L110-L114)

本例还原后：

```text
cmd.Vx = 0.30
cmd.Vy = 0.00
cmd.Vz = 0.50
cmd.cmdsource = ROS_CMD
```

功能选择位为 `0` 时，还会记下安全等级：

```c
					if( roscmdBuf[1]==0 ) 
					{
						RobotControlParam.ChargeMode=0;
						RobotControlParam.SecurityLevel = roscmdBuf[2];
					}
```

对应位置：[`SerialControl_task.c` 第 118~122 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c#L118-L122)

连续 10 帧速度全 0 之后，任务不再往控制队列写。真正让车停下来的，是后面 `RobotControl_task` 的丢指令保护。

校验通过后调用：

```c
					if( writeflag)  WriteRobotControlQueue(&cmd,0);
```

对应位置：[`SerialControl_task.c` 第 173 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c#L173)

---

## 7. 第 4 站：控制队列决定谁有权开车

文件：[`STM32/APP/RobotControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c)

`WriteRobotControlQueue()` 按优先级决定这条命令能不能写进去。优先级数字越小越高，定义在 [`RobotControl_task.h` 第 13~27 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/Inc/RobotControl_task.h#L13-L27)：

```text
GamePad_CMD  手柄
RCJOY_CMD    航模遥控
APP_CMD      手机 APP
ROS_CMD      ROS 或串口上位机
CAN_CMD      CAN1 的 0x181
Charger_CMD  自动回充
```

ROS 排在手柄、航模、APP 后面。高优先级正在活跃时，ROS 命令写不进去。高优先级超过 2 秒没有新数据，低优先级才可以接手。

对应位置：[`RobotControl_task.c` 第 495~522 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L495-L522)

控制队列长度是 1。新命令会覆盖旧命令。`RobotControl_task` 每 10 ms 取一次。

---

## 8. 第 5 站：10 ms 控制循环

`RobotControl_task()` 的频率是 100 Hz：

```c
	const uint16_t TaskFreq = 100;
```

对应位置：[`RobotControl_task.c` 第 71 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L71)

每一圈做这些事：

1. 从控制队列取最新命令。
2. 需要时做超声波避障和 IMU 直线补偿。
3. 调用 `Drive_Motor()`，得到四个轮子的目标 rpm。
4. 调用 `robot_en_check()`，决定现在能不能动。
5. 允许使能时，按车型把 rpm 发给驱动器。
6. 超过 1 秒没收到新命令，且当前来源是 ROS、安全等级为 0，就把速度清零。

S200 发转速的代码：

```c
				case S200:case S200_OUTDOOR:
					set_MotorRPM(&Driver1,RobotControlParam.MotorA.target,RobotControlParam.MotorD.target);
					set_MotorRPM(&Driver2,RobotControlParam.MotorB.target,RobotControlParam.MotorC.target);
					break;
```

对应位置：[`RobotControl_task.c` 第 129~132 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L129-L132)

丢指令保护：

```c
		if( LostCmdCounts > TaskFreq )
		{
			LostCmdCounts=TaskFreq;
			
			switch( RobotControl_CMDsource )
			{
				case ROS_CMD:case CAN_CMD:
					if( RobotControlParam.SecurityLevel==0 ) 
						cmd.Vx=0;cmd.Vy=0;cmd.Vz=0;
					break;
			}
		}
```

对应位置：[`RobotControl_task.c` 第 179~196 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L179-L196)

`TaskFreq` 是 100，所以大约 1 秒没有新命令就会触发。默认安全等级是 0，ROS 停发后车会自己停。源码这里的 `if` 没有加大括号，超时后 `Vy`、`Vz` 总会被清零；`Vx` 是否清零取决于安全等级。S200 本来就不用 `Vy`。

---

## 9. 第 6 站：四驱逆解，再换成 rpm

文件还是 [`RobotControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c)。

`Drive_Motor()` 先把目标速度做平滑，S200 的步长是每 10 ms 变化 `0.02`：

```c
		Smooth_control(&smooth,&control_val,0.02f);
```

对应位置：[`RobotControl_task.c` 第 652 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L652)

所以本例的 `0.30` 和 `0.50` 不会在第一个 10 ms 就全部加上去，大约 0.25 秒后平滑值才会跟上。下面的数值按平滑已经跟上之后来算。

S200 逆解：

```c
	else if( RobotHardWareParam.CarType == S200 || RobotHardWareParam.CarType == S200_OUTDOOR )
	{
		RobotControlParam.MotorA.target = smooth.Vx - smooth.Vz*(RobotHardWareParam.AxleSpacing+RobotHardWareParam.WheelSpacing);
		RobotControlParam.MotorB.target = smooth.Vx - smooth.Vz*(RobotHardWareParam.AxleSpacing+RobotHardWareParam.WheelSpacing);
		RobotControlParam.MotorC.target = smooth.Vx + smooth.Vz*(RobotHardWareParam.AxleSpacing+RobotHardWareParam.WheelSpacing);
		RobotControlParam.MotorD.target = smooth.Vx + smooth.Vz*(RobotHardWareParam.AxleSpacing+RobotHardWareParam.WheelSpacing);
		
		RobotControlParam.MotorA.target *= LeftWheelDiff;
		RobotControlParam.MotorB.target *= LeftWheelDiff;
		RobotControlParam.MotorC.target *= RightWheelDiff;
		RobotControlParam.MotorD.target *= RightWheelDiff;
		
		RobotControlParam.MotorA.target = target_limit_float(RobotControlParam.MotorA.target,-amplitude,amplitude);
		RobotControlParam.MotorB.target = target_limit_float(RobotControlParam.MotorB.target,-amplitude,amplitude);
		RobotControlParam.MotorC.target = target_limit_float(RobotControlParam.MotorC.target,-amplitude,amplitude);
		RobotControlParam.MotorD.target = target_limit_float(RobotControlParam.MotorD.target,-amplitude,amplitude);
		
		RobotControlParam.MotorA.target = linearVel_to_rpm(RobotControlParam.MotorA.target,RobotHardWareParam.WheelPerimeter);
		RobotControlParam.MotorB.target = linearVel_to_rpm(RobotControlParam.MotorB.target,RobotHardWareParam.WheelPerimeter);
		RobotControlParam.MotorC.target = -linearVel_to_rpm(RobotControlParam.MotorC.target,RobotHardWareParam.WheelPerimeter);
		RobotControlParam.MotorD.target = -linearVel_to_rpm(RobotControlParam.MotorD.target,RobotHardWareParam.WheelPerimeter);
	}
```

对应位置：[`RobotControl_task.c` 第 695~720 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L695-L720)

这一段按顺序做了五件事：

1. 用 `Vx`、`Vz` 算出左右两侧的目标线速度。同一侧前后轮速度相同，所以 A 等于 B，C 等于 D。
2. 乘纠偏系数。默认 `LineDiffParam = 50`，左右系数都是 `1.0`。
3. 把轮速限制在 `-3.5 ~ 3.5 m/s`。
4. 用轮子周长把 m/s 换成 rpm。
5. 右侧 C、D 取负号，抵消安装方向。

换算函数：

```c
static float linearVel_to_rpm(float linearVel,float wheelper)
{
	return linearVel*60.0f/wheelper;
}
```

对应位置：[`RobotControl_task.c` 第 335~338 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L335-L338)

本例平滑跟上、纠偏系数为 1 时：

```text
MotorA.target ≈  10.25 rpm
MotorB.target ≈  10.25 rpm
MotorC.target ≈ -45.65 rpm
MotorD.target ≈ -45.65 rpm
```

OLED 速度页会把目标 rpm 再换回 mm/s 显示。C、D 显示前会先把负号翻回来，所以屏幕上看到的仍是左慢右快。对应位置：[`show_task.c` 第 194~208 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/show_task.c#L194-L208)

---

## 10. 第 7 站：CANopen 把 rpm 写给驱动器

文件：[`STM32/BSP/bsp_ServoDrive.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c)

```c
int8_t set_MotorRPM(ServoDriverHWType_t* driver,short Lm,short Rm)
{
	if( driver->onlineFlag==0 ) return 1;
	
	int8_t comm_state = 0;

	uint32_t TmpWrite = (uint32_t)Rm<<16|(uint16_t)Lm;
	
	comm_state = CANopenRSDO_Write_RTOS(driver,0x60FF,3,4,TmpWrite,5);
	
	return comm_state;
}
```

对应位置：[`bsp_ServoDrive.c` 第 1059~1070 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c#L1059-L1070)

`0x60FF` 是 CANopen 402 的目标速度对象。一次写入 4 字节：低 16 位是左通道 rpm，高 16 位是右通道 rpm。

本例实际发出去的是：

```text
Driver1, NodeID 1, CAN ID 0x601, 左 10, 右 -45
Driver2, NodeID 2, CAN ID 0x602, 左 10, 右 -45
```

SDO 写请求的 CAN ID 是 `0x600 + NodeID`，见同一文件第 103 行。发送走 `UserCAN2Dev`，也就是 CAN2。对应位置：[`bsp_ServoDrive.c` 第 246 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c#L246)

驱动器离线时，`set_MotorRPM()` 直接返回，这一圈不会再写转速。

到这里，STM32 的下行主线就结束了。后面的速度环在驱动器里：

1. 驱动器读轮毂电机自己的编码器和霍尔。
2. 用内部速度环把实际转速追到目标 rpm。
3. 电流环驱动电机绕组。

STM32 不再读电机编码器，也不再算 PWM。

---

## 11. 第 8 站：轮毂电机转起来

每个轮毂电机有两根线：动力线和编码器线。动力线进驱动器的电机接口，编码器线进驱动器的编码器接口。对应关系见图 8 和图 10。

本例左转时：

```text
左后 A、左前 B：约 10 rpm，慢
右前 C、右后 D：约 46 rpm，快
```

车会向左前方走。四个轮子都是驱动轮，没有单独的转向电机。

---

## 12. 上行回传：驱动器怎样把实际速度报回来

### 12.1 CAN2 收到转速 TPDO

文件：[`STM32/APP/can_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/can_callback.c)

CAN2 的接收在 FIFO1：

```c
			else if( RxMsg.StdId == 0x190 )
			{
				int tmpL = (int)recvbuffer[3]<<24|recvbuffer[2]<<16|recvbuffer[1]<<8|recvbuffer[0];
				int tmpR = -((int)recvbuffer[7]<<24|recvbuffer[6]<<16|recvbuffer[5]<<8|recvbuffer[4]);
				WheelSpeedCalculation(1,(float)tmpL*0.1f,(float)tmpR*0.1f);
			}
			else if( RxMsg.StdId == 0x191 )
			{
				int tmpL = (int)recvbuffer[3]<<24|recvbuffer[2]<<16|recvbuffer[1]<<8|recvbuffer[0];
				int tmpR = -((int)recvbuffer[7]<<24|recvbuffer[6]<<16|recvbuffer[5]<<8|recvbuffer[4]);
				WheelSpeedCalculation(2,(float)tmpL*0.1f,(float)tmpR*0.1f);
			}
```

对应位置：[`can_callback.c` 第 123~134 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/can_callback.c#L123-L134)

反馈单位是 0.1 rpm。右通道取负号，和前面下发时右侧取负号是一对。

S200 的轮速映射：

```c
		case S200:case S200_OUTDOOR:
			if( NodeId==1 )
			{
				RobotControlParam.MotorA.feedback = Lvel;
				RobotControlParam.MotorD.feedback = Rvel;
			}
			else if( NodeId==2 )
			{
				RobotControlParam.MotorB.feedback = Lvel;
				RobotControlParam.MotorC.feedback = Rvel;
			}
			break;
```

对应位置：[`can_callback.c` 第 189~200 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/can_callback.c#L189-L200)

`WheelSpeedCalculation()` 会先把 rpm 换成 m/s，再写入 `MotorA/B/C/D.feedback`。

### 12.2 四个轮速还原成整车 Vx / Vz

文件：[`RobotControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c)

```c
		case S200:case S200_OUTDOOR:
		{
			robot->feedbackVx = (robot->MotorA.feedback + robot->MotorB.feedback + robot->MotorC.feedback + robot->MotorD.feedback )/4.0f;
			robot->feedbackVy = 0;
			robot->feedbackVz = (-robot->MotorA.feedback - robot->MotorB.feedback + robot->MotorC.feedback + robot->MotorD.feedback )/4.0f/(robot_hw->WheelSpacing+robot_hw->AxleSpacing);
			break;
		}
```

对应位置：[`RobotControl_task.c` 第 563~568 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c#L563-L568)

本例如果四个轮子都跟上了目标：

```text
A = B = 0.11 m/s
C = D = 0.49 m/s
feedbackVx = (0.11+0.11+0.49+0.49)/4 = 0.30 m/s
feedbackVz = (-0.11-0.11+0.49+0.49)/4 / 0.38 = 0.50 rad/s
```

### 12.3 UART4 把状态发回上位机

文件：[`STM32/APP/data_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/data_task.c)

回传串口也是 UART4：

```c
static UART_HandleTypeDef *serial = &huart4;
```

对应位置：[`data_task.c` 第 23 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/data_task.c#L23)

任务频率 20 Hz。基础包 24 字节，帧头 `0x7B`，帧尾 `0x7D`。里面有使能标志、实际 `Vx/Vy/Vz`、IMU 和电池电压。

S200 还会再跟 8 字节自动回充包，帧头 `0x7C`，帧尾 `0x7F`：

```c
		else if( RobotHardWareParam.CarType == S200 || RobotHardWareParam.CarType == S100 )
		{
			uint8_t tmp[BaseFRAME_LEN+ChargeFRAME_LEN]={0};
			...
			HAL_UART_Transmit_DMA(serial,tmp,sizeof(tmp)/sizeof(tmp[0]));
```

对应位置：[`data_task.c` 第 191~204 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/data_task.c#L191-L204)

同一份 24 字节状态还会从 CAN1 用 `0x101`、`0x102`、`0x103` 发出去。上位机如果走串口，看 UART4 即可。

---

## 13. 其他控制方式停在哪一站

它们不是本文主线，但都会在某一站并进同一条四驱控制。

| 控制方式 | 进入点 | 之后是否还走 Drive_Motor / set_MotorRPM |
|---|---|---|
| ROS UART4 | `HAL_UART_RxCpltCallback` 写入 ROS 队列 | 是 |
| USART1 | 同一套 11 字节解析，优先级低于 UART4 | 是 |
| CAN1 `0x181` | [`can_callback.c` 第 40~59 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/can_callback.c#L40-L59) | 是 |
| 蓝牙 APP | USART2，9600 | 是 |
| USB 手柄 | 手柄任务写入控制队列 | 是 |
| 航模遥控 | 遥控任务写入控制队列 | 是 |

无论从哪一站进来，S200 最后都要经过四驱逆解、`linearVel_to_rpm()` 和 `set_MotorRPM()`。

---

## 14. 建议的阅读顺序

1. [`STM32/APP/uart_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/uart_callback.c) 的 UART4 分支  
   看字节怎样进入 ROS 队列。
2. [`STM32/APP/SerialControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/SerialControl_task.c)  
   看 11 字节怎样变回 `Vx=0.30`、`Vz=0.50`。
3. [`STM32/APP/robot_select_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/robot_select_init.c) 的 `Robot_Select()`  
   看电位器怎样装入半轮距、半轴距、轮径和驱动器数量。
4. [`STM32/APP/RobotControl_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/RobotControl_task.c) 的 `Drive_Motor()`  
   看怎样得到左 `0.11 m/s`、右 `0.49 m/s`，再换成 rpm。
5. 同文件的 `RobotControl_task()`  
   看 10 ms 循环怎样调用 `set_MotorRPM()`。
6. [`STM32/BSP/bsp_ServoDrive.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/BSP/bsp_ServoDrive.c) 的 `ServoDriver_Init()` 和 `set_MotorRPM()`  
   看驱动器怎样被设成速度模式，以及 `0x60FF` 怎样写出去。
7. [`STM32/APP/can_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/can_callback.c)  
   看 `0x190`、`0x191` 怎样还原成四个轮子的实际速度。
8. [`STM32/APP/data_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/S200_4WD/STM32/APP/data_task.c)  
   看实际速度怎样从 UART4 回到上位机。

调试时可以同时盯这几个变量：

```text
RobotHardWareParam.CarType
RobotHardWareParam.driveCounts
RobotControlParam.en_flag
RobotControlParam.Vol
cmd.Vx, cmd.Vz
RobotControlParam.MotorA/B/C/D.target
RobotControlParam.MotorA/B/C/D.feedback
Driver1.onlineFlag, Driver2.onlineFlag
```

本例里，档位是 S200 且平滑已经跟上时，正常应看到：

```text
CarType = 1
OLED 显示 S200
driveCounts = 2
cmd.Vx ≈ 0.30
cmd.Vz ≈ 0.50
MotorA.target ≈ 10.25
MotorB.target ≈ 10.25
MotorC.target ≈ -45.65
MotorD.target ≈ -45.65
随后 MotorA/B/C/D.feedback 逐渐靠近对应的线速度
```

如果 `Vx/Vz` 已经对了，但四个 `target` 仍是 0，先查 OLED 是不是 `S200`、电压是否高于 20 V、急停是否弹起、两块驱动器是否在线。如果 `target` 对了但轮子不转，再查 CAN2 接线、驱动器地址是不是 1 和 2、动力线和编码器线有没有插到对应通道。如果轮子转了但左右反了，先核对手册图 3-3 的 A/B/C/D 和驱动器 L/R 有没有接反。

---

## 15. 一句话收束

这辆 S200 四驱车的 ROS 主线是：上位机把 `/cmd_vel` 打成 11 字节串口帧，C63A 的 UART4 还原成前进速度和角速度，再按半轮距加半轴距拆成四个轮毂电机的目标转速。STM32 通过 CAN2 把 rpm 写给两块 ZLAC8015D，驱动器自己完成速度闭环。左转时左轮慢、右轮快。

整条主线就是：

**`/cmd_vel` → UART4 → `Vx` 和 `Vz` → 四轮 rpm → CAN2 → ZLAC8015D → 轮毂电机。**
