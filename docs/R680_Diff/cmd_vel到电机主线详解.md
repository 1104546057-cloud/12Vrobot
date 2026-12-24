# R680 差速型：从 ROS `/cmd_vel` 到电机

这份文档只讲一条主线：

**ROS 发出整车速度指令 → 串口送到 STM32 → STM32 拆成左右两个驱动轮的目标速度 → PI 闭环算出 PWM → 驱动芯片带动左右电机。**

读完后，你应该能顺着源码把这条路走通，并且知道每一站数据长什么样、在哪个文件、哪个函数。

本文针对资料目录 `E:\BaiduNetdiskDownload\2.WHEELTEC R680 ROS大型科研机器人系列底盘资料` 里的 **差速型**。R680 是一套大型 ROS 科研底盘系列，同一套 C50C 控制板可以配多种底盘。本文只写差速：左右各一个驱动电机，靠两侧速度差转向。`linear.y` 对它没有意义。

源码仓库：

https://github.com/1104546057-cloud/12Vrobot

---

## 车型图片

下面四张图都来自 R680 资料手册，用来确认本文写的是两轮差速底盘。请对照你手上的车：左右各一个驱动轮，中间是控制板，前方或后方有万向轮。

图 1. 两轮差速底盘外观。出自开发手册第 20 页。

![两轮差速底盘外观](images/01_两轮差速底盘外观.png)

图 2. 差速底盘表层俯视。手册写明演示图来自差速运动底盘。出自《运动底盘通用介绍》第 3 页。

![差速底盘表层俯视](images/02_差速底盘表层俯视.png)

图 3. 拆掉表层后，能看到左右两个驱动电机。出自《运动底盘通用介绍》第 4 页。

![差速底盘底层双电机](images/03_差速底盘底层双电机.png)

图 4. 左右电机编号。箭头是车头方向。车头朝上时，左侧是电机 A，右侧是电机 B。出自差速接线手册第 4 页。

![差速底盘左右电机编号](images/04_差速底盘左右电机编号.png)

---

## 0. 先看整条路

```mermaid
flowchart TD
    A["键盘 / 导航节点<br/>发布 /cmd_vel"] --> B["上位机把速度打成<br/>11 字节串口帧"]
    B --> C["STM32 串口3 接收中断<br/>USART3_IRQHandler"]
    C --> D["全局变量<br/>robot_control.Vx / Vz"]
    D --> E["Balance_task 每 10ms<br/>Drive_Motor"]
    E --> F["左右轮目标速度<br/>MOTOR_A/B.Target"]
    G["左右编码器<br/>Read_Encoder"] --> H["实际轮速<br/>MOTOR_A/B.Encoder"]
    F --> I["增量式 PI<br/>Incremental_MOTOR"]
    H --> I
    I --> J["MOTOR_A/B.Output"]
    J --> K["Set_Pwm 写 TIM8"]
    K --> L["左右驱动电机"]
```

这条路可以分成两大段：

1. **下行控制**：`/cmd_vel` 一路传到电机。这是本文主线。
2. **上行回传**：电机转起来后，编码器把实际速度报回上位机。它不负责让电机转，但能证明主线是闭环的。

和前面几款车比：

- M500 四驱要把速度拆成四个轮子。
- 履带坦克拆的是左右两条履带。
- 这辆 R680 差速车拆的是 **左右两个驱动轮**。`Vz` 是绕竖直轴的角速度，单位 rad/s。

最重要的分工是：

- ROS **不知道** 左右轮，也 **不知道** PWM。
- STM32 **才负责** 分左右速度、测速度、算 PWM、输出到驱动芯片。

这套 R680 资料目录里有手册、接线和 STM32 源码，**没有单独的 ROS 底盘驱动包**。所以本文从 STM32 已经约定好的 11 字节串口帧写起。上位机只要按这个协议把 `/cmd_vel` 发到串口 3，后面的电机闭环都在下位机里完成。

---

## 1. 源码根目录

后文路径都按 GitHub 仓库写。点开链接即可看到对应文件。

仓库首页：

https://github.com/1104546057-cloud/12Vrobot

本车目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/R680_Diff

### 1.1 下位机 STM32 源码

目录：

https://github.com/1104546057-cloud/12Vrobot/tree/main/R680_Diff/STM32

后文把这个目录简写成 `STM32/`。

资料包默认使用的源码是：

`3.STM32运动底盘源码\1.1 STM32运动底盘源码_ROS机器人控制板_C50C（默认使用该程序）\WHEELTEC_C50X_2026.11.04.zip`

控制板是 C50C，芯片是 STM32F407。同一份工程里有多个编译目标。差速车要选 **`Diff_Car`**，这个目标会定义宏 `DIFF_CAR`。后文引用的差速分支，都是在这个宏打开后才会编译进去的。

霍尔编码器那一档资料标成特殊版本，本文按默认的 GMR 500 线编码器来写。

### 1.2 这套资料里没有 ROS 驱动包

资料目录的一级目录是硬件说明、开发手册、STM32 源码、原理图和烧录教程。里面没有 `dlrobot_robot` 这类 ROS1 / ROS2 底盘驱动。

因此本文不把别的车的 ROS 包当成 R680 的驱动来引用。主线从 STM32 串口 3 收到的 11 字节帧开始。帧格式由这份 C50C 固件自己定义，和前面 M500、履带车用的 WHEELTEC 协议是同一类：帧头 `0x7B`，帧尾 `0x7D`，速度放大 1000 倍。

### 1.3 差速车用哪几个电机

接线手册《两轮差速和四轮两驱底盘的接线说明和OLED显示说明》写明：两轮差速和四轮两驱都只装 **两个电机** 和一块双路驱动板，编码器只用接口 **A、B**。左右电机编号见图 4：车头朝上时，左侧是电机 A，右侧是电机 B。

后文数值例子按两轮差速高配常规档来算，也就是电位器档位 `type == 0`。四轮差速仍然走同一套 `Diff_Car` 固件，只是轮距、轮径、减速比和 PWM 正负号不同，第 3.4 节会列出。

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
| 2 | 上位机串口帧 | 11 字节，115200 | `300`，`500` |
| 3 | STM32 串口 3 中断 | `robot_control.Vx` / `Vz` | `0.30`，`0.50` |
| 4 | `Drive_Motor()` | 左右轮 `Target` | 左 `0.21775`，右 `0.38225` |
| 5 | 编码器 + PI | 左右 `Output` | 带符号整数，范围 `-16800~16800` |
| 6 | `Set_Pwm()` | TIM8 的 PWM / 电机电压 | 左慢右快，车向左前方走 |

后面每一章都按这张表往下走。

左右轮速度是这样算出来的。两轮差速高配常规档轮距是 `0.329 m`：

```text
轮距 WheelSpacing = 0.329 m
左轮 = Vx - Vz * 轮距 / 2 = 0.30 - 0.50 * 0.329 / 2 = 0.21775 m/s
右轮 = Vx + Vz * 轮距 / 2 = 0.30 + 0.50 * 0.329 / 2 = 0.38225 m/s
```

左转时左轮慢、右轮快，车头向左偏。`linear.y` 即使发了，差速逆解也不会用它。

---

## 3. 主线开始前，下位机必须先具备的条件

这些条件不满足时，后面即使串口帧发对了，电机也不会按这条命令转。

### 3.1 程序入口

文件：[`STM32/USER/main.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/main.c)

```c
int main(void)
{ 
	systemInit(); //Hardware initialization //硬件初始化

	//Create the start task //创建开始任务
	xTaskCreate((TaskFunction_t )start_task,            //Task function   //任务函数
							(const char*    )"start_task",          //Task name       //任务名称
							(uint16_t       )START_STK_SIZE,        //Task stack size //任务堆栈大小
							(void*          )NULL,                  //Arguments passed to the task function //传递给任务函数的参数
							(UBaseType_t    )START_TASK_PRIO,       //Task priority   //任务优先级
							(TaskHandle_t*  )&StartTask_Handler);   //Task handle     //任务句柄    					
	vTaskStartScheduler();  //Enables task scheduling //开启任务调度	
}
```

对应位置：[`main.c` 第 38~50 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/main.c#L38-L50)

`start_task()` 里和主线直接相关的两个任务是：

```c
	xTaskCreate(Balance_task,  "Balance_task",  BALANCE_STK_SIZE,  NULL, BALANCE_TASK_PRIO,  NULL);	//Vehicle motion control task //小车运动控制任务
	xTaskCreate(data_task,     "DATA_task",     DATA_STK_SIZE,     NULL, DATA_TASK_PRIO,     &data_TaskHandle); //Send data to each interface task
```

对应位置：[`main.c` 第 58 行和第 61 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/main.c#L58-L61)

- `Balance_task`：每 10 ms 测一次速度、算一次 PWM。
- `data_task`：每 50 ms 把当前速度从串口 3 发回去。

### 3.2 串口 3 必须先初始化

文件：[`STM32/USER/system.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c)

`systemInit()` 从第 26 行开始。串口 3 的初始化在：

```c
    //串口3初始化，通信波特率115200，串口3为默认用于与ROS端通信的串口
    UART3_Init(115200);
```

对应位置：[`system.c` 第 150~151 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c#L150-L151)

`UART3_Init()` 本身在：

文件：[`STM32/HARDWARE/uartx.c` 第 103~156 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/uartx.c#L103-L156)

关键信息：

- 引脚：`PB10` 发送，`PB11` 接收。定义在 [`uartx.h` 第 72~80 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/uartx.h#L72-L80)。
- 波特率：115200
- 打开接收中断：`USART_IT_RXNE`，见 [`uartx.c` 第 154 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/uartx.c#L154)

开发手册写明：默认控制方式是 ROS，ROS 和底盘走串口 3。板子上给上位机用的那个串口，就是这一路。

同一份 `systemInit()` 还会初始化 PWM 和左右编码器：

```c
		MiniBalance_PWM_Init(16799,0);  //高级定时器TIM8的频率为168M，满PWM为16799，频率=168M/((16799+1)*(0+1))=10k
```

对应位置：[`system.c` 第 108 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c#L108)

```c
    EncoderA_Init();
    EncoderB_Init();
```

对应位置：[`system.c` 第 159~162 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c#L159-L162)

CAN 不是本文主线。上位机也可以用标准帧 `0x181` 下发同样的三轴速度，收到后写成 `robot_control.Vx/Vy/Vz`，后面仍走 `Drive_Motor()`。见 [`can_callback.c` 第 27~35 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/can_callback.c#L27-L35)。

### 3.3 编译目标必须是 Diff_Car，电位器必须选到差速档

`systemInit()` 在 [`system.c` 第 184 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c#L184) 调用 `Robot_Select()`。

文件：[`STM32/CarType/diff_robot_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/diff_robot_init.c)

```c
void Robot_Select(void)
{
	uint16_t TypeNum = 4096/CAR_NUMBER;//根据车型数量,获取ADC采集的分频系数
	
	TypeNum = Get_ADC1_Average(CarMode_Ch,10)/TypeNum;
	
	set_RobotType(TypeNum);//根据板子电位器选择确定不同的车型
```

对应位置：[`diff_robot_init.c` 第 15~21 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/diff_robot_init.c#L15-L21)

`CAR_NUMBER` 在差速编译下是 `9`，见 [`robot_init.h` 第 146 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/Inc/robot_init.h#L146)。电位器读数被分成 9 档，OLED 上能看到当前 TYPE。改完电位器后要重新上电。

开机默认控制模式是 ROS。初始化时：

```c
	p->ControlMode = 1;
```

对应位置：[`balance_task.c` 第 2297 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L2297)

`_ROS_Control` 的值就是 `(1<<0)`，也就是 1。见 [`balance_task.h` 第 88 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/Inc/balance_task.h#L88)。

### 3.4 差速各档的机械参数

文件：[`STM32/CarType/Inc/robot_init.h` 第 144~157 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/Inc/robot_init.h#L144-L157)

```c
	#define   TOP_DIFF_wheelspacing            0.329f //差速车
	#define   FOUR_WHEEL_DIFF_BS_wheelspacing  0.573f //四轮差速摆式悬挂
	#define   FOUR_WHEEL_DIFF_DL_wheelspacing  0.605f //四轮差速独立悬挂

	#define   TOP_DIFF_WheelDiameter        0.125 //两轮差速主动轮直径
	#define   FOUR_WHEEL_DIFF_WheelDiameter 0.254 //四轮差速主动轮直径
```

电位器档位和参数的对应关系在 [`diff_robot_init.c` 第 27~39 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/diff_robot_init.c#L27-L39)：

| 档位 `robot.type` | 底盘 | 轮距 | 减速比 | 轮径 | 电机 |
|---|---|---|---|---|---|
| 0 | 两轮差速高配常规 | 0.329 m | 27 | 0.125 m | MD36 |
| 1 | 两轮差速高配重载 | 0.329 m | 51 | 0.125 m | MD36 |
| 2 | 四轮差速摆式常规 | 0.573 m | 18 | 0.254 m | MD60 |
| 3 | 四轮差速摆式重载 | 0.573 m | 47 | 0.254 m | MD60 |
| 4 | 四轮差速独立常规 | 0.605 m | 18 | 0.254 m | MD60 |
| 5 | 四轮差速独立重载 | 0.605 m | 47 | 0.254 m | MD60 |

本文例子用档位 0。编码器线数都是 `GMR_500`，倍频是 4。

`Robot_Init()` 会把这些数算成后面要用的两个量：

```c
	robot.HardwareParam.Wheel_Circ = tyre_diameter*PI; //轮子周长(PI*D)
	//编码器精度*电机减速比*倍频数 = 电机旋转一圈的编码器读数
	robot.HardwareParam.Encoder_precision = EncoderMultiples * robot.HardwareParam.EncoderAccuracy * robot.HardwareParam.GearRatio;
```

对应位置：[`diff_robot_init.c` 第 69~71 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/diff_robot_init.c#L69-L71)

档位 0 的结果是：

```text
轮周长 Wheel_Circ = 0.125 * π ≈ 0.3927 m
一圈编码器计数 Encoder_precision = 4 * 500 * 27 = 54000
```

默认速度环参数：

```c
#define VEL_KP 300
#define VEL_KI 300
```

对应位置：[`robot_init.h` 第 114~115 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/Inc/robot_init.h#L114-L115)

`systemInit()` 随后用这两个值初始化左右电机的 PI：

```c
	PI_Controller_Init(&PI_MotorA,robot.V_KP,robot.V_KI);
	PI_Controller_Init(&PI_MotorB,robot.V_KP,robot.V_KI);
```

对应位置：[`system.c` 第 193~194 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.c#L193-L194)

### 3.5 上电后要先等自检结束

`CONTROL_DELAY` 定义为 `1000`，见 [`system.h` 第 83 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/USER/system.h#L83)。`Balance_task` 每 10 ms 把 `Time_count` 加 1，所以 1000 次就是 10 秒。

这 10 秒里，串口 3 收到的字节直接丢掉：

```c
        if(SysVal.Time_count<CONTROL_DELAY)
            return 0;
```

对应位置：[`uartx_callback.c` 第 409~410 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c#L409-L410)

10 秒之后，车会以 0.2 m/s 向前走一小段做自检，然后再停住：

```c
        if(CONTROL_DELAY<SysVal.Time_count && SysVal.Time_count<CONTROL_DELAY+200)
        {
            Drive_Motor(0.2f,0,0);//低速前进测试
            robot_mode_check();  //Detection function //检测函数
        }
        else if(CONTROL_DELAY+200<SysVal.Time_count && SysVal.Time_count<CONTROL_DELAY+230)
        {
			robot_check.check_end = 1;
            Drive_Motor(0,0,0); //The stop forward control is completed //检测完成停止前进控制
```

对应位置：[`balance_task.c` 第 63~72 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L63-L72)

真正开始接受控制命令，要等到 `Time_count > CONTROL_DELAY+230`，大约上电后 12.3 秒。见 [`balance_task.c` 第 78 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L78)。

手册里写的“上电后先等约 10 秒，再向前走一小段自检”，对应的就是这段代码。

### 3.6 使能开关、电压和失能

每个控制周期末尾都会检查能不能动：

```c
		robot_control.FlagStop = Turn_Off();
```

对应位置：[`balance_task.c` 第 140 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L140)

`Turn_Off()` 在 [`balance_task.c` 第 1144 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L1144)。下面任一条件成立，就禁止控制：

- 电池电压低于 20 V，且当前不在自动回充。见第 1150 行。
- 使能开关被按下，`EN==0`。见第 1153 行。
- 自检出错。见第 1156 行。
- 软件急停 `SoftWare_Stop==1`。见第 1159 行。
- 已启用的 D50A 驱动保护不正常。见第 1162 行。

允许控制时走 `ResponseControl()`，禁止时走 `UnResponseControl(UN_LOCK)`，把 PWM 清零。见第 147~154 行。

---

## 4. 第 1 站到第 2 站：`/cmd_vel` 变成 11 字节

ROS 侧如果有底盘驱动，它要做的事情很固定：

1. 订阅 `/cmd_vel`。
2. 取出 `linear.x`、`linear.y`、`angular.z`。
3. 各自乘 1000，拆成高字节和低字节。
4. 加上帧头、模式字节、校验和帧尾，从串口发出去。

本例里：

```text
linear.x  = 0.30  →  300  →  0x01 0x2C
linear.y  = 0.00  →    0  →  0x00 0x00
angular.z = 0.50  →  500  →  0x01 0xF4
```

完整 11 字节是：

```text
下标:  0    1    2    3    4    5    6    7    8    9    10
内容: 7B   00   00   01   2C   00   00   01   F4   A3   7D
含义: 帧头 模式 保留  Vx高 Vx低 Vy高 Vy低 Vz高 Vz低 校验 帧尾
```

第 9 字节是前 9 个字节的异或：

```text
7B ^ 00 ^ 00 ^ 01 ^ 2C ^ 00 ^ 00 ^ 01 ^ F4 = A3
```

校验函数在下位机里，算法相同：

文件：[`STM32/BALANCE/data_task.c` 第 60~66 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L60-L66)

```c
uint8_t Check_BCC(const uint8_t *data, uint16_t length) {
    uint8_t bcc = 0;
    for (uint16_t i = 0; i < length; i++) {
        bcc ^= data[i];
    }
    return bcc;
}
```

帧头、帧尾定义在 [`data_task.h` 第 12~13 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/Inc/data_task.h#L12-L13)：

```c
#define FRAME_HEADER      0X7B //Frame_header //帧头
#define FRAME_TAIL        0X7D //Frame_tail   //帧尾
```

第 1 字节为 `0` 表示普通速度命令。第 2 字节在接收速度时没有被读取，上位机按惯例填 `0` 即可。

差速车会使用 `Vx` 和 `Vz`。`Vy` 仍会被解出来，但后面的差速逆解不用它。

---

## 5. 第 2 站到第 3 站：串口 3 把字节还原成速度

### 5.1 接收中断

文件：[`STM32/BALANCE/uartx_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c)

```c
int USART3_IRQHandler(void)
{
    u8 Usart_Receive;

    if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
    {
        Usart_Receive = USART_ReceiveData(USART3);//Read the data //读取数据
		
		//开机10秒前不处理数据
        if(SysVal.Time_count<CONTROL_DELAY)
            return 0;

		//处理机器人串口控制数据
        UartxControll_Callback(USART3,Usart_Receive);
    }
    return 0;
}
```

对应位置：[`uartx_callback.c` 第 399~416 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c#L399-L416)

中断本身不做运动学。它只把每个字节交给 `UartxControll_Callback()`。

### 5.2 凑满 11 字节并校验

`UartxControll_Callback()` 从第 27 行开始。关键判断是：

```c
	if (Count == 11) //Verify the length of the packet //验证数据包的长度
	{
		Count=0; //Prepare for the serial port data to be refill into the array //为串口数据重新填入数组做准备
		if(Receive_Data.buffer[10] == FRAME_TAIL) //Verify the frame tail of the packet //验证数据包的帧尾
		{
			if(Receive_Data.buffer[9] ==Check_BCC(Receive_Data.buffer,9))
			{	
				//串口、CAN控制命令丢失计数清零
				robot_control.command_lostcount = 0;

				if(Receive_Data.buffer[1]==0)
				{
					//根据串口的不同来确定是什么控制方式
					       if(USARTx==USART1) Set_Control_Mode(_USART_Control);
					else if( USARTx==USART3 ) Set_Control_Mode(_ROS_Control);
					
					charger.AllowRecharge = 0;
					robot_control.Vx = XYZ_Target_Speed_transition(Receive_Data.buffer[3],Receive_Data.buffer[4]);
					robot_control.Vy = XYZ_Target_Speed_transition(Receive_Data.buffer[5],Receive_Data.buffer[6]);
					robot_control.Vz = XYZ_Target_Speed_transition(Receive_Data.buffer[7],Receive_Data.buffer[8]);
```

对应位置：[`uartx_callback.c` 第 48~71 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c#L48-L71)

帧尾不对，或者校验不对，这一帧就丢掉，`Vx/Vy/Vz` 保持原值。

串口 3 收到合法速度帧后，控制模式被设成 ROS。之后 `Balance_task` 会直接使用这三个速度，不再走 APP、航模或手柄分支。

### 5.3 高低字节还原成 m/s

```c
static float XYZ_Target_Speed_transition(u8 High,u8 Low)
{
    short transition;

    //将高8位和低8位整合成一个16位的short型数据
    transition=((High<<8)+Low);
    return
        transition/1000+(transition%1000)*0.001; //Unit conversion, mm/s->m/s //单位转换, mm/s->m/s
}
```

对应位置：[`uartx_callback.c` 第 452~463 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c#L452-L463)

本例还原结果：

```text
Vx = 0.30 m/s
Vy = 0.00 m/s
Vz = 0.50 rad/s
```

到这里，第 3 站完成。速度已经进了全局变量，但电机还没转。真正让电机转的是后面每 10 ms 跑一次的 `Balance_task`。

---

## 6. 第 3 站到第 4 站：整车速度拆成左右轮速度

### 6.1 控制任务每 10 ms 取一次命令

文件：[`STM32/BALANCE/balance_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c)

```c
void Balance_task(void *pvParameters)
{
    u32 lastWakeTime = getSysTickCnt();
	
    while(1)
    {
        //此任务以100Hz的频率运行（10ms控制一次）
        vTaskDelayUntil(&lastWakeTime, F2T(BALANCE_TASK_RATE));
```

对应位置：[`balance_task.c` 第 30~38 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L30-L38)

`BALANCE_TASK_RATE` 是 `RATE_100_HZ`，见 [`balance_task.h` 第 10 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/Inc/balance_task.h#L10)。

自检结束后，如果当前不是 APP、航模或 PS2，就直接把三轴速度交给电机：

```c
				else    Drive_Motor(robot_control.Vx,robot_control.Vy,robot_control.Vz);
```

对应位置：[`balance_task.c` 第 120 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L120)

ROS 串口 3 和 CAN 都属于这一支。它们在接收时已经把速度写进 `robot_control`，这里不再做额外换算。

### 6.2 命令丢失保护默认是关的

```c
			if( 0 == SysVal.SecurityLevel )//0为最高安全等级,带有机器人控制命令丢失保护
			{
				robot_control.command_lostcount++;
				if( robot_control.command_lostcount>BALANCE_TASK_RATE )
					robot_control.Vx = 0 , robot_control.Vy = 0 , robot_control.Vz = 0;
			}
```

对应位置：[`balance_task.c` 第 80~87 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L80-L87)

出厂默认安全等级是 1，不是 0：

```c
	p->SecurityLevel = 1; //系统安全等级,默认设置1.不带命令丢失保护
```

对应位置：[`sys.c` 第 72 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/SYSTEM/sys/sys.c#L72)

含义见 [`sys.h` 第 49 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/SYSTEM/sys/sys.h#L49)：等级 1 时，命令丢失后继续按最后一条速度走。只有把安全等级改成 0，超过约 1 秒没收到新命令，才会把速度清零。每收到一帧合法串口命令，`command_lostcount` 都会被清零。

### 6.3 `Drive_Motor()` 先限幅，再平滑

`Drive_Motor()` 从第 880 行开始。

默认最大速度是 3.5 m/s：

```c
	p->limt_max_speed = 3.5f;    //机器人限制最大的运动速度 m/s
```

对应位置：[`balance_task.c` 第 2277 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L2277)

```c
	T_Vx = target_limit_float( T_Vx, -robot_control.limt_max_speed , robot_control.limt_max_speed );
	T_Vy = target_limit_float( T_Vy, -robot_control.limt_max_speed , robot_control.limt_max_speed );
	T_Vz = target_limit_float( T_Vz, -robot_control.limt_max_speed , robot_control.limt_max_speed );
```

对应位置：[`balance_task.c` 第 884~886 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L884-L886)

本例的 `0.30` 和 `0.50` 都小于 3.5，限幅后数值不变。注意 `Vz` 也被同一个上限卡住，所以角速度最大也是 3.5。

然后做平滑。默认每 10 ms 最多变化 `0.02`：

```c
	p->smooth_MotorStep = 0.02f; //机器人电机速度平滑步进值
```

对应位置：[`balance_task.c` 第 2279 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L2279)

```c
		robot_control.smooth_Vx = Vel_SmoothControl(robot_control.smooth_Vx,T_Vx,robot_control.smooth_MotorStep);
		robot_control.smooth_Vy = Vel_SmoothControl(robot_control.smooth_Vy,T_Vy,robot_control.smooth_MotorStep);
		robot_control.smooth_Vz = Vel_SmoothControl(robot_control.smooth_Vz,T_Vz,robot_control.smooth_MotorStep);
```

对应位置：[`balance_task.c` 第 892~899 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L892-L899)

`Vel_SmoothControl()` 在第 2125 行。它每次只向目标靠近一个步进。所以命令刚到时，左右轮目标不会立刻跳到最终值，而是逐步跟上。下面的数值按平滑已经跟上之后的稳态来算。

### 6.4 差速逆解

平滑之后，差速分支调用：

```c
		InverseKinematics_diff(robot_control.smooth_Vx,robot_control.smooth_Vz);
```

对应位置：[`balance_task.c` 第 914 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L914)

函数本身是：

```c
static void InverseKinematics_diff(float Vx,float Vz)
{
	robot.MOTOR_A.Target = Vx - Vz * robot.HardwareParam.WheelSpacing / 2.0f;
	robot.MOTOR_B.Target = Vx + Vz * robot.HardwareParam.WheelSpacing / 2.0f;
}
```

对应位置：[`balance_task.c` 第 789~793 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L789-L793)

这就是差速车的核心公式：

- `MOTOR_A` 是左轮。正的 `Vz` 会让左轮变慢。
- `MOTOR_B` 是右轮。正的 `Vz` 会让右轮变快。
- `Vy` 没有进入这个函数。差速车不能横移。

档位 0、纠偏系数为默认值 50 时：

```text
MOTOR_A.Target = 0.21775 m/s
MOTOR_B.Target = 0.38225 m/s
```

### 6.5 纠偏系数默认不改变结果

```c
	float LeftWheelDiff = wheelCoefficient(robot_control.LineDiffParam,1);
	float RightWheelDiff = wheelCoefficient(robot_control.LineDiffParam,0);
```

对应位置：[`balance_task.c` 第 924~925 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L924-L925)

默认：

```c
	p->LineDiffParam = 50;
```

对应位置：[`balance_task.c` 第 2301 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L2301)

`wheelCoefficient()` 在第 856 行。参数等于 50 时，左右系数都是 `1.0`。随后目标速度再乘这个系数：

```c
		robot.MOTOR_A.Target*=LeftWheelDiff;
		robot.MOTOR_B.Target*=RightWheelDiff;
```

对应位置：[`balance_task.c` 第 933~934 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L933-L934)

所以本例的最终目标仍然是左 `0.21775`、右 `0.38225`。如果车走直线时往一边偏，才需要把 `LineDiffParam` 从 50 调开。

左右轮目标还会再限一次幅，见第 929~930 行。本例两个轮速都远小于 3.5，限幅后不变。

到这里，第 4 站完成。左右轮已经有了各自的目标速度，单位仍是 m/s。

---

## 7. 编码器把实际轮速测回来

PI 不能只看目标，还要看轮子现在到底转多快。这件事每个 10 ms 周期一开始就做：

```c
        Get_Robot_FeedBack();
```

对应位置：[`balance_task.c` 第 46 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L46)

### 7.1 读编码器计数

`Get_Robot_FeedBack()` 从第 1759 行开始。差速车只读 A、B：

```c
    Encoder_A_pr = Read_Encoder(Encoder_A);
    Encoder_B_pr = Read_Encoder(Encoder_B);
```

对应位置：[`balance_task.c` 第 1766~1767 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L1766-L1767)

`Read_Encoder()` 在 [`encoder.c` 第 135 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/encoder.c#L135)。它读出定时器当前计数，然后清零，所以得到的是这 10 ms 里新增加的脉冲数。

编码器接口：

- A：TIM2，引脚 `PA15`、`PB3`。见 [`encoder.h` 第 27~33 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/encoder.h#L27-L33)。
- B：TIM3，引脚 `PA6`、`PA7`。见 [`encoder.h` 第 46~52 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/encoder.h#L46-L52)。

初始化函数分别是 [`encoder.c` 第 83 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/encoder.c#L83) 的 `EncoderA_Init()` 和 [`encoder.c` 第 94 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/encoder.c#L94) 的 `EncoderB_Init()`。

### 7.2 计数换成 m/s

差速分支：

```c
		robot.MOTOR_A.Encoder =   Encoder_A_pr*BALANCE_TASK_RATE/( robot.HardwareParam.Encoder_precision )* robot.HardwareParam.Wheel_Circ / LeftWheelDiff;
		robot.MOTOR_B.Encoder = - Encoder_B_pr*BALANCE_TASK_RATE/( robot.HardwareParam.Encoder_precision )* robot.HardwareParam.Wheel_Circ / RightWheelDiff;	
```

对应位置：[`balance_task.c` 第 1811~1812 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L1811-L1812)

公式可以读成：

```text
轮速 m/s = 这 10 ms 的脉冲数 * 100 / 一圈脉冲数 * 轮周长
```

右轮计数前面有一个负号，用来把安装方向相反的编码器统一成“向前为正”。

档位 0、车以 0.30 m/s 直行时，每个 10 ms 大约应读到：

```text
0.30 / 0.3927 * 54000 / 100 ≈ 413 个脉冲
```

本例左转时：

```text
左轮 0.21775 m/s  →  约 299 个脉冲 / 10 ms
右轮 0.38225 m/s  →  约 526 个脉冲 / 10 ms
```

纠偏系数默认是 1，所以上面的除法不改变结果。

---

## 8. 第 4 站到第 5 站：PI 把速度误差变成 PWM

允许控制时，每个周期都会调用：

```c
			ResponseControl();
```

对应位置：[`balance_task.c` 第 150 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L150)

差速分支：

```c
	robot.MOTOR_A.Output = Incremental_MOTOR(&PI_MotorA,robot.MOTOR_A.Encoder,robot.MOTOR_A.Target);
	robot.MOTOR_B.Output = Incremental_MOTOR(&PI_MotorB,robot.MOTOR_B.Encoder,robot.MOTOR_B.Target);
	
	if( robot.type<=1 )  Set_Pwm( robot.MOTOR_A.Output , robot.MOTOR_B.Output ,0,0,0);//高配差速-MD36电机
	else                 Set_Pwm(-robot.MOTOR_A.Output ,-robot.MOTOR_B.Output ,0,0,0);//顶配差速-MD60电机
```

对应位置：[`balance_task.c` 第 986~990 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L986-L990)

档位 0 和 1 用 MD36，PWM 按正方向送出。档位 2 到 5 用 MD60，送进 `Set_Pwm()` 之前先把两个输出取负，用来匹配电机安装方向。

### 8.1 增量式 PI

```c
static int Incremental_MOTOR(PI_CONTROLLER* p,float current,float target)
{
	//计算偏差
	p->Bias = target - current;
	
	//计算输出
	p->Output += p->kp * ( p->Bias - p->LastBias ) + p->ki * p->Bias;
	
	//输出限幅
	if( p->Output >   FULL_DUTYCYCLE ) p->Output =   FULL_DUTYCYCLE;
	if( p->Output < - FULL_DUTYCYCLE ) p->Output = - FULL_DUTYCYCLE;
	
	//保存本次偏差
	p->LastBias = p->Bias;
	
	//输出
	return p->Output;
}
```

对应位置：[`balance_task.c` 第 233~250 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L233-L250)

默认 `kp = 300`，`ki = 300`。输出被限制在：

```c
#define FULL_DUTYCYCLE 16800
```

对应位置：[`motor.h` 第 9 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h#L9)

所以 `MOTOR_A.Output` 和 `MOTOR_B.Output` 的范围是 `-16800~16800`。正数表示向前，负数表示向后。绝对值越大，PWM 占空比越大。

PI 的具体输出值取决于当前实际轮速，不能只凭目标速度算出一个固定 PWM。调试时要看的是：实际速度 `Encoder` 是否逐渐靠近 `Target`，以及 `Output` 是否随之调整。

---

## 9. 第 5 站到第 6 站：`Set_Pwm()` 写到定时器

```c
static void Set_Pwm(int m_a,int m_b,int m_c,int m_d,int servo)
{
	#if defined AKM_CAR || defined DIFF_CAR
	
		//电机控制
		if( m_a < 0 ) AIN1=1,AIN2=0;
		else          AIN1=0,AIN2=1;
		
		if(SysVal.HardWare_Ver==V1_0)
		{
			if( m_b > 0 ) V1_0_BIN1=1,V1_0_BIN2=0;
			else          V1_0_BIN1=0,V1_0_BIN2=1;
		}
		else if( SysVal.HardWare_Ver>=V1_1 )
		{
			if( m_b > 0 ) BIN1=1,BIN2=0;
			else          BIN1=0,BIN2=1;
		}
		
		PWMA = abs(m_a);
		PWMB = abs(m_b);
```

对应位置：[`balance_task.c` 第 1072~1092 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L1072-L1092)

这里做了两件事：

1. 用方向引脚决定正转还是反转。
2. 用 PWM 绝对值决定转多快。

差速车只用 A、B 两路。C、D 两路在这个分支里不会被写入。

PWM 引脚：

- 电机 A：TIM8 通道 4，`PC9`。见 [`motor.h` 第 23~26 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h#L23-L26)。
- 电机 B：TIM8 通道 3，`PC8`。见 [`motor.h` 第 46~49 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h#L46-L49)。

方向脚：

- A：`PB13`、`PB12`。见 [`motor.h` 第 32~38 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h#L32-L38)。
- B：`PC0`、`PE15`。见 [`motor.h` 第 55~59 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h#L55-L59)。

`MiniBalance_PWM_Init()` 在 [`motor.c` 第 196 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/motor.c#L196)。它把 TIM8 配成 10 kHz PWM。定时器输出经过驱动板后，变成左右电机两端的电压。

本例里左轮目标更小、右轮目标更大，所以稳态时右轮 PWM 会高于左轮，车向左前方走。

如果 `Turn_Off()` 判定不能动，`UnResponseControl()` 会复位 PI，并调用 `Set_Pwm(0,0,0,0,0)`。见 [`balance_task.c` 第 1043~1050 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c#L1043-L1050)。

---

## 10. 上行回传：实际速度怎样回到上位机

电机转起来之后，上位机通常还要知道车现在的实际速度。这条路不驱动电机，但和主线共用同一套左右轮速度。

`data_task` 以 20 Hz 运行：

```c
void data_task(void *pvParameters)
{
	 u32 lastWakeTime = getSysTickCnt();
	
   while(1)
    {	
			//此任务以20Hz的频率运行
			vTaskDelayUntil(&lastWakeTime, F2T(DATA_TASK_RATE));
			data_transition(); 
			Usart1_SendTask();
			Usart3_SendTask();
			CAN1_SendTask();
		}
}
```

对应位置：[`data_task.c` 第 32~47 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L32-L47)

`DATA_TASK_RATE` 是 20 Hz，见 [`data_task.h` 第 8 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/Inc/data_task.h#L8)。

差速车用左右轮实际速度做正解：

```c
		vel = Kinematics_akm_diff(robot.MOTOR_A.Encoder,robot.MOTOR_B.Encoder);
```

对应位置：[`data_task.c` 第 84 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L84)

函数名里虽然带着别的车型字样，差速编译时走的就是左右两轮正解：

```c
static float* Kinematics_akm_diff(float motorA,float motorB)
{
	static float vel[3];
	vel[0] = (motorA + motorB)/2.0f;
	vel[1] = 0;
	vel[2] = (motorB - motorA)/robot.HardwareParam.WheelSpacing;
	
	return vel;
}
```

对应位置：[`data_task.c` 第 321~330 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L321-L330)

本例如果左右轮都已经跟上目标：

```text
Vx = (0.21775 + 0.38225) / 2 = 0.30 m/s
Vy = 0
Vz = (0.38225 - 0.21775) / 0.329 = 0.50 rad/s
```

然后放大 1000 倍，放进 24 字节回传帧，由串口 3 发回去：

```c
	Send_Data.Sensor_Str.Vel.X_speed = vel[0]*1000; //小车x轴速度,扩大1000倍发送
	Send_Data.Sensor_Str.Vel.Y_speed = vel[1]*1000; //小车y轴速度,扩大1000倍发送
	Send_Data.Sensor_Str.Vel.Z_speed = vel[2]*1000; //小车z轴速度,扩大1000倍发送
```

对应位置：[`data_task.c` 第 93~95 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L93-L95)

```c
		uart3_send(Send_Data.buffer[i]);
```

对应位置：[`data_task.c` 第 247~249 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c#L247-L249)

回传帧长度是 24 字节，定义在 [`data_task.h` 第 14 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/Inc/data_task.h#L14)。上位机如果要发布里程计，用的就是这组实际速度，再加上 IMU 数据。

---

## 11. 用本例把整条主线再走一遍

命令：

```text
linear.x = 0.30 m/s
angular.z = 0.50 rad/s
档位 type = 0
轮距 = 0.329 m
```

1. 上位机发出 11 字节：`7B 00 00 01 2C 00 00 01 F4 A3 7D`。
2. 上电约 12.3 秒且自检通过后，`USART3_IRQHandler()` 收下这些字节。
3. 校验通过后：
   - `robot_control.Vx = 0.30`
   - `robot_control.Vz = 0.50`
4. `Balance_task` 调用 `Drive_Motor(0.30, 0.00, 0.50)`。
5. 平滑跟上后，差速逆解得到：
   - 左轮 `MOTOR_A.Target = 0.21775`
   - 右轮 `MOTOR_B.Target = 0.38225`
6. 编码器测回实际轮速，写入 `MOTOR_A.Encoder`、`MOTOR_B.Encoder`。
7. PI 根据误差更新 `MOTOR_A.Output`、`MOTOR_B.Output`。
8. `Set_Pwm()` 把左慢右快的 PWM 写到 TIM8，左右电机转动。
9. `data_task` 再用左右实际轮速反算出约 `0.30 m/s` 和 `0.50 rad/s`，从串口 3 发回。

---

## 12. 其他控制方式停在哪一站

它们不是本文主线，但都会在某一站并进同一条电机闭环。

| 控制方式 | 进入点 | 之后是否还走 Drive_Motor / PI / Set_Pwm |
|---|---|---|
| ROS 串口 3 | `USART3_IRQHandler` 写出 `Vx/Vy/Vz` | 是 |
| 串口 1 | 同一套 11 字节解析，模式记为串口控制 | 是 |
| CAN `0x181` | [`can_callback.c` 第 27~35 行](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/can_callback.c#L27-L35) | 是 |
| 蓝牙 APP | 串口 4，默认 9600 | 是，先由 APP 分支生成速度 |
| PS2 手柄 | `PS2_control()` | 是 |
| 航模遥控 | `Remote_Control()` | 是 |

无论从哪一站进来，差速车最后都要经过 `InverseKinematics_diff()`、左右 PI 和 `Set_Pwm()`。

---

## 13. 建议的阅读顺序

1. [`STM32/BALANCE/uartx_callback.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/uartx_callback.c) 的 `USART3_IRQHandler()` 和 `UartxControll_Callback()`  
   看 11 字节怎样变回 `Vx=0.30`、`Vz=0.50`。
2. [`STM32/CarType/diff_robot_init.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/CarType/diff_robot_init.c) 的 `Robot_Select()`  
   看电位器档位怎样装入轮距、轮径和减速比。
3. [`STM32/BALANCE/balance_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/balance_task.c) 的 `Drive_Motor()` 和 `InverseKinematics_diff()`  
   看怎样得到左 `0.21775`、右 `0.38225`。
4. 同文件的 `Balance_task()`  
   看 10 ms 循环怎样测速、做 PI、调用 `Set_Pwm()`。
5. [`STM32/HARDWARE/encoder.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/encoder.c) 的 `Read_Encoder()`  
   再看 `Get_Robot_FeedBack()` 的差速分支。
6. 同文件 `balance_task.c` 的 `Set_Pwm()`  
   再对照 [`motor.h`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/HARDWARE/Inc/motor.h)，看左右轮 PWM 写到哪个定时器。
7. [`STM32/BALANCE/data_task.c`](https://github.com/1104546057-cloud/12Vrobot/blob/main/R680_Diff/STM32/BALANCE/data_task.c) 的正解函数  
   看实际左右轮速度怎样还原成整车 `Vx` 和 `Vz`。

调试时可以同时盯这几个变量：

```text
robot.type
robot_control.Vx, robot_control.Vz
robot.MOTOR_A.Target, robot.MOTOR_A.Encoder, robot.MOTOR_A.Output
robot.MOTOR_B.Target, robot.MOTOR_B.Encoder, robot.MOTOR_B.Output
```

本例里，档位 0 且平滑已经跟上时，正常应看到：

```text
robot.type = 0
robot_control.Vx ≈ 0.30
robot_control.Vz ≈ 0.50
MOTOR_A.Target ≈ 0.21775
MOTOR_B.Target ≈ 0.38225
随后 MOTOR_A/B.Encoder 逐渐靠近对应 Target
```

如果 `Vx/Vz` 已经对了，但 `Target` 仍是 0，先查上电自检是否结束、使能开关是否打开、电压是否高于 20 V。如果 `Target` 对了但轮子不转，再查 PWM 和驱动板接线。如果轮子转了但左右反了，先核对档位是不是 MD36 的 0/1 档，以及编码器 A/B 有没有插反。

---

## 14. 一句话收束

这辆 R680 差速车的 ROS 主线是：上位机把 `/cmd_vel` 打成 11 字节串口帧，STM32 串口 3 还原成前进速度和角速度，再按左右轮距拆成两个驱动轮的目标速度。编码器测回实际速度，PI 算出 PWM，最后驱动左右电机。左转时左轮慢、右轮快。

整条主线就是：

**`/cmd_vel` → 串口 3 → `Vx` 和 `Vz` → 左右轮目标速度 → PI → PWM → 电机。**
