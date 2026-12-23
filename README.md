# 12Vrobot

M500 四驱轮式小车：从 ROS `/cmd_vel` 到电机这条主线用到的源码。

仓库地址：https://github.com/1104546057-cloud/12Vrobot

## 目录

| 目录 | 内容 |
|---|---|
| `STM32/` | 下位机 STM32F407 蓝牙/ROS 固件中，主线相关源码 |
| `ROS1/` | ROS1 底盘驱动 `dlrobot_robot` |
| `ROS2/` | ROS2 底盘驱动 `turn_on_dlrobot_robot` |
| `keyboard/` | 发布 `/cmd_vel` 的键盘遥控节点 |

## STM32

| 文件 | 作用 |
|---|---|
| `STM32/USER/main.c` | 程序入口，创建控制任务 |
| `STM32/BALANCE/system.c` / `system.h` | 初始化、`Move_X/Y/Z`、PI 参数、电机结构体 |
| `STM32/BALANCE/robot_select_init.c` / `.h` | 电位器选车型，M500 四驱参数和方向宏 |
| `STM32/BALANCE/balance.c` / `balance.h` | 10 ms 控制循环、四驱逆解、PI、PWM 输出 |
| `STM32/HARDWARE/usartx.c` / `usartx.h` | 串口 3 收 ROS 帧、回传实际速度 |
| `STM32/HARDWARE/encoder.c` / `encoder.h` | 读四个编码器脉冲 |
| `STM32/HARDWARE/motor.c` / `motor.h` | PWM 定时器初始化和引脚宏 |
| `STM32/HARDWARE/MPU6050/MPU6050.c` / `mpu6050.h` | 开机约 10 秒锁住电机 |

## ROS

| 文件 | 作用 |
|---|---|
| `ROS1/src/dlrobot_robot.cpp` | 订阅 `/cmd_vel`，打包 11 字节串口帧 |
| `ROS1/include/dlrobot_robot.h` | 帧头 `0x7B`、帧尾 `0x7D` |
| `ROS1/launch/base_serial.launch` | 启动底盘驱动 |
| `ROS1/scripts/dlrobot_udev.sh` | 串口别名 |
| `ROS2/src/dlrobot_robot.cpp` | ROS2 侧对应回调和串口 |
| `keyboard/ros1/scripts/turtlebot_teleop_key.py` | ROS1 键盘发布速度 |
| `keyboard/ros1/launch/keyboard_teleop.launch` | ROS1 键盘启动 |
| `keyboard/ros2/dlrobot_keyboard.py` | ROS2 键盘发布 `cmd_vel` |
