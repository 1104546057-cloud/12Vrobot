# 12Vrobot

多车型下位机主线源码仓库。每款车单独一个目录，后面新增车型时按同样结构追加即可。

仓库地址：https://github.com/1104546057-cloud/12Vrobot

## 车型目录

| 目录 | 车型 | 主线 |
|---|---|---|
| `M500_4WD/` | M500 四驱轮式车 | ROS `/cmd_vel` → 串口 3 → 四轮速度 → PWM → 电机 |
| `L150Pro_Akm/` | WHEELTEC L150Pro 阿克曼车 | APP / 手柄 → 后轮速度 + 前轮舵机 → 电机 |
| `Tank_Tracked/` | 履带坦克 | ROS `/cmd_vel` → 串口 3 → 左右履带速度 → PWM → 电机 |
| `R680_Diff/` | WHEELTEC R680 差速型 | ROS 串口 3 的 11 字节帧 → 左右轮速度 → PWM → 电机 |
| `S200_4WD/` | WHEELTEC S200 无刷四驱 | ROS UART4 的 11 字节帧 → 四轮 rpm → CAN2 → ZLAC8015D → 轮毂电机 |

后续车型建议继续使用：

```text
<车型目录>/
  STM32/
  ROS1/          # 如果这款车有 ROS 驱动
  ROS2/
  keyboard/
docs/
  <车型目录>/主线详解.md
```

## 文档

| 文档 | 说明 |
|---|---|
| [`docs/M500_4WD/cmd_vel到电机主线详解.md`](docs/M500_4WD/cmd_vel到电机主线详解.md) | M500 从 `/cmd_vel` 到电机 |
| [`docs/L150Pro_Akm/控制到电机主线详解.md`](docs/L150Pro_Akm/控制到电机主线详解.md) | L150Pro 阿克曼从控制指令到电机和舵机 |
| [`docs/Tank_Tracked/cmd_vel到电机主线详解.md`](docs/Tank_Tracked/cmd_vel到电机主线详解.md) | 履带坦克从 `/cmd_vel` 到左右电机 |
| [`docs/R680_Diff/cmd_vel到电机主线详解.md`](docs/R680_Diff/cmd_vel到电机主线详解.md) | R680 差速型从串口速度指令到左右电机 |
| [`docs/S200_4WD/cmd_vel到电机主线详解.md`](docs/S200_4WD/cmd_vel到电机主线详解.md) | S200 四驱从串口速度指令到四个轮毂电机 |

## M500_4WD

| 目录 | 内容 |
|---|---|
| `M500_4WD/STM32/` | STM32F407 蓝牙/ROS 固件主线源码 |
| `M500_4WD/ROS1/` | ROS1 底盘驱动 |
| `M500_4WD/ROS2/` | ROS2 底盘驱动 |
| `M500_4WD/keyboard/` | 发布 `/cmd_vel` 的键盘节点 |

## L150Pro_Akm

| 目录 | 内容 |
|---|---|
| `L150Pro_Akm/STM32/` | C30D V2.0 霍尔编码器固件主线源码 |

这套 L150Pro 资料包里的 V2.0 固件以 APP、手柄、雷达和巡线为主。串口 1 的 ROS 接收中断目前只读数据、不解析速度帧。

## Tank_Tracked

| 目录 | 内容 |
|---|---|
| `Tank_Tracked/STM32/` | 多车型蓝牙/ROS 固件主线源码，履带档使用 `T800S_PRO` 参数 |
| `Tank_Tracked/ROS1/` | ROS1 底盘驱动 |
| `Tank_Tracked/ROS2/` | ROS2 底盘驱动，含 `tank.launch.py` |
| `Tank_Tracked/keyboard/` | 发布 `/cmd_vel` 的键盘节点 |

资料目录 `坦克小车开发手册` 里有手册、协议和 ROS 驱动包，没有单独的 STM32 工程。上传的 STM32 源码来自本机 `stm32_F407VET6_6250_bluetooth`。使用时电位器要拨到履带档，`Car_Mode == 5`。

## R680_Diff

| 目录 | 内容 |
|---|---|
| `R680_Diff/STM32/` | C50C 默认源码 `WHEELTEC_C50X_2026.11.04` 的差速主线文件，编译目标为 `Diff_Car` |

资料目录 `2.WHEELTEC R680 ROS大型科研机器人系列底盘资料` 里有手册和 STM32 源码，没有单独的 ROS 底盘驱动包。本文按差速型编写。两轮差速高配常规档是电位器 `type == 0`。

## S200_4WD

| 目录 | 内容 |
|---|---|
| `S200_4WD/STM32/` | C63A 源码 `S系列机器人C63A_2026.01.27` 的 S200 主线文件 |

资料目录 `2.WHEELTEC S系列 T系列 ROS大型科研机器人运动底盘资料` 里有手册和 STM32 源码，没有单独的 ROS 底盘驱动包。S200 是 8 寸轮毂电机四驱，电位器档位对应枚举 `S200`，OLED 应显示 `S200`。ROS 串口是 UART4，电机驱动走 CAN2 上的两块 ZLAC8015D。
