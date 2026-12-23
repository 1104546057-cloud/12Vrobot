# 12Vrobot

多车型下位机主线源码仓库。每款车单独一个目录，后面新增车型时按同样结构追加即可。

仓库地址：https://github.com/1104546057-cloud/12Vrobot

## 车型目录

| 目录 | 车型 | 主线 |
|---|---|---|
| `M500_4WD/` | M500 四驱轮式车 | ROS `/cmd_vel` → 串口 3 → 四轮速度 → PWM → 电机 |
| `L150Pro_Akm/` | WHEELTEC L150Pro 阿克曼车 | APP / 手柄 → 后轮速度 + 前轮舵机 → 电机 |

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
