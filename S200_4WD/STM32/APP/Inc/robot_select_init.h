/**
 * @file    robot_select_init.h
 * @brief   车型选择与机器人参数定义
 *
 * @details
 *  - 车型由板载电位器决定: 上电时 Robot_Select() 读取电位器ADC值, 按 4095/(Number_of_CAR-1) 分段,
 *    得到的序号即 CAR_MODE 枚举值, 再按车型初始化轮距、轴距、轮子周长、电机类型和驱动器数量.
 *  - 长度单位均为米(m), 速度单位为 m/s, 角速度单位为 rad/s.
 */
#ifndef __ROBOT_SELECT_INIT_H
#define __ROBOT_SELECT_INIT_H

#include <stdint.h>

#define PI  3.14159265358979f

//电机(轮子)型号
enum{
	SingleAxis_5inch = 0,  //5寸单出轴电机,适配型号S100
	DoubleAxis_5inch ,     //5寸双出轴电机,适配型号S300Mini(S150)
	SingleAxis_8inch ,     //8寸单出轴电机,适配型号S200、S200户外版本(S200_OUTDOOR)、S260
	DoubleAxis_8inch ,     //8寸双出轴电机,适配型号S300、S600
};

//机器人硬件参数,由 Robot_Select() 根据车型初始化
typedef struct{
	uint8_t CarType;     //车型,取值见 CAR_MODE 枚举
	uint8_t driveCounts; //驱动器的数量(每个驱动器带2个电机)
	uint8_t wheeltype;   //轮子的型号：5寸单出轴、5寸双出轴、8寸单出轴、8寸双出轴
	float WheelSpacing; //轮距,单位m(差速车为左右轮间距,四驱/六轮车为半轮距)
	float AxleSpacing;  //轴距,单位m(四驱/六轮车为半轴距,差速车为0)
	float WheelPerimeter;//轮子周长,单位m(轮径*PI)
}RobotParmentType_t;

/* ==================== 各车型尺寸参数,单位m ==================== */
//S300轮距、轮径
#define S300_Wheelspacing 0.398
#define S300_Diameter 0.20

//S600轮距、轮径,底盘与S300相同
#define S600_Wheelspacing S300_Wheelspacing
#define S600_Diameter S300_Diameter

//S600整车最大线速度限制,单位m/s(对X、Y轴速度生效,所有控制来源都会被限制,见 Drive_Motor)
#define S600_MAX_LINEAR_SPEED 1.0f

//S150轮距、轮径
#define S150_Wheelspacing 0.26
#define S150_Diameter 0.13

//S100轮距、轮径
#define S100_Wheelspacing 0.2272f
#define S100_Diameter 0.13

//S200轮距、轮径
#define S200_Wheelspacing 0.23 //半轮距
#define S200_axlespacing  0.15//半轴距
#define S200_Diameter 0.205

//S200户外版轮距、轮径
#define S200_OUTDOOR_Wheelspacing 0.23 //半轮距
#define S200_OUTDOOR_axlespacing  0.15//半轴距
#define S200_OUTDOOR_Diameter 0.205

//S260轮距、轮径
#define S260_Wheelspacing 0.29  //半轮距

//S260轴距不是真正意义上的轴距,需要根据imu的数据来联合调试到一个合适的值
#define S260_axlespacing  0.08  //半轴距
#define S260_Diameter 0.205

//车型枚举
//注意: 枚举序号与电位器档位一一对应(0~6),请勿随意调整顺序或在中间插入新车型,
//      增加车型会改变 Number_of_CAR, 导致所有车型的电位器档位整体偏移.
enum CAR_MODE{
	S300,         //0: S300 两轮差速
	S200,         //1: S200 四驱
	S200_OUTDOOR, //2: S200户外版
	S300Mini,     //3: S300 Mini(S150) 两轮差速
	S100,         //4: S100 两轮差速
	S260,         //5: S260 六轮
	S600,         //6: S600立柱车,底盘参数同S300
	Number_of_CAR //车型总数,用于电位器分段计算
};

//机器人硬件参数
extern RobotParmentType_t RobotHardWareParam;

//车轮变量,包含车轮目标速度和车轮实际速度
typedef struct{
	float target;   //车轮目标值(运动学逆解后已转换为电机转速 rpm,用于下发给驱动器)
	float feedback; //车轮实际线速度,单位m/s(由驱动器CAN反馈计算得到)
}RobotMotorType_t;

//机器人控制参数
typedef struct{
	uint8_t en_flag;         //小车全局使能标志位,1使能可控制 0失能禁止控制
	uint32_t ErrNum ;        //小车报错码
	short defalutSpeed;     //小车默认遥控速度,单位mm/s
	uint8_t Enkeystate;      //小车硬件使能开关的状态,1开关弹起 0开关按下
	float Vol;              //小车电池电压
	uint8_t DriveErrRecovery;//小车请求清除驱动报错,设置1请求清除驱动器的报错,此位会自动置0,
	uint8_t ChargeMode;      //自动回充模式, 1开启自动回充,0关闭自动回充
	uint8_t SecurityLevel;   //安全等级 0:若小车没有持续收到目标速度,则会主动停止 1:小车将保持最后一次的目标速度响应
	uint8_t EmergencyMode;   //应急模式,此位为1时,非电机无法驱动的报错,都可以强行控制小车,以应对在室外突发情况.若存在还可驱动的电机,也能拖动无法驱动的电机行驶
	uint8_t softwareEnflag;  //软件急停标志位,设1可使小车进入急停状态
	uint8_t RangerAvoidEN;   //超声波避障使能位,1使能超声波避障 0关闭
	uint32_t LineDiffParam;  //机器人纠偏系数，0-100可调整
	uint8_t ImuAssistedFlag; //imu辅助小车走直线标志位. 0无赋值,设置1时,小车被控制时,将通过imu的数据辅助小车走直线
	uint8_t DebugLevel;      //小车报错调试等级. 0正常控制, 置1时小车将通过串口1、蓝牙串口汇报错误信息
	uint8_t LedTickState;    //小车板载LED提示状态
	uint8_t LowPowerFlag;    //小车电量低标志位

	uint8_t ParkingMode;     //私有变量,小车驻车模式标志位（用户勿操作）

	//机器人车轮目标值与反馈值
	RobotMotorType_t MotorA;  //车轮的目标速度和反馈速度存放于此
	RobotMotorType_t MotorB;
	RobotMotorType_t MotorC;
	RobotMotorType_t MotorD;
	RobotMotorType_t MotorE;
	RobotMotorType_t MotorF;

	//机器人三轴实际速度存放于此,由运动学正解获得
	float feedbackVx; //X轴(前后)速度,单位m/s
	float feedbackVy; //Y轴(左右)速度,单位m/s
	float feedbackVz; //Z轴(旋转)角速度,单位rad/s

}RobotControlParmentType_t;

//根据电位器选择车型并初始化硬件参数,上电时在 main() 中调用一次
void Robot_Select(void);

//机器人控制参数
extern RobotControlParmentType_t RobotControlParam;

#endif
