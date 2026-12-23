#ifndef __USRATX_H
#define __USRATX_H 

#include "stdio.h"
#include "sys.h"
#include "system.h"
#include "robot_select_init.h"

#define DATA_STK_SIZE   512 
#define DATA_TASK_PRIO  4

#define RC_TASK_PRIO		5     //任务优先级
#define RC_STK_SIZE 		256   //任务堆栈大小

#define FRAME_HEADER 0X7B //发送数据的帧头
#define FRAME_TAIL 0X7D //发送数据的帧头

#define SEND_DATA_SIZE 24
#define RECEIVE_DATA_SIZE 11


#define UART5_RX_EN    PDout(7) = 1,PDout(4) = 0

#define UART5_TX_EN    PDout(7) = 0,PDout(4) = 1



//#pragma pack(1)
/*****用于存放陀螺仪加速度计三轴数据结构体*****/
typedef struct __Mpu6050_Data_ 
{
	short X_data; //2 bytes //2个字节
	short Y_data; //2 bytes //2个字节
	short Z_data; //2 bytes //2个字节
}Mpu6050_Data;

/*******The structure of the serial port sending data************/
/*******串口发送数据的结构体*************************************/
typedef struct _SEND_DATA_  
{
	unsigned char buffer[SEND_DATA_SIZE];
	struct _Sensor_Str_
	{
		unsigned char Frame_Header; //1个字节
		short X_speed;	            //2 bytes //2个字节
		short Y_speed;              //2 bytes //2个字节
		short Z_speed;              //2 bytes //2个字节
		short Power_Voltage;        //2 bytes //2个字节
		Mpu6050_Data Accelerometer; //6 bytes //6个字节
		Mpu6050_Data Gyroscope;     //6 bytes //6个字节	
		unsigned char Frame_Tail;  //1个字节
	}Sensor_Str;
}SEND_DATA;

typedef struct _RECEIVE_DATA_  
{
	unsigned char buffer[RECEIVE_DATA_SIZE];
	struct _Control_Str_
	{
		unsigned char Frame_Header; //1 bytes //1个字节
		float X_speed;	            //4 bytes //4个字节
		float Y_speed;              //4 bytes //4个字节
		float Z_speed;              //4 bytes //4个字节
		unsigned char Frame_Tail;   //1 bytes //1个字节
	}Control_Str;
}RECEIVE_DATA;



//#pragma pack(4)

void data_task(void *pvParameters);
void RC_task(void *pvParameters);
void data_transition(void);
void USART1_SEND(void);
void USART3_SEND(void);
void USART5_SEND(void);

void CAN_SEND(void);
void uart1_init(u32 bound);
void uart2_init(u32 bound);
void uart3_init(u32 bound);
void uart5_init(u32 bound);
void uart5_en_gpio_init(void);

int USART1_IRQHandler(void);
int USART2_IRQHandler(void);
int USART3_IRQHandler(void);
int UART5_IRQHandler(void);

float Vz_to_Akm_Angle(float Vx, float Vz);
float XYZ_Target_Speed_transition(u8 High,u8 Low);
void usart1_send(u8 data);
void usart2_send(u8 data);
void usart3_send(u8 data);
void usart5_send(u8 data);
void putstr(const char *str);
u8 Check_Sum(unsigned char Count_Number,unsigned char Mode);
void UART5_PutStr(char *str);
void BusServoCtrl(int id,int pos,int time);
int  Parse_String_Cmd( char *str);
void BusServoGetPos(void);
void ServoDataParse(char *str);
extern u8 flag_uart5_rev;
void store_char( u8 c );


#endif

