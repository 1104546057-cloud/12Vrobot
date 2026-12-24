#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "lift_column_task.h"

//串口控制互斥锁
static uint8_t serial_control_lock = 0;
static uint32_t serial_control_tick = 0;

//串口接收完成回调函数
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	extern uint8_t BlueToothBuffer;
	extern uint8_t rosbuffer;
	extern uint8_t usart1_buffer;
	extern uint8_t rs485_buffer;
	
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	
	//蓝牙使用的串口
	if( huart == &huart2 )
	{
		/* APP写入指令 */
		extern QueueHandle_t g_xQueueBlueTooth;
		
		//中断写队列必须做非空判断,以防开机瞬间被写入导致异常
		if( g_xQueueBlueTooth!=NULL )
			xQueueSendFromISR(g_xQueueBlueTooth,&BlueToothBuffer,&xHigherPriorityTaskWoken);
		
		HAL_UART_Receive_IT(&huart2,&BlueToothBuffer,1);
	}
	
	//ROS使用的串口
	else if( huart == &huart4 )
	{
		extern QueueHandle_t g_xQueueROSserial;
		
		//数值1为最高优先级互斥锁
		serial_control_lock = 1;
		
		if( g_xQueueROSserial!=NULL )
		{
			xQueueSendFromISR(g_xQueueROSserial,&rosbuffer,&xHigherPriorityTaskWoken);
			serial_control_tick = xTaskGetTickCountFromISR();
		}
			
		HAL_UART_Receive_IT(&huart4,&rosbuffer,1);
	}
	
	//串口1接收缓冲区
	else if( huart == &huart1 )
	{
		extern QueueHandle_t g_xQueueROSserial;
		
		//带优先级的互斥锁判断,避免多个串口同时写1个队列
		// 2为人为规定的优先级,数值越低优先级越高
		if( 2 <= serial_control_lock )
		{
			serial_control_lock=2;
			if( g_xQueueROSserial!=NULL )
			{
				xQueueSendFromISR(g_xQueueROSserial,&usart1_buffer,&xHigherPriorityTaskWoken);
				serial_control_tick = xTaskGetTickCountFromISR();
			}
		}
		else
		{
			if((xTaskGetTickCountFromISR() - serial_control_tick) > 2000)
				serial_control_lock = 2;
		}

		HAL_UART_Receive_IT(&huart1,&usart1_buffer,1);
	}
	
	//485接收缓冲区
	else if( huart == &huart3 )
	{
		//立柱RS485数据接收(立柱任务仅S600创建,其他车型此函数不处理数据)
		LiftColumn_RxByteFromISR(rs485_buffer,&xHigherPriorityTaskWoken);
		HAL_UART_Receive_IT(&huart3,&rs485_buffer,1);
	}
	
	//根据具体情况发起调度
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

//串口错误回调
//RS485(串口3)线上有干扰或接收溢出时,HAL库会停止串口3的中断接收且不会自动恢复,
//导致立柱应答全部超时. 此处在出错后清除错误标志并重新开启接收.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	extern uint8_t rs485_buffer;
	
	if( huart == &huart3 )
	{
		//接收已被HAL终止(溢出错误)时: 清除错误标志(读SR后读DR)并重新开启接收
		//噪声、帧错误等非阻塞错误时接收仍在进行,无需处理
		if( huart->RxState == HAL_UART_STATE_READY )
		{
			__HAL_UART_CLEAR_PEFLAG(huart);
			HAL_UART_Receive_IT(&huart3,&rs485_buffer,1);
		}
	}
}
