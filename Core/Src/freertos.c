/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "main.h"
#include "stm32f1xx_hal.h"
#include "esp8266.h"
#include <string.h> // 为了识别 strstr
#include <stdlib.h> // 为了识别 atof
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DEBUG_PID_UART 0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart1;
extern uint8_t Read_DHT11(uint8_t *data);
extern void Motor_Control(int speed);
extern float PID_Compute(PID_TypeDef *pid, float current_val);
extern float Current_Temperature;
extern int Motor_PWM_Duty;
PID_TypeDef motor_pid;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for DHT11Task */
osThreadId_t DHT11TaskHandle;
const osThreadAttr_t DHT11Task_attributes = {
  .name = "DHT11Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for MotorTask */
osThreadId_t MotorTaskHandle;
const osThreadAttr_t MotorTask_attributes = {
  .name = "MotorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MQTT_Trans_Task */
osThreadId_t MQTT_Trans_TaskHandle;
const osThreadAttr_t MQTT_Trans_Task_attributes = {
  .name = "MQTT_Trans_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal1,
};
/* Definitions for TempHumQueue */
osMessageQueueId_t TempHumQueueHandle;
const osMessageQueueAttr_t TempHumQueue_attributes = {
  .name = "TempHumQueue"
};
/* Definitions for myMutex01 */
osMutexId_t myMutex01Handle;
const osMutexAttr_t myMutex01_attributes = {
  .name = "myMutex01"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void DHT11_Task(void *argument);
void StartMotorTask(void *argument);
void StartMQTTTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of myMutex01 */
  myMutex01Handle = osMutexNew(&myMutex01_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of TempHumQueue */
  TempHumQueueHandle = osMessageQueueNew (5, 5, &TempHumQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of DHT11Task */
  DHT11TaskHandle = osThreadNew(DHT11_Task, NULL, &DHT11Task_attributes);

  /* creation of MotorTask */
  MotorTaskHandle = osThreadNew(StartMotorTask, NULL, &MotorTask_attributes);

  /* creation of MQTT_Trans_Task */
  MQTT_Trans_TaskHandle = osThreadNew(StartMQTTTask, NULL, &MQTT_Trans_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    
    // 这里的延时决定了你监控系统的采样频率
    osDelay(500);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_DHT11_Task */
/**
* @brief Function implementing the DHT11Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_DHT11_Task */
void DHT11_Task(void *argument)
{
  /* USER CODE BEGIN DHT11_Task */
  uint8_t dht_data[5];
  //char msg[64];
    
  for(;;)
  {
    if(Read_DHT11(dht_data) == 0) // 读取成功
    {
        // A. 串口打印调试信息
        //int len = sprintf(msg, "Temp: %d, Hum: %d\r\n", dht_data[2], dht_data[0]);
        //HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);

        // B. 【新增】发送 5 字节数据到队列
        // 参数依次是：队列句柄, 数据来源, 优先级, 等待时间
        osMessageQueuePut(TempHumQueueHandle, dht_data, 0, 0);
    }
    
    osDelay(2000); // 传感器采样周期
  }
  /* USER CODE END DHT11_Task */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the MotorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  osStatus_t status;
  uint8_t rev_data[4] = {0}; 
  float current_temp = 0.0f;
  float new_pwm = 0.0f;
  
  // 1. 【核心修改】不要用 extern！直接在这里定义它的结构体实体
  
  // 引入你定义在别处的全局变量
  extern float Current_Temperature;
  extern int Motor_PWM_Duty;
  // 引入你在 CubeMX 里刚刚生成的互斥锁句柄
  extern osMutexId_t myMutex01Handle;
  
#if DEBUG_PID_UART
  char debug_buf[64]; 
  int debug_len;
#endif

  motor_pid.target_val = 30.0f;
  motor_pid.kp = 10.0f;
  motor_pid.ki = 0.5f;
  motor_pid.kd = 0.1f;
  motor_pid.error = 0.0f;
  motor_pid.last_error = 0.0f;
  motor_pid.prev_error = 0.0f;
  motor_pid.output = 0.0f;

  // 2. 💡【特别提醒】在这里放你原本的 PID 初始化函数！
  // 比如类似这样的：PID_Init(&motor_pid, 10.0, 0.5, 0.1); // 填入你自己的 PID 参数
  

  /* ----------------- 稳健的电赛 PID 控制死循环 ----------------- */
  for(;;)
  {
    // 从消息队列获取温湿度数据
    status = osMessageQueueGet(TempHumQueueHandle, rev_data, NULL, 0);
    if (status == osOK) {
        current_temp = (float)rev_data[2]; 
    }

    // 🏎️ 电赛最核心的控制时序：完全无锁，不受任何一丝延迟干扰！
    new_pwm = PID_Compute(&motor_pid, current_temp);
    Motor_Control(new_pwm);
    Current_Temperature = current_temp;
    Motor_PWM_Duty = (int)new_pwm;

    // 📊 仅在需要使用串口刷调参日志时，才引入互斥锁排队
#if DEBUG_PID_UART
    debug_len = sprintf(debug_buf, "PID_Log:%.1f,%.1f\r\n", current_temp, new_pwm);
    if (debug_len > 0) 
    {
        if (osMutexAcquire(myMutex01Handle, 20) == osOK)
        {
            HAL_UART_Transmit(&huart1, (uint8_t*)debug_buf, debug_len, 50);
            osMutexRelease(myMutex01Handle);
        }
    }

#endif
    osDelay(100); // 稳稳的 100ms 物理控制周期
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartMQTTTask */
/**
* @brief Function implementing the MQTT_Trans_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMQTTTask */
void StartMQTTTask(void *argument)
{
  /* USER CODE BEGIN StartMQTTTask */
  char json_payload[128];
  
  // 引入底层中断接收缓冲区和标志位
  extern uint8_t ESP8266_RxDmaBuf[128];
  extern uint8_t ESP8266_RxBuf[128];
  extern uint8_t ESP8266_FrameReady;
  extern volatile uint32_t ESP8266_RxEventCount;
  extern volatile uint32_t ESP8266_MqttRecvCount;
  
  // 引入互斥锁和发送接口
  extern osMutexId_t myMutex01Handle;
  extern int ESP8266_MQTT_PublishRAW(const char* topic, const char* json_data);
  extern PID_TypeDef motor_pid; // 引入全局 PID 结构体
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, ESP8266_RxDmaBuf, 128);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  // 记录上一次发送的时间戳，用来做“非阻塞”的5秒定时上报
  uint32_t tick_last_pub = osKernelGetTickCount(); 

  // 1-4. 连网配置
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+RST\r\n", 8, 100);
  osDelay(4000); 
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT\r\n", 4, 100);
  osDelay(1000);
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+CWMODE=1\r\n", 13, 100);
  osDelay(1000);
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+CWJAP=\"test1234\",\"12345678\"\r\n", 32, 100);
  osDelay(12000); 
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+MQTTUSERCFG=0,1,\"ESP8266_zlh_stm32\",\"\",\"\",0,0,\"\"\r\n", 53, 100);
  osDelay(2000);
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+MQTTCONN=0,\"broker.emqx.io\",1883,0\r\n", 39, 100);
  osDelay(4000); 

  // 🎯 5. 优雅订阅控制主题
  HAL_UART_Transmit(&huart1, (uint8_t*)"AT+MQTTSUB=0,\"GDOU/Student/zlh/control\",1\r\n", 43, 100);
  osDelay(2000);
  ESP8266_FrameReady = 0;

  /* ----------------- 异步并行控制死循环 ----------------- */
  for(;;)
  {
    // 🔍 【核心控制】高频检查是否有网络下发命令 (周期 20ms，极速响应)
    if (ESP8266_FrameReady == 1)
    {
        // 1. 判断是否是合法的 MQTT 下发报文
        if (strstr((char*)ESP8266_RxBuf, "+MQTTSUBRECV") != NULL)
        {
            // 2. 寻找指令关键字（比如下发的是 {"target":35.2}）
            char *p = strstr((char*)ESP8266_RxBuf, "\"target\"");
            if (p != NULL) {
                p = strchr(p, ':');
            }
            if (p != NULL)
            {
                p += 1; // 跳过 "target": 这9个字符，直接指向数值
                float new_target = atof(p); // 转换为浮点数
                
                // 3. 🎯【闭环修改】改写 PID 控制目标！
                motor_pid.target_val = new_target; 
                
                // 4. 📊【方便观察】打印极具辨识度的修改成功日志到你的串口助手上
                char notice_buf[128];
                sprintf(notice_buf, "{""ok"":1,""target"":%.2f}", new_target);
                ESP8266_MQTT_PublishRAW("GDOU/Student/zlh/ack", notice_buf);
            }
        }
        
        // 解析完了，一定要手动清除标志位，等待下一帧
        ESP8266_FrameReady = 0;
    }

    // ⏳ 【非阻塞定时器】每 5000ms 执行一次定时上报数据，不干扰上面的高频网络接收
    if ((osKernelGetTickCount() - tick_last_pub) >= 5000)
    {
        sprintf(json_payload, "{\"temp\":%d,\"motor\":%d,\"rx\":%lu,\"subrx\":%lu}",
                (int)Current_Temperature,
                Motor_PWM_Duty,
                (unsigned long)ESP8266_RxEventCount,
                (unsigned long)ESP8266_MqttRecvCount);
        ESP8266_MQTT_PublishRAW("GDOU/Student/zlh", json_payload);
        
        tick_last_pub = osKernelGetTickCount(); // 更新上报时间戳
    }

    osDelay(20); // 20ms 极高吞吐率循环轮询
  }
  /* USER CODE END StartMQTTTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

