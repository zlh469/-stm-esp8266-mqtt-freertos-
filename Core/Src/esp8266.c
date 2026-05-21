#include "esp8266.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* 如果是 CMSIS-RTOS V2 (CubeMX默认)，引入 cmsis_os2.h */
#include "cmsis_os2.h"
/* 如果是原生 FreeRTOS，引入下面两个 */
 #include "FreeRTOS.h"
 #include "task.h"

char uart_tx_buf[256];   // 用于 sprintf 拼接 AT 指令的缓冲区

// 外部声明你 PID 任务传过来的全局变量快照
extern int g_pid_temp;   // 当前温度
extern int g_pid_motor;  // 电机控制输出/湿度

/**
 * @brief  底层串口发送封装
 */
void ESP8266_SendCmd(char *cmd) {
    // 换成你实际连接 ESP8266 的串口，假设是 huart1
    HAL_UART_Transmit(&huart1, (uint8_t*)cmd, strlen(cmd), 500);
}

/**
 * @brief  ESP8266 MQTT 独立控制任务
 * @note   在 RTOS 启动时创建此任务，优先级建议设为 osPriorityNormal
 */
void Start_ESP8266_MQTT_Task(void *argument) {
    
    printf("RTOS ESP8266 任务已启动...\r\n");
    
    /* ----------------- STEP 0: 硬件复位 ----------------- */
    ESP8266_SendCmd("AT+RST\r\n");
    // 主动深度休眠 4 秒，不占 CPU，让模块安心重启闪蓝灯
    vTaskDelay(pdMS_TO_TICKS(4000)); 
    
    /* ----------------- STEP 1: 握手测试 ----------------- */
    ESP8266_SendCmd("AT\r\n");
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    /* ----------------- STEP 2: 设置 Station 模式 ----------------- */
    ESP8266_SendCmd("AT+CWMODE=1\r\n");
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    /* ----------------- STEP 3: 连接你今天刚测通的新WiFi ----------------- */
    // 锁死你今天测试成功的新密码 12345678！
    ESP8266_SendCmd("AT+CWJAP=\"test1234\",\"12345678\"\r\n");
    // 主动深度休眠 15 秒，期间 PID 任务和电机控制可以完美高频运行，互不干扰
    vTaskDelay(pdMS_TO_TICKS(15000)); 
    
    /* ----------------- STEP 4: 配置 MQTT 匿名客户端 ----------------- */
    // 使用我们今天在公共服务器上测通的匿名 ID "ESP8266_Dev"
    ESP8266_SendCmd("AT+MQTTUSERCFG=0,1,\"ESP8266_Dev\",\"\",\"\",0,0,\"\"\r\n");
    vTaskDelay(pdMS_TO_TICKS(2000));
    
    /* ----------------- STEP 5: 连接 EMQX 公共测试服务器 ----------------- */
    ESP8266_SendCmd("AT+MQTTCONN=0,\"broker.emqx.io\",1883,0\r\n");
    vTaskDelay(pdMS_TO_TICKS(4000));
    
    /* ----------------- STEP 6: 循环网络上报业务 ----------------- */
    while(1) {
        // 每隔 5 秒钟，自动抓取最新的 PID 变量快照上报云端
        sprintf(uart_tx_buf, "AT+MQTTPUB=0,\"GDOU/Student/zlh\",\"{'temp':%d,'motor':%d}\",0,0\r\n", g_pid_temp, g_pid_motor);
        ESP8266_SendCmd(uart_tx_buf);
        
        // 关键：每次发完，主动躺平 5 秒
        vTaskDelay(pdMS_TO_TICKS(5000)); 
    }
}extern UART_HandleTypeDef huart1;
extern osMutexId_t myMutex01Handle; // 对应 CubeMX 里的 myMutex01

int ESP8266_MQTT_PublishRAW(const char* topic, const char* json_data)
{
    char cmd_buf[128];
    int json_len = strlen(json_data);
    int cmd_len;

    cmd_len = sprintf(cmd_buf, "AT+MQTTPUBRAW=0,\"%s\",%d,0,0\r\n", topic, json_len);

    // 🔒 安全上锁排队
    if (osMutexAcquire(myMutex01Handle, 200) == osOK)
    {
        HAL_UART_Transmit(&huart1, (uint8_t*)cmd_buf, cmd_len, 100);
        osDelay(40); // 留给模块响应时间
        
        HAL_UART_Transmit(&huart1, (uint8_t*)json_data, json_len, 100);
        
        osMutexRelease(myMutex01Handle); // 🔓 用完解锁
        return 0;
    }
    return -1; 
}