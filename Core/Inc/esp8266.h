#ifndef __ESP8266_H
#define __ESP8266_H

#include "main.h" // 引入HAL库的基础定义

// 声明状态机枚举
typedef enum {
    ESP_RESET = 0,
    ESP_CHECK_AT,
    ESP_SET_CWMODE,
    ESP_CONNECT_WIFI,
    ESP_CONFIG_MQTT,
    ESP_CONNECT_MQTT,
    ESP_MQTT_CONNECTED
} ESP_State_t;

// 声明外部函数，让 freertos.c 能够合法调用它们
void ESP8266_MQTT_Process(int temp, int hum);
void ESP8266_SendCmd(char *cmd);

#endif /* __ESP8266_H */