#include "main.h"
#include "stm32f1xx_hal.h"

unsigned char First_Key_Press(void)
{
    static uint32_t press_start_time = 0;
    static uint8_t busy = 0;
    static uint8_t last_key = GPIO_PIN_SET;

    uint8_t Key_State = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12);

    if(last_key == GPIO_PIN_SET && Key_State == GPIO_PIN_RESET)
    {
        press_start_time = HAL_GetTick();
        busy = 1;
    }
    if(last_key == GPIO_PIN_RESET && Key_State == GPIO_PIN_SET)//松手触发
    {
        if(busy && (HAL_GetTick() - press_start_time >= 100))
        {
            busy = 0;
            last_key = Key_State;
            return 1;
        }
        busy = 0;
    }
    last_key = Key_State;
    return 0;
}

unsigned char Second_Key_Press(void)
{
    static uint32_t press_start_time = 0;
    static uint8_t busy = 0;
    static uint8_t last_key = GPIO_PIN_SET;

    uint8_t Key_State = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);

    if(last_key == GPIO_PIN_SET && Key_State == GPIO_PIN_RESET)
    {
        press_start_time = HAL_GetTick();
        busy = 1;
    }
    if(last_key == GPIO_PIN_RESET && Key_State == GPIO_PIN_SET)//松手触发
    {
        if(busy && (HAL_GetTick() - press_start_time >= 100))
        {
            busy = 0;
            last_key = Key_State;
            return 1;
        }
        busy = 0;
    }
    last_key = Key_State;
    return 0;
}

unsigned char Third_Key_Press(void)
{
    static uint32_t press_start_time = 0;
    static uint8_t busy = 0;
    static uint8_t last_key = GPIO_PIN_SET;

    uint8_t Key_State = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);

    if(last_key == GPIO_PIN_SET && Key_State == GPIO_PIN_RESET)
    {
        press_start_time = HAL_GetTick();
        busy = 1;
    }
    if(last_key == GPIO_PIN_RESET && Key_State == GPIO_PIN_SET)//松手触发
    {
        if(busy && (HAL_GetTick() - press_start_time >= 100))
        {
            busy = 0;
            last_key = Key_State;
            return 1;
        }
        busy = 0;
    }
    last_key = Key_State;
    return 0;
}

unsigned char Fourth_Key_Press(void)
{
    static uint32_t press_start_time = 0;
    static uint8_t busy = 0;
    static uint8_t last_key = GPIO_PIN_SET;

    uint8_t Key_State = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);

    if(last_key == GPIO_PIN_SET && Key_State == GPIO_PIN_RESET)
    {
        press_start_time = HAL_GetTick();
        busy = 1;
    }
    if(last_key == GPIO_PIN_RESET && Key_State == GPIO_PIN_SET)//松手触发
    {
        if(busy && (HAL_GetTick() - press_start_time >= 100))
        {
            busy = 0;
            last_key = Key_State;
            return 1;
        }
        busy = 0;
    }
    last_key = Key_State;
    return 0;
}
