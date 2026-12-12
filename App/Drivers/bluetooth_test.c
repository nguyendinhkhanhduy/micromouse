#include "bluetooth_test.h"
extern UART_HandleTypeDef huart1;
volatile Bluetooth_TestState bluetooth_test;

void Bluetooth_Test_Init(void)
{
    bluetooth_test = (Bluetooth_TestState){0};
    /* CubeMX config: USART1, PA9 TX -> HC05 RX, PA10 RX <- HC05 TX, 9600 8N1. */
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    bluetooth_test.ready = (huart1.gState == HAL_UART_STATE_READY);
}

void Bluetooth_Test_Task(void)
{
    if (!bluetooth_test.ready) return;
    /* Poll without delaying the loop. Send short text from a paired SPP terminal. */
    uint32_t error = huart1.Instance->SR &
                    (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE);
    if (error != 0U) {
        bluetooth_test.uart_error = error;
        ++bluetooth_test.errors;
        __HAL_UART_CLEAR_OREFLAG(&huart1);
        return;
    }
    uint8_t byte;
    bluetooth_test.rx_status = HAL_UART_Receive(&huart1, &byte, 1, 0);
    if (bluetooth_test.rx_status == HAL_TIMEOUT) return; /* No byte yet is normal. */
    if (bluetooth_test.rx_status != HAL_OK) { ++bluetooth_test.errors; return; }
    bluetooth_test.last_rx = byte;
    ++bluetooth_test.rx_count;
    bluetooth_test.tx_status = HAL_UART_Transmit(&huart1, &byte, 1, 10);
    if (bluetooth_test.tx_status == HAL_OK) ++bluetooth_test.tx_count;
    else ++bluetooth_test.errors;
}
