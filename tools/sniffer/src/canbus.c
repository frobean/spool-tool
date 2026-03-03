/**
 * CAN Bus Hardware Abstraction Layer
 *
 * Low-level CAN interface for STM32F103 (Blue Pill)
 */

#include "canbus.h"
#include "blue_pill_uart.h"

// CAN peripheral handle
CAN_HandleTypeDef hcan1;

void canbus_init(void)
{
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    // Remap CAN1 to PB8/PB9
    __HAL_AFIO_REMAP_CAN1_2();

    // Configure CAN TX (PB9)
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Configure CAN RX (PB8)
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Verify PCLK1 is 36 MHz (required for 500 kbps timing)
    uint32_t pclk1_hz = HAL_RCC_GetPCLK1Freq();
    if (pclk1_hz != 36000000U) {
        // Error: wrong clock frequency
        while (1);
    }

    // Configure CAN peripheral
    hcan1.Instance = CAN1;
    hcan1.Init.Prescaler = 4;          // 36 MHz / 4 = 9 MHz
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;  // 13 TQ
    hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;   // 4 TQ
    // Total: 1 + 13 + 4 = 18 TQ -> 9 MHz / 18 = 500 kbps
    hcan1.Init.TimeTriggeredMode = DISABLE;
    hcan1.Init.AutoBusOff = ENABLE;
    hcan1.Init.AutoWakeUp = DISABLE;
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.ReceiveFifoLocked = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan1) != HAL_OK) {
        while (1);
    }

    // Configure receive filter (accept all frames)
    CAN_FilterTypeDef filterConfig = {0};
    filterConfig.FilterIdHigh = 0x0000;
    filterConfig.FilterIdLow = 0x0000;
    filterConfig.FilterMaskIdHigh = 0x0000;
    filterConfig.FilterMaskIdLow = 0x0000;
    filterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    filterConfig.FilterBank = 0;
    filterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    filterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    filterConfig.FilterActivation = ENABLE;

    if (HAL_CAN_ConfigFilter(&hcan1, &filterConfig) != HAL_OK) {
        while (1);
    }

    // Start CAN peripheral
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        while (1);
    }
}

bool canbus_send(uint32_t std_id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    txHeader.StdId = std_id;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = len;

    uint32_t mailbox = 0;
    if (HAL_CAN_AddTxMessage(&hcan1, &txHeader, (uint8_t *)data, &mailbox) != HAL_OK) {
        return false;
    }
    return true;
}

bool canbus_receive(uint32_t *std_id, uint8_t *data, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    CAN_RxHeaderTypeDef rxHeader = {0};

    while ((HAL_GetTick() - start) < timeout_ms) {
        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
            if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, data) == HAL_OK) {
                if (rxHeader.IDE == CAN_ID_STD) {
                    *std_id = rxHeader.StdId;
                } else {
                    *std_id = rxHeader.ExtId;
                }
                return true;
            }
        }
        // Allow UART processing during wait
        blue_pill_uart_process();
    }

    return false;
}
