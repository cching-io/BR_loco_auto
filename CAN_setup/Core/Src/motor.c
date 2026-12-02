/*
 * motor.c
 *
 *  Created on: Dec 2, 2026
 *      Author: User
 */

#include "motor.h"

M2006_t m2006_t = { 0 };

static FDCAN_HandleTypeDef *m2006_can = NULL;
//even fdcan is 12bits, but c620 for robomaster is 8 bit
static FDCAN_TxHeaderTypeDef TxHeader;
static FDCAN_RxHeaderTypeDef RxHeader;
static uint8_t TxData[8];
static uint8_t RxData[8];

void M2006_Init(FDCAN_HandleTypeDef *hfdcan) {

	m2006_can = hfdcan;

	//filter
	FDCAN_FilterTypeDef sFilterConfig = { 0 };
	sFilterConfig.IdType = FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x201;
	sFilterConfig.FilterID2 = 0x7FF;

	if (HAL_FDCAN_ConfigFilter(&m2006_can, &sFilterConfig) != HAL_OK) {
		Error_Handler();
	}

	if (HAL_FDCAN_ConfigGlobalFilter(&m2006_can, FDCAN_REJECT, FDCAN_REJECT,
			FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
		Error_Handler();
	}

	//TX init
	TxHeader.Identifier = command_id;
	TxHeader.IdType = FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	TxHeader.DataLength = FDCAN_DLC_BYTES_8;
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0;

	if (HAL_FDCAN_ActivateNotification(&m2006_can, FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0) != HAL_OK) {
		Error_Handler();
	}

	if (HAL_FDCAN_Start(&m2006_can) != HAL_OK) {
		Error_Handler();
	}
}

void M2006_setcurrent(int16_t current){
	if(current>max_current){
		current = max_current;
	}
	if (current<min_current){
		current = min_current;
	}
	target_current = current;
}

HAL_StatusTypeDef M2006_Send(void)
{
    /* Safety: Init not called yet -> don't use a NULL pointer */
    if (m2006_can == NULL)
    {
        return HAL_ERROR;
    }

    /* Copy once: target_current is volatile and could change mid-way */
    int16_t current = m2006.target_current;

    /* All bytes 0 first: ESC IDs 2-4 (bytes 2-7) get 0 current */
    for (int i = 0; i < 8; i++)
    {
        TxData[i] = 0;
    }

    /* ESC ID 1 -> bytes 0-1, high byte first */
    TxData[0] = (uint8_t)(current >> 8);     // high byte
    TxData[1] = (uint8_t)(current & 0xFF);   // low byte

    /* TX FIFO full (bus problem)? Skip this send, don't freeze */
    if (HAL_FDCAN_GetTxFifoFreeLevel(m2006_can) == 0)
    {
        return HAL_BUSY;
    }

    return HAL_FDCAN_AddMessageToTxFifoQ(m2006_can, &TxHeader, TxData);
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    /* Only care about "new message" events */
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0)
    {
        return;
    }

    /* Read ALL waiting messages, not just one */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
        {
            break;
        }

        if (RxHeader.Identifier == motor_id)
        {
            /* Join 2 bytes: (high << 8) | low
             * Signed values MUST be cast to int16_t, or negatives become huge */
            m2006.angle     = (uint16_t)((RxData[0] << 8) | RxData[1]);
            m2006.speed_rpm = (int16_t) ((RxData[2] << 8) | RxData[3]);
            m2006.torque    = (int16_t) ((RxData[4] << 8) | RxData[5]);
            /* bytes 6-7: not used by C610 */
            m2006.rx_count++;
        }
    }
}

