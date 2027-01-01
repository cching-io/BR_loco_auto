/*
 * c620.c - Drive up to 8 RoboMaster C620 ESCs (M3508 motors) on FDCAN, STM32G474
 */
#include "c620.h"

static FDCAN_HandleTypeDef *c620_can;          /* which FDCAN we use */
static int16_t c620_cmd[C620_NUM];             /* latest current commands */
static uint8_t group_used[2];                  /* [0] IDs 1-4, [1] IDs 5-8: 1 = send this frame */
volatile C620_Feedback_t c620_fb[C620_NUM];    /* latest feedback */

static uint16_t last_angle[C620_NUM];          /* for position accumulation */
static uint8_t  angle_valid[C620_NUM];         /* 0 until the first frame */

/* bus-off state: the interrupt only sets these, C620_Task() does the work */
static volatile uint8_t  can_busoff   = 0;
static volatile uint32_t busoff_tick  = 0;
static volatile uint16_t busoff_count = 0;
static uint8_t  busoff_fault = 0;
static uint32_t win_start    = 0;             /* fault counting window */
static uint16_t win_base     = 0;
static uint32_t last_poll    = 0;

/* ---------- Init: filter, interrupt, start ---------- */
HAL_StatusTypeDef C620_Init(FDCAN_HandleTypeDef *hfdcan)
{
    c620_can = hfdcan;

    /* 1. Filter: accept only 0x201..0x208 into RX FIFO0 */
    FDCAN_FilterTypeDef f = {0};
    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = 0;
    f.FilterType   = FDCAN_FILTER_RANGE;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = C620_RX_ID_FIRST;
    f.FilterID2    = C620_RX_ID_LAST;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &f) != HAL_OK) return HAL_ERROR;

    /* 2. Reject every frame that doesn't match a filter */
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
            FDCAN_REJECT, FDCAN_REJECT,
            FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) return HAL_ERROR;

    /* 3. Interrupts: new frame in FIFO0, and bus-off */
    if (HAL_FDCAN_ActivateNotification(hfdcan,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF, 0) != HAL_OK) return HAL_ERROR;

    /* 4. Start - must be last; filters can only be set before this */
    return HAL_FDCAN_Start(hfdcan);
}

/* ---------- Store a command (sent later by C620_SendCurrents) ---------- */
void C620_SetCurrent(uint8_t esc_id, int32_t current)
{
    if (esc_id < 1 || esc_id > C620_NUM) return;

    if (current >  C620_CURRENT_MAX) current =  C620_CURRENT_MAX;
    if (current < -C620_CURRENT_MAX) current = -C620_CURRENT_MAX;

    c620_cmd[esc_id - 1] = (int16_t)current;
    group_used[(esc_id - 1) / 4] = 1;
}

/* ---------- Pack 4 commands per frame and send (0x200: IDs 1-4, 0x1FF: IDs 5-8) ---------- */
HAL_StatusTypeDef C620_SendCurrents(void)
{
    FDCAN_TxHeaderTypeDef h = {0};
    h.IdType              = FDCAN_STANDARD_ID;
    h.TxFrameType         = FDCAN_DATA_FRAME;
    h.DataLength          = FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch       = FDCAN_BRS_OFF;
    h.FDFormat            = FDCAN_CLASSIC_CAN;   /* C620 is classic CAN */
    h.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    h.MessageMarker       = 0;

    /* Don't queue if the TX FIFO has no room for every frame (e.g. bus-off / no ACK) */
    if (HAL_FDCAN_GetTxFifoFreeLevel(c620_can) < (uint32_t)(group_used[0] + group_used[1]))
        return HAL_BUSY;

    for (int g = 0; g < 2; g++) {
        if (!group_used[g]) continue;
        h.Identifier = (g == 0) ? C620_TX_ID_1_4 : C620_TX_ID_5_8;

        /* Byte layout: 4 x [hi][lo], lowest ESC ID first */
        uint8_t d[8];
        for (int i = 0; i < 4; i++) {
            uint16_t raw = (uint16_t)c620_cmd[4 * g + i];
            d[2 * i]     = (uint8_t)(raw >> 8);    /* high byte first */
            d[2 * i + 1] = (uint8_t)(raw & 0xFF);
        }
        if (HAL_FDCAN_AddMessageToTxFifoQ(c620_can, &h, d) != HAL_OK) return HAL_ERROR;
    }
    return HAL_OK;
}

/* ---------- Decode one feedback frame ---------- */
static void C620_ParseFeedback(uint32_t std_id, const uint8_t *d)
{
    if (std_id < C620_RX_ID_FIRST || std_id > C620_RX_ID_LAST) return;

    uint8_t i = (uint8_t)(std_id - C620_RX_ID_FIRST);   /* 0x201 -> 0 */

    uint16_t angle = (uint16_t)((d[0] << 8) | d[1]);

    c620_fb[i].angle     = angle;
    c620_fb[i].speed_rpm = (int16_t) ((d[2] << 8) | d[3]);
    c620_fb[i].current   = (int16_t) ((d[4] << 8) | d[5]);
    c620_fb[i].temp      = d[6];

    /* Position: add the change in angle since the last frame.
     * The angle wraps 8191 -> 0, so a jump of more than half a turn
     * means it wrapped: correct by one full turn (8192 ticks). */
    if (angle_valid[i]) {
        int32_t delta = (int32_t)angle - (int32_t)last_angle[i];
        if (delta >  4096) delta -= 8192;
        if (delta < -4096) delta += 8192;
        c620_fb[i].total_ticks += delta;
    } else {
        angle_valid[i] = 1;          /* first frame: nothing to compare yet */
    }
    last_angle[i] = angle;

    c620_fb[i].last_rx_tick = HAL_GetTick();
}

/* ---------- RX interrupt (HAL calls this automatically) ----------
 * Only one HAL_FDCAN_RxFifo0Callback may exist in the whole project.
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0) return;

    FDCAN_RxHeaderTypeDef rh;
    uint8_t d[8];

    /* Empty the FIFO - several ESC replies may arrive together */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rh, d) != HAL_OK) break;
        if (rh.IdType == FDCAN_STANDARD_ID) {
            C620_ParseFeedback(rh.Identifier, d);
        }
    }
}

/* ---------- Bus-off interrupt: only record it ---------- */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan == c620_can && (ErrorStatusITs & FDCAN_IR_BO)) {
        if (!can_busoff) busoff_count++;      /* count each event once */
        can_busoff  = 1;
        busoff_tick = HAL_GetTick();
    }
}

/* ---------- Main loop: detect (backup) and recover ---------- */
void C620_Task(void)
{
    uint32_t now = HAL_GetTick();
    FDCAN_ProtocolStatusTypeDef ps;

    /* Backup check every 10 ms, in case the interrupt was missed */
    if (!can_busoff && now - last_poll >= 10) {
        last_poll = now;
        if (HAL_FDCAN_GetProtocolStatus(c620_can, &ps) == HAL_OK && ps.BusOff) {
            busoff_count++;
            can_busoff  = 1;
            busoff_tick = now;
        }
    }

    /* Recovery: wait, then restart; the hardware rejoins after the bus is
     * quiet for 129 x 11 bits (~1.4 ms at 1 Mbps). */
    if (can_busoff && now - busoff_tick >= C620_BUSOFF_RETRY_MS) {
        if (HAL_FDCAN_GetProtocolStatus(c620_can, &ps) == HAL_OK && !ps.BusOff) {
            can_busoff = 0;                                    /* back on the bus */
        } else {
            CLEAR_BIT(c620_can->Instance->CCCR, FDCAN_CCCR_INIT);  /* restart */
            busoff_tick = now;                                 /* check again later */
        }
    }

    /* Repeated bus-off = wiring fault (cleared after a quiet window) */
    uint16_t events = (uint16_t)(busoff_count - win_base);
    if (now - win_start >= C620_BUSOFF_FAULT_WINDOW_MS) {
        busoff_fault = (events >= C620_BUSOFF_FAULT_COUNT);
        win_start    = now;
        win_base     = busoff_count;
    } else if (events >= C620_BUSOFF_FAULT_COUNT) {
        busoff_fault = 1;
    }
}

uint8_t  C620_IsBusOff(void)    { return can_busoff; }
uint8_t  C620_BusOffFault(void) { return busoff_fault; }
uint16_t C620_BusOffCount(void) { return busoff_count; }
