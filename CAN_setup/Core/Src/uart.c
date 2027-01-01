/*
 * uart.c - Jetson <-> STM32 binary link over UART with DMA
 *
 * TX: one telemetry packet every TLM_PERIOD_MS, sent with DMA (Normal mode).
 * RX: circular DMA writes bytes into rx_dma[] forever; the main loop feeds
 *     each new byte to a small parser that finds 0x59, collects 14 bytes and
 *     checks the CRC. Interrupts only record positions and flags.
 */
#include "uart.h"
#include "crc16.h"
#include "chassis.h"
#include "c620.h"
#include "bno055.h"
#include <string.h>

#define TLM_PERIOD_MS  20          // 50 Hz telemetry
#define RX_DMA_SIZE    128         // ring buffer for incoming bytes
#define SEQ_RESET_MS   250         // no valid command for this long -> accept any seq (sender restarted)

/* ---------- state ---------- */
static UART_HandleTypeDef *comm_uart;

static uint8_t           tx_buf[TLM_LENGTH];    // static: DMA reads it after we return
static volatile uint8_t  tx_busy = 0;           // 1 while DMA is sending tx_buf
static uint32_t          last_tx_tick;
static uint8_t           tlm_seq = 0;

static uint8_t           rx_dma[RX_DMA_SIZE];   // DMA writes here (circular)
static volatile uint16_t rx_head = 0;           // DMA write position (set in interrupt)
static uint16_t          rx_tail = 0;           // parser read position (main loop only)
static volatile uint8_t  rx_error = 0;          // set in error interrupt

static uint8_t  pkt[CMD_LENGTH];                // packet being collected
static uint8_t  pkt_len = 0;

static Cmd_t    cmd;                            // last valid command
static uint8_t  cmd_new = 0;
static uint8_t  have_seq = 0;                   // 0 until the first valid command
static uint8_t  ack_seq = 0;                    // last accepted seq
static uint8_t  bad_count = 0;                  // rejected packets (wraps at 255)
static uint32_t last_cmd_tick = 0;
static uint16_t mech_state = 0;                 // set by Uart_SetMechState()

/* ---------- little-endian helpers ---------- */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static void put_i16(uint8_t *p, int16_t v)
{
    put_u16(p, (uint16_t)v);
}

static void put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFF);
    p[1] = (uint8_t)((u >> 8) & 0xFF);
    p[2] = (uint8_t)((u >> 16) & 0xFF);
    p[3] = (uint8_t)((u >> 24) & 0xFF);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)get_u16(p);
}

/* ---------- telemetry ---------- */
static void Tlm_Build(uint8_t *buf)
{
    memset(buf, 0, TLM_LENGTH);

    buf[0]               = TLM_HEADER;
    buf[TLM_OFS_VERSION] = TLM_VERSION;
    buf[TLM_OFS_SEQ]     = tlm_seq++;
    buf[TLM_OFS_ACK]     = ack_seq;

    uint16_t status = Chassis_GetStatus();   // armed, timeout, slow, motors online
    if (C620_IsBusOff())    status |= STATUS_CAN_BUSOFF;
    if (C620_BusOffFault()) status |= STATUS_FAULT;
    if (BNO055_IsOk())      status |= STATUS_IMU_OK;
    put_u16(&buf[TLM_OFS_STATUS], status);

    for (int i = 0; i < 4; i++) {
        put_i16(&buf[TLM_OFS_WHEEL_SPD + 2 * i], Chassis_GetWheelCms(i));
        put_i32(&buf[TLM_OFS_WHEEL_POS + 4 * i], Chassis_GetWheelPosMm(i));
    }

    put_i16(&buf[TLM_OFS_YAW], BNO055_GetYaw_cdeg());
    put_i16(&buf[TLM_OFS_YAW_RATE], BNO055_GetYawRate_ddps());
    buf[TLM_OFS_MAX_TEMP] = Chassis_GetMaxTemp();
    put_u16(&buf[TLM_OFS_MECH], mech_state);  // 0 until mechanism code sets it
    buf[TLM_OFS_BAD_COUNT] = bad_count;

    put_u16(&buf[TLM_OFS_CRC], Crc16(buf, TLM_OFS_CRC));   // CRC over bytes 0..37
}

/* ---------- command packet handling ---------- */
/* After a bad packet, look for another 0x59 inside it so we don't lose a real
 * packet that started part-way through the bad one. */
static void Pkt_Resync(void)
{
    for (uint8_t i = 1; i < pkt_len; i++) {
        if (pkt[i] == CMD_HEADER) {
            memmove(pkt, &pkt[i], pkt_len - i);
            pkt_len -= i;
            return;
        }
    }
    pkt_len = 0;
}

static void Pkt_Handle(void)
{
    /* 1. CRC */
    uint16_t crc_rx   = get_u16(&pkt[CMD_OFS_CRC]);
    uint16_t crc_calc = Crc16(pkt, CMD_OFS_CRC);           // bytes 0..11
    if (crc_rx != crc_calc) {
        bad_count++;
        Pkt_Resync();
        return;
    }

    /* 2. Sequence: must be newer than the last accepted one. After a silence the
     *    Jetson has probably restarted and counts from 0 again: accept any seq. */
    if (HAL_GetTick() - last_cmd_tick >= SEQ_RESET_MS) have_seq = 0;
    uint8_t seq = pkt[CMD_OFS_SEQ];
    if (have_seq) {
        uint8_t diff = (uint8_t)(seq - ack_seq);
        if (diff == 0 || diff > 127) {                     // repeat or old
            bad_count++;
            pkt_len = 0;
            return;
        }
    }

    /* 3. Accept and decode */
    have_seq = 1;
    ack_seq  = seq;
    cmd.seq  = seq;
    for (int i = 0; i < 4; i++)
        cmd.wheel_cms[i] = get_i16(&pkt[CMD_OFS_WHEELS + 2 * i]);
    cmd.flags = get_u16(&pkt[CMD_OFS_FLAGS]);

    cmd_new       = 1;
    last_cmd_tick = HAL_GetTick();
    pkt_len       = 0;
}

/* Feed one received byte into the packet collector */
static void Pkt_Feed(uint8_t b)
{
    if (pkt_len == 0) {
        if (b == CMD_HEADER) pkt[pkt_len++] = b;           // wait for header
        return;
    }

    pkt[pkt_len++] = b;
    if (pkt_len == CMD_LENGTH) Pkt_Handle();
}

/* ---------- public ---------- */
void Uart_Init(UART_HandleTypeDef *huart)
{
    comm_uart    = huart;
    last_tx_tick = HAL_GetTick();
    HAL_UARTEx_ReceiveToIdle_DMA(comm_uart, rx_dma, RX_DMA_SIZE);
}

void Uart_Task(void)
{
    /* RX error: HAL stopped the DMA, so restart it cleanly here */
    if (rx_error) {
        rx_error = 0;
        rx_head  = 0;
        rx_tail  = 0;
        pkt_len  = 0;
        HAL_UARTEx_ReceiveToIdle_DMA(comm_uart, rx_dma, RX_DMA_SIZE);
    }

    /* RX: process every byte the DMA has written since last time */
    uint16_t head = rx_head;                               // one snapshot
    while (rx_tail != head) {
        Pkt_Feed(rx_dma[rx_tail]);
        rx_tail++;
        if (rx_tail >= RX_DMA_SIZE) rx_tail = 0;           // wrap around the ring
    }

    /* TX: one telemetry packet every TLM_PERIOD_MS */
    if (HAL_GetTick() - last_tx_tick >= TLM_PERIOD_MS) {
        last_tx_tick = HAL_GetTick();
        if (!tx_busy) {                                    // previous send finished?
            Tlm_Build(tx_buf);
            tx_busy = 1;
            if (HAL_UART_Transmit_DMA(comm_uart, tx_buf, TLM_LENGTH) != HAL_OK)
                tx_busy = 0;                               // try again next period
        }
    }
}

uint8_t Uart_GetCommand(Cmd_t *out)
{
    if (!cmd_new) return 0;
    *out    = cmd;
    cmd_new = 0;
    return 1;
}

uint32_t Uart_LastCmdTick(void)
{
    return last_cmd_tick;
}

void Uart_SetMechState(uint16_t mech)
{
    mech_state = mech;
}

/* ---------- HAL callbacks (interrupts: keep them tiny) ----------
 * Only one of each callback may exist in the whole project. If another
 * UART also needs one, merge them here and check huart.
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == comm_uart) tx_busy = 0;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* Size = how far the DMA has written into rx_dma (1..RX_DMA_SIZE) */
    if (huart == comm_uart) rx_head = (Size >= RX_DMA_SIZE) ? 0 : Size;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == comm_uart) rx_error = 1;   // HAL stopped RX: restart it from the main loop
}
