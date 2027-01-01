/*
 * bno055.c - Bosch BNO055 IMU over I2C (IMU mode: gyro + accel fusion, no magnetometer)
 *
 * IMU mode is used on purpose: motors and steel upset the magnetometer, so a
 * gyro+accel heading is steadier on a robot. Heading is relative: 0 at start.
 */
#include "bno055.h"
#include <stddef.h>   /* NULL */

#ifdef HAL_I2C_MODULE_ENABLED   /* ---------- real driver (I2C set up in CubeMX) ---------- */

/* registers (page 0) */
#define REG_CHIP_ID      0x00   /* reads 0xA0 */
#define REG_PAGE_ID      0x07
#define REG_GYR_X_LSB    0x14   /* gyro X,Y,Z then heading: 0x14..0x1B = 8 bytes */
#define REG_CALIB_STAT   0x35
#define REG_UNIT_SEL     0x3B
#define REG_OPR_MODE     0x3D
#define REG_PWR_MODE     0x3E
#define REG_SYS_TRIGGER  0x3F

#define CHIP_ID          0xA0
#define MODE_CONFIG      0x00
#define MODE_IMU         0x08   /* gyro + accel fusion, 100 Hz */
#define LSB_PER_DEG      16     /* Euler angles and gyro: 16 LSB = 1 deg (or 1 deg/s) */

#define SETTLE_READS     5      /* skip this many reads (50 ms) after a mode change */
#define FAILS_NOT_OK     10     /* failed reads in a row (~100 ms) until "not OK" */
#define RETRY_MS         100    /* not answering: ask only this often, a failed read can block for 25 ms */

static I2C_HandleTypeDef *imu_i2c = NULL;
static uint16_t imu_addr   = 0;     /* shifted left by 1, as HAL wants it */
static int8_t   yaw_sgn    = 1;
static int8_t   rate_sgn   = 1;
static uint8_t  imu_ok     = 0;
static uint8_t  fail_count = 0;
static uint8_t  calib      = 0;
static uint16_t read_count = 0;
static uint32_t last_read  = 0;
static int32_t  raw_cdeg   = 0;     /* signed heading in 0.01 deg, before zeroing */
static int32_t  zero_cdeg  = 0;
static int16_t  rate_ddps  = 0;
static uint8_t  skip_reads  = 0;    /* reads left to skip while a mode change settles */
static uint8_t  restore_yaw = 0;    /* 1 = chip restarted: continue from the last yaw */

/* keep an angle within -180..+180 deg */
static int32_t wrap_cdeg(int32_t y)
{
    while (y >  18000) y -= 36000;
    while (y < -18000) y += 36000;
    return y;
}

static HAL_StatusTypeDef wr(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(imu_i2c, imu_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}

static HAL_StatusTypeDef rd(uint8_t reg, uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Read(imu_i2c, imu_addr, reg, I2C_MEMADD_SIZE_8BIT, buf, n, 5);
}

/* The chip ignores I2C for ~650 ms after power-up or reset: keep asking */
static uint8_t wait_for_chip(uint16_t max_ms)
{
    uint8_t id = 0;
    for (uint16_t t = 0; t < max_ms; t += 10) {
        if (rd(REG_CHIP_ID, &id, 1) == HAL_OK && id == CHIP_ID) return 1;
        HAL_Delay(10);
    }
    return 0;
}

/* The chip answers but is not in IMU mode (it lost power, or Init failed), so its
 * heading is not valid. Start fusion again without waiting in the main loop.
 * If a write fails, the next BNO055_Task() sees the wrong mode and retries. */
static void restart_fusion(uint8_t mode)
{
    imu_ok      = 0;
    restore_yaw = 1;                                     /* heading starts again from 0 */
    skip_reads  = SETTLE_READS;

    if (mode != MODE_CONFIG) {                           /* settings need CONFIG mode first */
        wr(REG_OPR_MODE, MODE_CONFIG);
        return;
    }
    if (wr(REG_PWR_MODE, 0x00)    != HAL_OK) return;     /* same settings as BNO055_Init */
    if (wr(REG_PAGE_ID, 0x00)     != HAL_OK) return;
    if (wr(REG_UNIT_SEL, 0x00)    != HAL_OK) return;
    if (wr(REG_SYS_TRIGGER, 0x00) != HAL_OK) return;
    wr(REG_OPR_MODE, MODE_IMU);
}

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c, uint8_t addr_7bit,
                              int8_t yaw_sign, int8_t rate_sign)
{
    imu_i2c    = hi2c;
    imu_addr   = (uint16_t)(addr_7bit << 1);
    yaw_sgn    = yaw_sign;
    rate_sgn   = rate_sign;
    imu_ok     = 0;
    fail_count = FAILS_NOT_OK;                           /* until Init has succeeded */

    if (!wait_for_chip(1000)) return HAL_ERROR;          /* not found: check wiring/address */

    /* settings can only be changed in CONFIG mode */
    if (wr(REG_OPR_MODE, MODE_CONFIG) != HAL_OK) return HAL_ERROR;
    HAL_Delay(25);                                       /* mode switch to CONFIG: 19 ms */

    wr(REG_SYS_TRIGGER, 0x20);                           /* reset: known clean state */
    HAL_Delay(650);
    if (!wait_for_chip(500)) return HAL_ERROR;

    HAL_StatusTypeDef st = HAL_OK;
    st |= wr(REG_PWR_MODE, 0x00);                        /* normal power */
    st |= wr(REG_PAGE_ID, 0x00);
    st |= wr(REG_UNIT_SEL, 0x00);                        /* degrees, deg/s, m/s^2, Celsius */
    st |= wr(REG_SYS_TRIGGER, 0x00);                     /* internal oscillator */
    HAL_Delay(10);
    st |= wr(REG_OPR_MODE, MODE_IMU);                    /* start fusion */
    HAL_Delay(20);                                       /* mode switch from CONFIG: 7 ms */
    if (st != HAL_OK) return HAL_ERROR;

    fail_count = 0;
    imu_ok     = 1;
    last_read  = HAL_GetTick();
    return HAL_OK;
}

void BNO055_Task(void)
{
    if (imu_i2c == NULL) return;                         /* Init never called */

    uint32_t now = HAL_GetTick();
    if (now - last_read < (fail_count >= FAILS_NOT_OK ? RETRY_MS : BNO055_PERIOD_MS)) return;
    last_read = now;

    if (skip_reads > 0) { skip_reads--; return; }        /* mode change still settling */

    /* Mode first: a chip that has reset answers normally, but its heading is not valid.
     * Then one burst: gyro X,Y,Z (6 bytes) + heading (2 bytes), ~0.25 ms at 400 kHz */
    uint8_t mode = MODE_CONFIG;
    uint8_t b[8];
    HAL_StatusTypeDef st = rd(REG_OPR_MODE, &mode, 1);
    mode &= 0x0F;                                        /* upper 4 bits are reserved */
    if (st == HAL_OK && mode != MODE_IMU) {
        fail_count = 0;
        restart_fusion(mode);
        return;
    }
    if (st == HAL_OK) st = rd(REG_GYR_X_LSB, b, 8);
    if (st != HAL_OK) {
        if (fail_count < FAILS_NOT_OK) fail_count++;
        if (fail_count >= FAILS_NOT_OK) imu_ok = 0;
        return;
    }
    fail_count = 0;

    int16_t  gyr_z   = (int16_t)(b[4] | (b[5] << 8));    /* 16 LSB = 1 deg/s */
    uint16_t heading = (uint16_t)(b[6] | (b[7] << 8));   /* 0..5760 = 0..360 deg, clockwise */

    int32_t last_yaw = wrap_cdeg(raw_cdeg - zero_cdeg);
    raw_cdeg  = yaw_sgn * ((int32_t)heading * 100 / LSB_PER_DEG);
    if (restore_yaw) {                                   /* turning during the dropout is lost */
        zero_cdeg   = raw_cdeg - last_yaw;
        restore_yaw = 0;
    }
    rate_ddps = (int16_t)(rate_sgn * ((int32_t)gyr_z * 10 / LSB_PER_DEG));
    imu_ok    = 1;                                       /* only now: right mode and fresh data */

    /* calibration status changes slowly: read it about once a second */
    if (++read_count >= 100) {
        read_count = 0;
        rd(REG_CALIB_STAT, &calib, 1);
    }
}

void BNO055_ZeroYaw(void)        { zero_cdeg = raw_cdeg; }
uint8_t BNO055_IsOk(void)        { return imu_ok; }
int16_t BNO055_GetYawRate_ddps(void) { return imu_ok ? rate_ddps : 0; }
uint8_t BNO055_GetCalib(void)    { return calib; }

int16_t BNO055_GetYaw_cdeg(void)
{
    if (!imu_ok) return 0;
    return (int16_t)wrap_cdeg(raw_cdeg - zero_cdeg);
}

#else   /* ---------- I2C not enabled yet: harmless stubs ---------- */

void    BNO055_Task(void)            {}
void    BNO055_ZeroYaw(void)         {}
uint8_t BNO055_IsOk(void)            { return 0; }
int16_t BNO055_GetYaw_cdeg(void)     { return 0; }
int16_t BNO055_GetYawRate_ddps(void) { return 0; }
uint8_t BNO055_GetCalib(void)        { return 0; }

#endif
