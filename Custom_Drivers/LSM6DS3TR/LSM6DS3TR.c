#include "LSM6DS3TR.h"
#include "main.h"
#include <string.h>

#define DEFAULT_TIMEOUT_MS 10u


#define CTRL3_SW_RESET (1u << 0)
#define CTRL3_IF_INC (1u << 2)
#define CTRL3_BDU (1u << 6)

#define CTRL4_DRDY_MASK (1u << 3)
#define CTRL4_I2C_DIS (1u << 2)

#define STATUS_XLDA (1u << 0)
#define STATUS_GDA (1u << 1)

/* Bus layer */
#if LSM6DS3_BUS == LSM6DS3_BUS_SPI

static inline void cs_low(LSM6DS3_t *d) { HAL_GPIO_WritePin(d->cs_port, d->cs_pin, GPIO_PIN_RESET); }
static inline void cs_high(LSM6DS3_t *d) { HAL_GPIO_WritePin(d->cs_port, d->cs_pin, GPIO_PIN_SET); }

LSM6DS3_Status LSM6DS3_ReadRegs(LSM6DS3_t *d, uint8_t reg, uint8_t *buf, uint16_t len)
{
uint8_t cmd = reg | 0x80u; /* bit7 = 1 -> read */
LSM6DS3_Status st = LSM6DS3_OK;

cs_low(d);
if (HAL_SPI_Transmit(d->hspi, &cmd, 1, d->timeout_ms) != HAL_OK ||
HAL_SPI_Receive(d->hspi, buf, len, d->timeout_ms) != HAL_OK) {
st = LSM6DS3_ERR_BUS;
}
cs_high(d);
return st;
}

LSM6DS3_Status LSM6DS3_WriteReg(LSM6DS3_t *d, uint8_t reg, uint8_t val)
{
uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val }; /* bit7 = 0 -> write */
LSM6DS3_Status st = LSM6DS3_OK;

cs_low(d);
if (HAL_SPI_Transmit(d->hspi, tx, 2, d->timeout_ms) != HAL_OK) {
st = LSM6DS3_ERR_BUS;
}
cs_high(d);
return st;
}

#else

LSM6DS3_Status LSM6DS3_ReadRegs(LSM6DS3_t *d, uint8_t reg, uint8_t *buf, uint16_t len)
{
if (HAL_I2C_Mem_Read(d->hi2c, (uint16_t)(d->addr << 1), reg,
I2C_MEMADD_SIZE_8BIT, buf, len, d->timeout_ms) != HAL_OK) {
return LSM6DS3_ERR_BUS;
}
return LSM6DS3_OK;
}

LSM6DS3_Status LSM6DS3_WriteReg(LSM6DS3_t *d, uint8_t reg, uint8_t val)
{
if (HAL_I2C_Mem_Write(d->hi2c, (uint16_t)(d->addr << 1), reg,
I2C_MEMADD_SIZE_8BIT, &val, 1, d->timeout_ms) != HAL_OK) {
return LSM6DS3_ERR_BUS;
}
return LSM6DS3_OK;
}

#endif


static LSM6DS3_Status write_verify(LSM6DS3_t *d, uint8_t reg, uint8_t val)
{
uint8_t rb = 0;
LSM6DS3_Status st = LSM6DS3_WriteReg(d, reg, val);
if (st != LSM6DS3_OK) return st;
st = LSM6DS3_ReadRegs(d, reg, &rb, 1);
if (st != LSM6DS3_OK) return st;
return (rb == val) ? LSM6DS3_OK : LSM6DS3_ERR_VERIFY;
}

#define TRY(x) do { LSM6DS3_Status _s = (x); if (_s != LSM6DS3_OK) return _s; } while (0)

/* Helpers */
static float accel_sens_g_per_lsb(LSM6DS3_XL_FS_t fs)
{
switch (fs) {
case LSM6DS3_XL_2G: return 0.061f / 1000.0f;
case LSM6DS3_XL_4G: return 0.122f / 1000.0f;
case LSM6DS3_XL_8G: return 0.244f / 1000.0f;
case LSM6DS3_XL_16G: return 0.488f / 1000.0f;
default: return 0.488f / 1000.0f;
}
}

static float gyro_sens_dps_per_lsb(LSM6DS3_G_FS_t fs)
{
switch (fs) {
case LSM6DS3_G_245DPS: return 8.75f / 1000.0f;
case LSM6DS3_G_500DPS: return 17.5f / 1000.0f;
case LSM6DS3_G_1000DPS: return 35.0f / 1000.0f;
case LSM6DS3_G_2000DPS: return 70.0f / 1000.0f;
default: return 70.0f / 1000.0f;
}
}

/* Init */
static LSM6DS3_Status init_common(LSM6DS3_t *d, const LSM6DS3_Config_t *cfg)
{
uint8_t v = 0;

if (cfg == NULL) return LSM6DS3_ERR_PARAM;
d->timeout_ms = DEFAULT_TIMEOUT_MS;
memset(d->gyro_bias, 0, sizeof(d->gyro_bias));

HAL_Delay(20);


TRY(LSM6DS3_ReadRegs(d, LSM6DS3_REG_WHO_AM_I, &d->who_am_i, 1));
if (d->who_am_i != LSM6DS3_ID_DS3 && d->who_am_i != LSM6DS3_ID_DS3_C) {
return LSM6DS3_ERR_ID;
}


TRY(LSM6DS3_WriteReg(d, LSM6DS3_REG_CTRL3_C, CTRL3_SW_RESET));
uint32_t t0 = HAL_GetTick();
do {
HAL_Delay(1);
TRY(LSM6DS3_ReadRegs(d, LSM6DS3_REG_CTRL3_C, &v, 1));
if ((HAL_GetTick() - t0) > 50u) return LSM6DS3_ERR_TIMEOUT;
} while (v & CTRL3_SW_RESET);


TRY(write_verify(d, LSM6DS3_REG_CTRL3_C, CTRL3_BDU | CTRL3_IF_INC));


uint8_t ctrl4 = CTRL4_DRDY_MASK;
#if LSM6DS3_BUS == LSM6DS3_BUS_SPI
ctrl4 |= CTRL4_I2C_DIS;
#endif
TRY(write_verify(d, LSM6DS3_REG_CTRL4_C, ctrl4));

TRY(write_verify(d, LSM6DS3_REG_CTRL6_C, 0x00));
TRY(write_verify(d, LSM6DS3_REG_CTRL7_G, 0x00));


uint8_t ctrl8 = 0x00;
if (cfg->accel_lpf2) {
ctrl8 = (uint8_t)(0x80u | ((uint8_t)cfg->accel_lpf2_cutoff << 5));
}
TRY(write_verify(d, LSM6DS3_REG_CTRL8_XL, ctrl8));


TRY(write_verify(d, LSM6DS3_REG_INT1_CTRL, cfg->int1_drdy ? 0x03 : 0x00));

TRY(write_verify(d, LSM6DS3_REG_CTRL1_XL,
(uint8_t)(((uint8_t)cfg->accel_odr << 4) | (uint8_t)cfg->accel_fs)));
TRY(write_verify(d, LSM6DS3_REG_CTRL2_G,
(uint8_t)(((uint8_t)cfg->gyro_odr << 4) | (uint8_t)cfg->gyro_fs)));

d->accel_sens = accel_sens_g_per_lsb(cfg->accel_fs);
d->gyro_sens = gyro_sens_dps_per_lsb(cfg->gyro_fs);


HAL_Delay(100);
uint8_t dummy[12];
(void)LSM6DS3_ReadRegs(d, LSM6DS3_REG_OUTX_L_G, dummy, sizeof(dummy));

return LSM6DS3_OK;
}

#if LSM6DS3_BUS == LSM6DS3_BUS_SPI
LSM6DS3_Status LSM6DS3_Init(LSM6DS3_t *d, SPI_HandleTypeDef *hspi,
GPIO_TypeDef *cs_port, uint16_t cs_pin,
const LSM6DS3_Config_t *cfg)
{
if (!d || !hspi || !cs_port) return LSM6DS3_ERR_PARAM;
d->hspi = hspi;
d->cs_port = cs_port;
d->cs_pin = cs_pin;
d->timeout_ms = DEFAULT_TIMEOUT_MS;
cs_high(d);
HAL_Delay(1);
return init_common(d, cfg);
}
#else
LSM6DS3_Status LSM6DS3_Init(LSM6DS3_t *d, I2C_HandleTypeDef *hi2c,
uint8_t addr7, const LSM6DS3_Config_t *cfg)
{
if (!d || !hi2c) return LSM6DS3_ERR_PARAM;
d->hi2c = hi2c;
d->addr = addr7;
d->timeout_ms = DEFAULT_TIMEOUT_MS;
return init_common(d, cfg);
}
#endif

/* Data access */
LSM6DS3_Status LSM6DS3_DataReady(LSM6DS3_t *d, bool *accel_rdy, bool *gyro_rdy)
{
uint8_t s = 0;
TRY(LSM6DS3_ReadRegs(d, LSM6DS3_REG_STATUS, &s, 1));
if (accel_rdy) *accel_rdy = (s & STATUS_XLDA) != 0;
if (gyro_rdy) *gyro_rdy = (s & STATUS_GDA) != 0;
return LSM6DS3_OK;
}


LSM6DS3_Status LSM6DS3_ReadRaw(LSM6DS3_t *d, LSM6DS3_Raw_t *raw)
{
uint8_t b[12];
TRY(LSM6DS3_ReadRegs(d, LSM6DS3_REG_OUTX_L_G, b, sizeof(b)));

raw->gx = (int16_t)((uint16_t)b[1] << 8 | b[0]);
raw->gy = (int16_t)((uint16_t)b[3] << 8 | b[2]);
raw->gz = (int16_t)((uint16_t)b[5] << 8 | b[4]);
raw->ax = (int16_t)((uint16_t)b[7] << 8 | b[6]);
raw->ay = (int16_t)((uint16_t)b[9] << 8 | b[8]);
raw->az = (int16_t)((uint16_t)b[11] << 8 | b[10]);
return LSM6DS3_OK;
}

LSM6DS3_Status LSM6DS3_ReadData(LSM6DS3_t *d, LSM6DS3_Data_t *out)
{
LSM6DS3_Raw_t r;
TRY(LSM6DS3_ReadRaw(d, &r));

out->ax = (float)r.ax * d->accel_sens;
out->ay = (float)r.ay * d->accel_sens;
out->az = (float)r.az * d->accel_sens;
out->gx = (float)r.gx * d->gyro_sens - d->gyro_bias[0];
out->gy = (float)r.gy * d->gyro_sens - d->gyro_bias[1];
out->gz = (float)r.gz * d->gyro_sens - d->gyro_bias[2];
return LSM6DS3_OK;
}

LSM6DS3_Status LSM6DS3_ReadTemperature(LSM6DS3_t *d, float *deg_c)
{
uint8_t b[2];
TRY(LSM6DS3_ReadRegs(d, LSM6DS3_REG_OUT_TEMP_L, b, 2));
int16_t raw = (int16_t)((uint16_t)b[1] << 8 | b[0]);
*deg_c = 25.0f + (float)raw / 16.0f; /* 16 LSB/degC, 0 LSB = 25 degC */
return LSM6DS3_OK;
}

/* Gyro calibration */
LSM6DS3_Status LSM6DS3_CalibrateGyro(LSM6DS3_t *d, uint16_t samples, float max_spread_dps)
{
if (samples < 16) return LSM6DS3_ERR_PARAM;

int64_t sum[3] = {0, 0, 0};
int16_t mn[3] = { INT16_MAX, INT16_MAX, INT16_MAX };
int16_t mx[3] = { INT16_MIN, INT16_MIN, INT16_MIN };
const uint16_t discard = 20;

d->gyro_bias[0] = d->gyro_bias[1] = d->gyro_bias[2] = 0.0f;

for (uint32_t i = 0; i < (uint32_t)samples + discard; i++) {

uint32_t t0 = HAL_GetTick();
for (;;) {
bool xl = false, g = false;
TRY(LSM6DS3_DataReady(d, &xl, &g));
if (g) break;
if ((HAL_GetTick() - t0) > 100u) return LSM6DS3_ERR_TIMEOUT;
}

LSM6DS3_Raw_t r;
TRY(LSM6DS3_ReadRaw(d, &r));
if (i < discard) continue;

int16_t v[3] = { r.gx, r.gy, r.gz };
for (int k = 0; k < 3; k++) {
sum[k] += v[k];
if (v[k] < mn[k]) mn[k] = v[k];
if (v[k] > mx[k]) mx[k] = v[k];
}
}


for (int k = 0; k < 3; k++) {
float spread = (float)(mx[k] - mn[k]) * d->gyro_sens;
if (spread > max_spread_dps) return LSM6DS3_ERR_NOT_STILL;
}

for (int k = 0; k < 3; k++) {
d->gyro_bias[k] = ((float)sum[k] / (float)samples) * d->gyro_sens;
}
return LSM6DS3_OK;
}


