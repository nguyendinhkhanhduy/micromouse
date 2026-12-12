#include "mpu_test.h"
extern I2C_HandleTypeDef hi2c1;
volatile MPU_TestState mpu_test;
static uint32_t last_read;

static HAL_StatusTypeDef WriteReg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(mpu_test.address7 << 1),
                            reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

void MPU_Test_Init(void)
{
    mpu_test = (MPU_TestState){.status = HAL_ERROR};
    for (uint8_t addr = 0x68; addr <= 0x69; ++addr) {
        uint8_t id = 0;
        mpu_test.status = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr << 1),
                            0x75, I2C_MEMADD_SIZE_8BIT, &id, 1, 100);
        if (mpu_test.status == HAL_OK) {
            mpu_test.who_am_i = id;
            mpu_test.address7 = addr;
            if (id == 0x68) break;
        }
    }
    if (mpu_test.status != HAL_OK || mpu_test.who_am_i != 0x68) {
        mpu_test.status = HAL_ERROR;
        return;
    }
    mpu_test.status = WriteReg(0x6B, 0x80); /* Reset device. */
    if (mpu_test.status != HAL_OK) return;
    HAL_Delay(100);
    /* Wake, enable all axes, DLPF, 100 Hz, gyro +/-1000 dps, accel +/-2 g. */
    static const uint8_t registers[][2] = {
        {0x6B, 0x01}, {0x6C, 0x00}, {0x1A, 0x03},
        {0x19, 0x09}, {0x1B, MPU_GYRO_CONFIG_VALUE}, {0x1C, 0x00}
    };
    for (unsigned i = 0; i < sizeof(registers) / sizeof(registers[0]); ++i) {
        mpu_test.status = WriteReg(registers[i][0], registers[i][1]);
        if (mpu_test.status != HAL_OK) return;
    }
    HAL_Delay(100);
    /* Verify what the chip actually stored before applying fixed scales. */
    for(unsigned i=0;i<sizeof(registers)/sizeof(registers[0]);++i){
        uint8_t got=0;
        mpu_test.status=HAL_I2C_Mem_Read(&hi2c1,(uint16_t)(mpu_test.address7<<1),
            registers[i][0],I2C_MEMADD_SIZE_8BIT,&got,1,100);
        if(mpu_test.status!=HAL_OK||got!=registers[i][1]){
            mpu_test.failed_reg=registers[i][0];mpu_test.observed_reg=got;
            mpu_test.i2c_error=HAL_I2C_GetError(&hi2c1);
            if(mpu_test.status==HAL_OK)mpu_test.status=HAL_ERROR;
            return;
        }
    }
    mpu_test.config_ok=1;
    last_read = HAL_GetTick();
    mpu_test.ready = 1;
}

static int16_t Signed16(const uint8_t *p)
{
    uint16_t value = ((uint16_t)p[0] << 8) | p[1];
    return (int16_t)(value < 32768U ? (int32_t)value : (int32_t)value - 65536);
}

HAL_StatusTypeDef MPU_Test_ReadNow(uint32_t timeout_ms)
{
    if (!mpu_test.ready) { mpu_test.valid=0; return HAL_ERROR; }
    uint8_t data[14];
    uint32_t read_started=HAL_GetTick();
    mpu_test.status = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(mpu_test.address7 << 1),
                           0x3B, I2C_MEMADD_SIZE_8BIT, data, sizeof(data), timeout_ms);
    mpu_test.read_ms=HAL_GetTick()-read_started;
    mpu_test.i2c_error=HAL_I2C_GetError(&hi2c1);
    mpu_test.valid = 0;
    if (mpu_test.status != HAL_OK) { ++mpu_test.errors; return mpu_test.status; }
    mpu_test.ax = Signed16(data); mpu_test.ay = Signed16(data + 2);
    mpu_test.az = Signed16(data + 4); mpu_test.temperature_raw = Signed16(data + 6);
    mpu_test.gx = Signed16(data + 8); mpu_test.gy = Signed16(data + 10);
    mpu_test.gz = Signed16(data + 12);
    mpu_test.ax_g = mpu_test.ax / 16384.0f;
    mpu_test.ay_g = mpu_test.ay / 16384.0f;
    mpu_test.az_g = mpu_test.az / 16384.0f;
    mpu_test.gx_dps = mpu_test.gx / MPU_GYRO_LSB_PER_DPS;
    mpu_test.gy_dps = mpu_test.gy / MPU_GYRO_LSB_PER_DPS;
    mpu_test.gz_dps = mpu_test.gz / MPU_GYRO_LSB_PER_DPS;
    mpu_test.temperature_c = mpu_test.temperature_raw / 340.0f + 36.53f;
    ++mpu_test.samples;
    mpu_test.valid = 1;
    return HAL_OK;
}
void MPU_Test_Task(void)
{
    uint32_t now=HAL_GetTick();
    if(!mpu_test.ready || now-last_read<100U) return;
    last_read=now;
    (void)MPU_Test_ReadNow(100U);
}