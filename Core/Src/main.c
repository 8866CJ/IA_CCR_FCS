/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "../../Custom_Drivers/LSM6DS3TR/LSM6DS3TR.h"
#include "../../Custom_Drivers/BMP581/BMP581.h"
#include "../../Custom_Drivers/W25Q128JVSIQ/W25Q128JVSIQ.h"
#include "../../Custom_Drivers/FlightControl/FlightControl.h"
#include "../../Custom_Drivers/FlightLog/FlightLog.h"
#include "../../Custom_Drivers/RadioLink/RadioLink.h"
#include "../../Custom_Drivers/Servo/Servo.h"
#include "../../Custom_Drivers/UsbLog/UsbLog.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LSM6DS3TR_I2C_ADDRESS 0x6A  // 7 bit, SA0 is tied low on the board
#define LOOP_MS             10      // 100 Hz
#define TELEMETRY_EVERY     5       // loops, 20 Hz
#define IMU_FAIL_LIMIT      5       // failed reads in a row before we stop asking
#define BARO_FAIL_LIMIT     3
#define BARO_SILENT_MS      500     // no new sample for this long = broken
#define SENSOR_RETRY_MS     2000    // restart a broken sensor this often, never while steering
#define QUICK_RETRY_LOOPS   10      // just try to read a broken sensor again, any time
#define IMU_TIMEOUT_MS      5       // short, so a bad bus can't stall the flight loop
#define GYRO_ZERO_SAMPLES   200     // at 416 Hz, about half a second with the discarded ones
#define GYRO_ZERO_SPREAD    2.0f    // deg/s. Readings further apart than this = not sitting still
#define I2C_BUSY_MAX_MS     2       // bus busy for longer than this = stuck, reset it
#define LOG_MAX_PER_LOOP    3       // flash writes per loop while catching up
#define LOG_BUDGET_MS       3       // no extra writes once the loop has taken this long, so even
                                    // the slowest flash page writes (3 ms each) fit in 10 ms

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static LSM6DS3_t imu;
// Slower than LSM6DS3_ROCKET_CONFIG on purpose: we read at 100 Hz, and 416 Hz makes the chip's
// own filters cut more motor vibration (accel 46 Hz). INT1 goes to PC5, but we poll instead.
static const LSM6DS3_Config_t imu_config = {
  .accel_odr = LSM6DS3_ODR_416, .accel_fs = LSM6DS3_XL_16G,
  .accel_lpf2 = true, .accel_lpf2_cutoff = LSM6DS3_LPF2_ODR_9,
  .gyro_odr = LSM6DS3_ODR_416, .gyro_fs = LSM6DS3_G_2000DPS,
  .int1_drdy = true
};
static BMP581_t barometer;
static W25Q_Handle flash = { &hspi1, FLASH_CS_GPIO_Port, FLASH_CS_Pin, 0 };
static const Servo_t servo_x = { &htim3, TIM_CHANNEL_3, SERVO_X_CENTER_US, SERVO_X_US_PER_DEG,
                                 SERVO_X_DIRECTION, SERVO_MIN_US, SERVO_MAX_US };
static const Servo_t servo_y = { &htim3, TIM_CHANNEL_4, SERVO_Y_CENTER_US, SERVO_Y_US_PER_DEG,
                                 SERVO_Y_DIRECTION, SERVO_MIN_US, SERVO_MAX_US };

static FlightControl flight;
static FlightInputs inputs;         // latest sensor values, rocket axes
static float temperature_c;

static int imu_working;             // 0 = broken, not being polled
static int baro_working;
static int flash_working;
static int imu_fails;
static int baro_fails;
static int flash_fails;
static uint32_t last_baro_ms;
static uint32_t last_retry_ms;
static uint32_t loop_count;

static LogRing log_ring;            // about 10 KB
static SettingsRecord settings_record;
static int settings_pending;        // 1 = write the settings before the next record
static uint32_t dropped_records;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// A sensor that was cut off in the middle of a reply can hold SDA low forever.
// Clocking SCL 9 times lets it finish, then a stop condition frees the bus.
static void free_i2c_bus(void)
{
  GPIO_InitTypeDef pins = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  pins.Pin = GPIO_PIN_6 | GPIO_PIN_7;       // SCL, SDA
  pins.Mode = GPIO_MODE_OUTPUT_OD;
  pins.Pull = GPIO_NOPULL;
  pins.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &pins);

  // each step waits a few microseconds, about 100 kHz or slower
  for (int i = 0; i < 10; i++) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    if (i == 9) {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    }
    for (volatile int wait = 0; wait < 300; wait++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    for (volatile int wait = 0; wait < 300; wait++) {}
  }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
}

// Call before talking to a sensor. A glitch (motor ignition for example) can leave the
// I2C peripheral stuck "busy", which would block both sensors for the rest of the flight.
static int i2c_ready(void)
{
  uint32_t start = HAL_GetTick();

  while (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) {
    if (HAL_GetTick() - start >= I2C_BUSY_MAX_MS) {
      HAL_I2C_Init(&hi2c1);     // resets the peripheral, takes microseconds
      return !__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY);
    }
  }
  return 1;
}

static void start_imu(void)
{
  float gyro_zero[3];

  // Init clears the gyro zero. Keep the one from power-up when restarting the IMU later
  memcpy(gyro_zero, imu.gyro_bias, sizeof(gyro_zero));
  imu_working = LSM6DS3_Init(&imu, &hi2c1, LSM6DS3TR_I2C_ADDRESS, &imu_config) == LSM6DS3_OK;
  memcpy(imu.gyro_bias, gyro_zero, sizeof(gyro_zero));
  imu.timeout_ms = IMU_TIMEOUT_MS;
  imu_fails = 0;
}

// Fails if there is no NEW sample (for example the chip lost power and reset itself),
// so old values are never mistaken for fresh ones
static int get_imu_sample(LSM6DS3_Data_t *sample)
{
  bool accel_new = false;
  bool gyro_new = false;

  return LSM6DS3_DataReady(&imu, &accel_new, &gyro_new) == LSM6DS3_OK && accel_new && gyro_new
      && LSM6DS3_ReadData(&imu, sample) == LSM6DS3_OK;
}

static int try_barometer(uint8_t address)
{
  return BMP581_Init(&barometer, &hi2c1, address) == HAL_OK
      && BMP581_Start10Hz(&barometer) == HAL_OK;
}

static void start_barometer(void)
{
  baro_working = try_barometer(BMP581_I2C_ADDRESS_LOW) || try_barometer(BMP581_I2C_ADDRESS_HIGH);
  baro_fails = 0;
  last_baro_ms = HAL_GetTick();
}

static void read_imu(void)
{
  LSM6DS3_Data_t sample;

  inputs.imu_ok = 0;
  if (!imu_working && loop_count % QUICK_RETRY_LOOPS != 0) {
    return;
  }
  if (i2c_ready() && get_imu_sample(&sample)) {
    const float accel[3] = { sample.ax, sample.ay, sample.az };
    const float gyro[3] = { sample.gx, sample.gy, sample.gz };
    FlightControl_MapImuAxes(accel, inputs.accel_g);
    FlightControl_MapImuAxes(gyro, inputs.gyro_dps);
    inputs.imu_ok = 1;
    imu_working = 1;
    imu_fails = 0;
  } else if (++imu_fails >= IMU_FAIL_LIMIT) {
    imu_working = 0;
  }
}

static void read_barometer(void)
{
  uint8_t ready = 0;
  float pressure;
  float temperature;

  inputs.baro_new = 0;
  if (!baro_working && loop_count % QUICK_RETRY_LOOPS != QUICK_RETRY_LOOPS / 2) {
    return;     // half way between the IMU's tries, so one loop never waits for both
  }
  HAL_StatusTypeDef result = i2c_ready() ? BMP581_IsDataReady(&barometer, &ready) : HAL_ERROR;
  if (result == HAL_OK && ready) {
    result = BMP581_Read(&barometer, &pressure, &temperature);
  }
  if (result != HAL_OK) {
    if (++baro_fails >= BARO_FAIL_LIMIT) {
      baro_working = 0;
    }
    return;
  }
  baro_fails = 0;
  if (ready) {
    inputs.pressure_pa = pressure;
    temperature_c = temperature;
    inputs.baro_new = 1;
    baro_working = 1;
    last_baro_ms = inputs.time_ms;
  } else if (inputs.time_ms - last_baro_ms >= BARO_SILENT_MS) {
    baro_working = 0;
  }
}

// For a sensor that needs its settings again. Never while steering, because
// starting one can block for over 100 ms.
static void retry_broken_sensors(void)
{
  if (flight.state == POWERED_ASCENT || (imu_working && baro_working)
      || inputs.time_ms - last_retry_ms < SENSOR_RETRY_MS) {
    return;
  }
  last_retry_ms = inputs.time_ms;
  free_i2c_bus();
  HAL_I2C_DeInit(&hi2c1);   // so the init below also gives the pins back to I2C
  HAL_I2C_Init(&hi2c1);
  if (!i2c_ready()) {
    return;                 // still stuck, don't waste time on both sensors
  }
  // LSM6DS3_Init waits 20 ms before it notices a missing chip, so ask for its ID first
  uint8_t id;
  if (!imu_working && LSM6DS3_ReadRegs(&imu, LSM6DS3_REG_WHO_AM_I, &id, 1) == LSM6DS3_OK) {
    start_imu();
  }
  if (!baro_working) {
    start_barometer();
  }
}

static uint8_t status_flags(void)
{
  uint8_t flags = 0;

  if (flight.armed)    flags |= FLAG_ARMED;
  if (inputs.imu_ok)   flags |= FLAG_IMU_OK;
  if (baro_working)    flags |= FLAG_BARO_OK;
  if (flash_working)   flags |= FLAG_FLASH_OK;
  if (flash_working && flight.state != PAD_IDLE && !flight.landed) flags |= FLAG_LOGGING;
  if (flight.pid[0].saturated || flight.pid[1].saturated)          flags |= FLAG_GIMBAL_AT_LIMIT;
  if (FC_ORIENTATION_IS_PLACEHOLDER)                               flags |= FLAG_ORIENTATION_PLACEHOLDER;
  return flags;
}

static void count_dropped(void)
{
  if (dropped_records < 0xFFFF) {
    dropped_records++;
  }
}

// 1 = the oldest record in the ring belongs in flash. In PAD_IDLE only records left from
// a flight do (after a false launch), so the ring keeps the last second before launch.
static int records_waiting(void)
{
  const FlightRecord *oldest = LogRing_Oldest(&log_ring);

  return oldest != NULL && (flight.state != PAD_IDLE || oldest->state != PAD_IDLE);
}

// Writes the oldest waiting records to flash
static void write_log_to_flash(uint32_t loop_start_ms)
{
  if (UsbLog_Erasing()) {
    return;     // the chip is busy (a launch in the middle of an erase), the ring holds 1 s
  }
  for (int i = 0; i < LOG_MAX_PER_LOOP && flash_working && records_waiting(); i++) {
    if (i > 0 && HAL_GetTick() - loop_start_ms >= LOG_BUDGET_MS) {
      break;
    }
    const void *data = &settings_record;
    uint32_t length = sizeof(settings_record);
    if (!settings_pending) {
      data = LogRing_Oldest(&log_ring);
      length = sizeof(FlightRecord);
    }

    if (W25Q_LogData(&flash, data, length) == HAL_OK) {
      flash_fails = 0;
    } else {
      count_dropped();
      if (++flash_fails >= 3) {
        flash_working = 0;      // full or broken: stop trying, keep flying
      }
    }

    if (settings_pending) {
      settings_pending = 0;
    } else {
      LogRing_Pop(&log_ring);
    }
  }
}

static void add_log_record(void)
{
  FlightRecord record = {0};

  record.type = RECORD_TYPE_FLIGHT;
  record.version = FLIGHT_LOG_VERSION;
  record.state = (uint8_t)flight.state;
  record.flags = status_flags();
  record.time_ms = inputs.time_ms;
  record.dropped_records = (uint16_t)dropped_records;
  record.dt_ms = (uint16_t)(inputs.dt_s * 1000.0f + 0.5f);
  record.saturation = (uint8_t)(flight.pid[0].saturated | (flight.pid[1].saturated << 1));
  record.baro_new = (uint8_t)inputs.baro_new;
  record.command_id = flight.last_command_id;
  record.command_result = flight.last_command_result;
  for (int i = 0; i < 3; i++) {
    record.accel_g[i] = inputs.accel_g[i];
    record.gyro_dps[i] = inputs.gyro_dps[i];
  }
  record.pressure_pa = inputs.pressure_pa;
  record.temperature_c = temperature_c;
  record.altitude_m = flight.altitude_m;
  for (int i = 0; i < 2; i++) {
    record.gyro_filtered_dps[i] = flight.rate_filtered_dps[i];
    record.tilt_deg[i] = flight.tilt_deg[i];
    record.p_deg[i] = flight.pid[i].p;
    record.i_deg[i] = flight.pid[i].i;
    record.d_deg[i] = flight.pid[i].d;
    record.gimbal_deg[i] = flight.gimbal_deg[i];
  }

  // Overwriting the oldest record is normal on the pad, in flight it's a lost record
  if (LogRing_Push(&log_ring, &record) && flight.state != PAD_IDLE) {
    count_dropped();
  }
}

static void send_telemetry(void)
{
  static uint16_t sequence;
  Telemetry t = {0};

  t.sequence = sequence++;
  t.time_ms = inputs.time_ms;
  t.state = (uint8_t)flight.state;
  t.flags = status_flags();
  for (int i = 0; i < 3; i++) {
    t.accel_g[i] = inputs.accel_g[i];
    t.gyro_dps[i] = inputs.gyro_dps[i];
  }
  t.altitude_m = flight.altitude_m;
  t.pressure_pa = inputs.pressure_pa;
  t.temperature_c = temperature_c;
  for (int i = 0; i < 2; i++) {
    t.tilt_deg[i] = flight.tilt_deg[i];
    t.gimbal_deg[i] = flight.gimbal_deg[i];
  }
  t.command_id = flight.last_command_id;
  t.command_result = flight.last_command_result;
  RadioLink_SendTelemetry(&t);
}

// 1 = there is space for another record
static int flash_has_room(void)
{
  return flash.next_log_address + sizeof(FlightRecord) + 1 <= W25Q_TOTAL_SIZE;
}

// Download and erase over USB. Does nothing much unless a computer is asking.
static void service_usb(void)
{
  UsbLogStatus status;

  status.state = (uint8_t)flight.state;
  status.flags = status_flags();
  status.landed = flight.landed;
  status.armed = flight.armed;
  status.log_waiting = flash_working && records_waiting();
  if (UsbLog_Service(&status)) {    // an erase ended: log to the chip (again)
    flash_working = UsbLog_ChipWorking() && flash_has_room();
    flash_fails = 0;
  }
}

// Slow blink = all sensors and flash ok, fast blink = something failed
static void update_status_led(void)
{
  uint32_t half_period_ms = (imu_working && baro_working && flash_working) ? 500 : 100;

  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                    ((inputs.time_ms / half_period_ms) & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  // Centre the gimbal first. The release servo (TIM3 CH2) is deliberately not started.
  Servo_Start(&servo_x);
  Servo_Start(&servo_y);

  FlightControl_Init(&flight);      // PAD_IDLE, disarmed
  RadioLink_Init(&huart2);

  // A missing or full flash chip is not fatal, we just fly without logging
  int flash_found = W25Q_Init(&flash) == HAL_OK;
  flash_working = flash_found && flash_has_room();
  UsbLog_Init(&flash, flash_found);     // a full chip can still be downloaded and erased

  start_imu();
  if (imu_working) {
    // Only here, never in flight: it blocks. If the rocket is moving the zero stays at 0
    LSM6DS3_CalibrateGyro(&imu, GYRO_ZERO_SAMPLES, GYRO_ZERO_SPREAD);
  }
  start_barometer();

  uint32_t next_loop_ms = HAL_GetTick();
  uint32_t last_loop_ms = next_loop_ms;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - next_loop_ms) < 0) {
      // spare time makes downloads fast. Not in the last millisecond, so no pass starts late.
      if (next_loop_ms - now > 1) {
        service_usb();
      }
      continue;
    }
    next_loop_ms += LOOP_MS;
    if ((int32_t)(now - next_loop_ms) >= 0) {
      next_loop_ms = now + LOOP_MS;     // fell behind: carry on from here, don't run a burst
    }
    inputs.time_ms = now;
    inputs.dt_s = (float)(now - last_loop_ms) * 0.001f;
    if (inputs.dt_s > 0.05f) {
      inputs.dt_s = 0.05f;              // one long pause must not jolt the PID
    }
    last_loop_ms = now;

    read_imu();
    read_barometer();

    uint8_t command_id;
    uint8_t command;
    while (RadioLink_GetCommand(&command_id, &command)) {
      FlightControl_HandleCommand(&flight, command_id, command);
    }

    FlightState previous_state = flight.state;
    FlightControl_Update(&flight, &inputs);

    Servo_Write(&servo_x, flight.gimbal_deg[0] * SERVO_X_DEG_PER_GIMBAL_DEG);
    Servo_Write(&servo_y, flight.gimbal_deg[1] * SERVO_Y_DEG_PER_GIMBAL_DEG);

    if (previous_state != POWERED_ASCENT && flight.state == POWERED_ASCENT) {
      FlightLog_MakeSettings(&settings_record, now, LOOP_MS);
      settings_pending = 1;

      /* >>> GIMBAL RELEASE SERVO GOES HERE (Sai Yajwin and Rutvik) <<<
       * This runs when a launch is detected. After a bump on the pad that looked
       * like a launch, it runs again for the real one.
       * PB5 = TIM3 CH2 is already configured but its PWM is NOT started.
       * Plan from the task sheet: hold at 90 deg before launch (Servo_Start and
       * a write in USER CODE 2 above), go to 0 deg here.
       * Check first: a DS150CLHV only reaches 75 deg either side of centre, so
       * "90 -> 0" must be 90 deg of travel such as +45 -> -45 (2000 -> 1000 us).
       * A false launch returns to PAD_IDLE, decide whether to re-latch then. */
    }

    // drain before adding, so there is room in the full prelaunch ring at launch
    write_log_to_flash(now);
    if (!flight.landed) {
      add_log_record();
    }

    if (++loop_count % TELEMETRY_EVERY == 0) {
      send_telemetry();
    }
    service_usb();
    update_status_led();
    retry_broken_sensors();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */
  free_i2c_bus();

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 84-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 5000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : STATUS_LED_Pin */
  GPIO_InitStruct.Pin = STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STATUS_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : FLASH_CS_Pin */
  GPIO_InitStruct.Pin = FLASH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FLASH_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IMU_INT1_Pin IMU_INT2_Pin BARO_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT1_Pin|IMU_INT2_Pin|BARO_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
