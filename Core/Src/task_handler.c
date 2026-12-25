/**
  ******************************************************************************
  * @file           : task_handler.c
  * @brief          : FreeRTOS Task Handler & Application Tasks for Heuristic-01
  *                   - TaskHandler_Init (Queue & Task Creation)
  *                   - tof_task
  *                   - imu_task
  *                   - vJoystickTask
  *                   - vMotorController
  *                   - vLocalNavigationTask
  *                   - xOrientationCheckTask
  *                   - main_task
  *                   - vTelemetryTask
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "task_handler.h"
#include "maze_map.h"

/* --- RTOS Queues & Active Task Handles --- */
QueueHandle_t xUartRxQueue;                     /* USART1 RX command queue (5x32 B) | W: HAL_UART_RxCpltCallback (sys_comm.c) | R: main_task */
static QueueHandle_t xTofQueue;                 /* Latest ToF range snapshot (1x tof_pack_t) | W: tof_task | R: vLocalNavigationTask, vTelemetryTask */
static QueueHandle_t xImuQueue;                 /* Latest IMU/Mag snapshot (1x imu_pack_t) | W: imu_task | R: vLocalNavigationTask, xOrientationCheckTask, vMotionCalTask */
static QueueHandle_t xTelemetryQueue;           /* Latest nav command snapshot (1x telemetry_pack_t) | W: vLocalNavigationTask | R: vTelemetryTask */
static QueueHandle_t xJoystickQueue;            /* Joystick S:/T: packet queue (5x32 B) | W: main_task | R: vJoystickTask */

static TaskHandle_t motor_task_handler = NULL;     /* Target for wheel tick notifications | W: TaskHandler_Init | R: Notify_MotorTargets */
static TaskHandle_t telemetry_task_handler = NULL; /* On-demand vTelemetryTask handle | W: Start_DynamicTask, SelfDelete_IfDisabled | R: main_task (TEL) */
static TaskHandle_t joystick_task_handler = NULL;  /* On-demand vJoystickTask handle | W: Start_DynamicTask, SelfDelete_IfDisabled | R: main_task (J) */
static TaskHandle_t heading_task_handler = NULL;   /* On-demand vHeadingTestTask handle | W: Start_DynamicTask, SelfDelete_IfDisabled | R: main_task (HT) */
static TaskHandle_t motioncal_task_handler = NULL; /* On-demand vMotionCalTask handle | W: Start_DynamicTask, SelfDelete_IfDisabled | R: main_task (MC) */

/* --- IMU & Heading State --- */
static volatile float g_current_heading_rad = 0.0f; /* Drift-free yaw [rad, -pi..pi] | W: imu_task via set_current_heading_rad | R: vMotorController, vHeadingTestTask, vTelemetryTask, main_task */
static volatile float g_target_heading_rad = 0.0f;  /* Active target yaw [rad, -pi..pi] | W: main_task via set_target_heading_rad | R: vHeadingTestTask, vTelemetryTask */
static volatile float g_current_gyro_z_rads = 0.0f; /* Calibrated gyro Z rate [rad/s] | W: imu_task via set_current_gyro_z_rads | R: vHeadingTestTask, vTelemetryTask */
static volatile float gyro_z_scale = 1.011f;        /* Empirical gyro Z scale factor [unitless] | W: main_task (gs) | R: imu_task */
static volatile float imu_comp_alpha = 1.0f;        /* Complementary filter alpha (1.0=gyro-only) | W: main_task (ha) | R: imu_task */
static volatile bool  imu_heading_ready = false;    /* True after boot gyro/mag bias cal | W: imu_task | R: vMotorController, vTelemetryTask, main_task */
static volatile bool  recal_imu_flag = false;       /* Request IMU bias recalibration | W: main_task (gc), imu_task | R: imu_task */
static volatile bool  reset_heading_flag = false;   /* Request heading reset to requested_heading_deg | W: set_heading_deg (hr,1), imu_task | R: imu_task */
static volatile float requested_heading_deg = 0.0f; /* Heading reset value [deg] | W: set_heading_deg | R: imu_task */
static volatile bool  mag_diff_sr_enabled = false;  /* Mag 50 Hz diff SET/RESET vs 100 Hz AUTO_SR | W: main_task (sr) | R: imu_task */
static volatile bool  mag_degauss_flag = false;     /* Request on-demand mag degauss | W: main_task (dg), imu_task | R: imu_task */
static volatile bool  heading_diag_enabled = false; /* 25 Hz 6-channel drift stream toggle | W: main_task (HD) | R: imu_task */

/* --- Mode, Safety & Heading-Test Flags --- */
volatile bool heading_test_enabled = false;         /* Heading test task active | W: main_task (HT/J/T), ota_receiver.c | R: vHeadingTestTask, vLocalNavigationTask, vTelemetryTask, main_task */
volatile bool motioncal_stream_enabled = false;     /* MotionCal raw stream active | W: main_task (MC), ota_receiver.c | R: vMotionCalTask, imu_task */
volatile bool telemetry_enabled = false;            /* Binary CRC-16 telemetry active | W: main_task (TEL), ota_receiver.c | R: vTelemetryTask */
static volatile bool  testmode = false;             /* Open-loop constant wheel speed test | W: main_task (T/HT) | R: vMotorController, vHeadingTestTask, vTelemetryTask */
static volatile bool  is_robot_flipped = false;     /* Upside-down safety latch (acc_z < -7 m/s^2) | W: xOrientationCheckTask | R: vMotorController, vHeadingTestTask, vTelemetryTask, main_task */
static volatile float user_target_speed_ms = 0.0f;  /* Testmode wheel setpoint [m/s] | W: main_task (s/v/T) | R: vMotorController */
static volatile float heading_test_trim_sign = -1.0f; /* Heading PID trim polarity (+/-1) | W: main_task (hs) | R: vHeadingTestTask */
static volatile bool  heading_test_reset_filt = false;/* Zero heading PID/LPF state on next tick | W: main_task (HT/M,1), vHeadingTestTask | R: vHeadingTestTask */
static const float heading_test_base_speed_mps = 0.200f; /* Heading test nominal forward speed [m/s] | W: const | R: main_task, vHeadingTestTask */

/* --- Wheel Calibration & Telemetry Snapshots --- */
static volatile float   g_wheel_scale_A = 1.00f;    /* Motor A rolling circumference scale [unitless] | W: main_task (ws) | R: vMotorController */
static volatile float   g_wheel_scale_B = 1.00f;    /* Motor B rolling circumference scale [unitless] | W: main_task (ws) | R: vMotorController */
static volatile int16_t g_last_enc_a = 0;           /* Latest 10 ms encoder A delta [ticks] | W: vMotorController | R: vTelemetryTask */
static volatile int16_t g_last_enc_b = 0;           /* Latest 10 ms encoder B delta [ticks] | W: vMotorController | R: vTelemetryTask */
static tof_pack_t       g_latest_tof = {0, 0, 0};   /* Cached ToF sample when xTofQueue popped [mm] | W: tof_task | R: vTelemetryTask */
static volatile bool    g_tof_valid = false;        /* True once g_latest_tof has a valid sample | W: tof_task | R: vTelemetryTask */


/* ==========================================================================
 * QUEUE & TASK INITIALIZATION
 * ========================================================================== */

/* Set to 1 to run tof_task in standalone isolation; 0 runs the 6 core tasks (test tasks created on demand) */
#define TOF_ISOLATION_TEST 0

BaseType_t TaskHandler_Init(void)
{
    BaseType_t status;

    SysComm_Init();
    mazeInit();
    xTofQueue = xQueueCreate(1, sizeof(tof_pack_t));
    xImuQueue = xQueueCreate(1, sizeof(imu_pack_t));
    xTelemetryQueue = xQueueCreate(1, sizeof(telemetry_pack_t));
    xUartRxQueue = xQueueCreate(5, 32);
    xJoystickQueue = xQueueCreate(5, 32);


    status = xTaskCreate(tof_task, "TOFTask", 512, NULL, 2, NULL);
#if !TOF_ISOLATION_TEST
    status = xTaskCreate(imu_task, "IMUTask", 512, NULL, 3, NULL);
    status = xTaskCreate(main_task, "MainTask", 512, NULL, 2, NULL);
    status = xTaskCreate(xOrientationCheckTask, "orientationtask", 256, NULL, 1, NULL);
    status = xTaskCreate(vLocalNavigationTask, "LocalNav", 512, NULL, 2, NULL);
    status = xTaskCreate(vMotorController, "motorCtrl", 512, NULL, 3, &motor_task_handler);
    /* Test/utility tasks (vHeadingTestTask, vMotionCalTask, vJoystickTask, vTelemetryTask)
     * are created on demand from main_task (HT,1 / MC,1 / J,1 / TEL,1) and self-delete on disable. */
#endif
    printf("Initialised TASKS%s | Free heap: %u B\r\n",
           TOF_ISOLATION_TEST ? " (TOF ISOLATION TEST)" : "",
           (unsigned)xPortGetFreeHeapSize());

    return status;
}

/* ==========================================================================
 * INTERNAL HELPERS
 * ========================================================================== */

static void Notify_MotorTargets(int16_t ticks_A, int16_t ticks_B)
{
    uint32_t packed_value = ((uint32_t)(uint16_t)ticks_A << 16) | (uint16_t)ticks_B;
    xTaskNotify(motor_task_handler, packed_value, eSetValueWithOverwrite);
}

static bool Start_DynamicTask(volatile bool *flag,
                              TaskHandle_t *handle,
                              TaskFunction_t fn,
                              const char *name,
                              uint16_t stack,
                              UBaseType_t prio)
{
    taskENTER_CRITICAL();
    *flag = true;
    bool need_create = (*handle == NULL);
    taskEXIT_CRITICAL();

    if (need_create) {
        if (xTaskCreate(fn, name, stack, NULL, prio, handle) != pdPASS) {
            *flag = false;
            *handle = NULL;
            printf("ERROR: Failed to create %s (free heap: %u B)\r\n",
                   name, (unsigned)xPortGetFreeHeapSize());
            return false;
        }
    }
    return true;
}

static void SelfDelete_IfDisabled(volatile bool *flag, TaskHandle_t *handle, const char *exit_msg)
{
    taskENTER_CRITICAL();
    if (!(*flag)) {
        *handle = NULL;
        taskEXIT_CRITICAL();
        printf("%s\r\n", exit_msg);
        vTaskDelete(NULL);
    }
    taskEXIT_CRITICAL();
}

void makeGrid(int rows, int col){

}

/* ==========================================================================
 * FREERTOS TASKS
 * ========================================================================== */

static int ProcessTofSample(HAL_StatusTypeDef st,
                            uint16_t raw_mm,
                            uint8_t range_status,
                            uint16_t signal_raw,
                            int prev_mm,
                            uint8_t *err_count,
                            VL53L0X_Dev_t *dev,
                            const char *name)
{
    if (st == HAL_OK) {
        *err_count = 0U;
        if (range_status == 11U) {
            if (raw_mm < 20U)  return 20;
            if (raw_mm > 500U) return 500;
            return (int)raw_mm;
        }
        /* Optical failure (RangeStatus != 11): high return signal (>2.0 MCPS = >256 Q9.7)
         * means close object blinding lens (<25 mm); weak return means open space (no wall).
         * Never trigger a hardware XSHUT reset for optical RangeStatus != 11. */
        return (signal_raw > 256U) ? 20 : 500;
    }

    /* Actual I2C fault / timeout: hold last valid distance instead of injecting a fake 20 mm wall */
    (*err_count)++;
    printf("%s I2C %s (err=%u)\r\n", name, (st == HAL_TIMEOUT) ? "timeout" : "fault", (unsigned)(*err_count));
    if (*err_count > 3U) {
        printf("Reset Trig %s\r\n", name);
        Reset_Locked_Sensor(dev);
        *err_count = 0U;
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    return prev_mm;
}

void tof_task(void *parameters) {
    (void)parameters;
    tof_pack_t tof_processed;
#if TOF_ISOLATION_TEST
    vTaskDelay(pdMS_TO_TICKS(500));
#else
    vTaskDelay(pdMS_TO_TICKS(3000));
#endif
    VL53L0X_Init_All();
    vTaskDelay(pdMS_TO_TICKS(25)); /* Allow first 20 ms continuous sample to complete before polling */

    // Initialize variables as integers
    int filt_left = 100;
    int filt_front = 200;
    int filt_right = 100;

    // Error tracking counters to trigger recovery only on real I2C faults/timeouts
    uint8_t err_count_R = 0, err_count_F = 0, err_count_L = 0;

    const uint32_t READ_TIMEOUT_MS = 40;
#if TOF_ISOLATION_TEST
    uint32_t prev_us = 0U;
    uint32_t tof_loop_cnt = 0U;
    bool hz_init = false;
#endif

    while (1) {
        uint16_t raw_s1 = 0, raw_s2 = 0, raw_s3 = 0;
        uint8_t  rstat_s1 = 0, rstat_s2 = 0, rstat_s3 = 0;
        uint16_t sig_s1 = 0, sig_s2 = 0, sig_s3 = 0;
        HAL_StatusTypeDef st1, st2, st3;

        // --- Read Right, Front, Left back-to-back on 400 kHz I2C (~1.5 ms total) ---
        st1 = VL53L0X_ReadRangeStatusPolled(sensor1.addr, &raw_s1, &rstat_s1, &sig_s1, READ_TIMEOUT_MS);
        filt_right = ProcessTofSample(st1, raw_s1, rstat_s1, sig_s1, filt_right, &err_count_R, &sensor1, "sen1");

        st2 = VL53L0X_ReadRangeStatusPolled(sensor2.addr, &raw_s2, &rstat_s2, &sig_s2, READ_TIMEOUT_MS);
        filt_front = ProcessTofSample(st2, raw_s2, rstat_s2, sig_s2, filt_front, &err_count_F, &sensor2, "sen2");

        st3 = VL53L0X_ReadRangeStatusPolled(sensor3.addr, &raw_s3, &rstat_s3, &sig_s3, READ_TIMEOUT_MS);
        filt_left = ProcessTofSample(st3, raw_s3, rstat_s3, sig_s3, filt_left, &err_count_L, &sensor3, "sen3");

        // Pack values directly into integers (cos(34deg) ≈ 0.829, so we scale it or cast the result to int)
        tof_processed.x_front = filt_front;
        tof_processed.y_right = (int)((float)filt_right * 0.829f); // 0.829 is cos(34°)
        tof_processed.y_left  = (int)((float)filt_left  * 0.829f);

#if TOF_ISOLATION_TEST
        if (!hz_init) {
            prev_us = get_us();
            hz_init = true;
        } else if (++tof_loop_cnt >= 5U) {
            uint32_t dt_us = Elapsed_us(&prev_us);
            float hz = (dt_us > 0U) ? ((float)tof_loop_cnt * 1000000.0f / (float)dt_us) : 0.0f;
            tof_loop_cnt = 0U;
            printf("%.1fHz | L:%3d(r=%u st=%u sg=%u) | F:%3d(r=%u st=%u sg=%u) | R:%3d(r=%u st=%u sg=%u)\r\n",
                   hz,
                   filt_left,  (unsigned)raw_s3, (unsigned)rstat_s3, (unsigned)sig_s3,
                   filt_front, (unsigned)raw_s2, (unsigned)rstat_s2, (unsigned)sig_s2,
                   filt_right, (unsigned)raw_s1, (unsigned)rstat_s1, (unsigned)sig_s1);
        }
#endif

        taskENTER_CRITICAL();
        g_latest_tof = tof_processed;
        g_tof_valid = true;
        taskEXIT_CRITICAL();

        xQueueOverwrite(xTofQueue, &tof_processed);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

static float wrap_deg_360(float deg)
{
    while (deg < 0.0f)    deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

static float wrap_deg_180(float deg)
{
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

void set_heading_deg(float new_deg)
{
    requested_heading_deg = new_deg;
    reset_heading_flag = true;
}

void imu_task(void *parameters)
{
    (void)parameters;

    static MMC5983MA_t myMag;               /* SPI1 mag driver state (.bss, owned solely by imu_task) | W: imu_task | R: imu_task */
    static ISM330DHCX_Object_t ism330dhcx_obj; /* SPI1 IMU driver state (.bss, owned solely by imu_task) | W: imu_task | R: imu_task */
    imu_pack_t imu_data = {0};
    ISM330DHCX_Axes_t gyro_data = {0};
    ISM330DHCX_Axes_t acc_data = {0};

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);  // ISM CS
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);  // Mag CS

    ISM330DHCX_IO_t io_ctx = {0};
    io_ctx.BusType  = ISM330DHCX_SPI_4WIRES_BUS;
    io_ctx.Address  = 0;
    io_ctx.Init     = BSP_SPI1_Init;
    io_ctx.DeInit   = BSP_SPI1_DeInit;
    io_ctx.WriteReg = BSP_SPI1_WriteReg;
    io_ctx.ReadReg  = BSP_SPI1_ReadReg;
    io_ctx.GetTick  = BSP_GetTick;

    ISM330DHCX_RegisterBusIO(&ism330dhcx_obj, &io_ctx);

    if (ISM330DHCX_Init(&ism330dhcx_obj) != ISM330DHCX_OK) {
        printf("ISM330DHCX Init Failed!\r\n");
    }

    /* Wait for ISM330DHCX software reset to complete (5 ms cap) before writing config */
    uint8_t rst_flag = 1U;
    uint32_t rst_start = HAL_GetTick();
    while ((ism330dhcx_reset_get(&ism330dhcx_obj.Ctx, &rst_flag) == ISM330DHCX_OK) && (rst_flag != 0U)) {
        if ((HAL_GetTick() - rst_start) >= 5U) {
            break;
        }
    }

    /* Explicitly assert core control registers after SW reset */
    ism330dhcx_device_conf_set(&ism330dhcx_obj.Ctx, PROPERTY_ENABLE);
    ism330dhcx_block_data_update_set(&ism330dhcx_obj.Ctx, PROPERTY_ENABLE);
    ism330dhcx_auto_increment_set(&ism330dhcx_obj.Ctx, PROPERTY_ENABLE);
    ism330dhcx_i2c_interface_set(&ism330dhcx_obj.Ctx, ISM330DHCX_I2C_DISABLE);

    /* ±500 dps FS (17.50 mdps/LSB), 208 Hz ODR, gyro LPF1 enabled with XTREME (~32 Hz @ 208 Hz), DRDY mask */
    ISM330DHCX_GYRO_SetFullScale(&ism330dhcx_obj, 500);
    ISM330DHCX_GYRO_SetOutputDataRate(&ism330dhcx_obj, 208.0f);
    ism330dhcx_gy_filter_lp1_set(&ism330dhcx_obj.Ctx, PROPERTY_ENABLE);
    ism330dhcx_gy_lp1_bandwidth_set(&ism330dhcx_obj.Ctx, ISM330DHCX_XTREME);
    ism330dhcx_drdy_mask_set(&ism330dhcx_obj.Ctx, PROPERTY_ENABLE);

    ISM330DHCX_ACC_Enable(&ism330dhcx_obj);
    ISM330DHCX_GYRO_Enable(&ism330dhcx_obj);

    /* Clear 70 ms MEMS gyro power-down turn-on transient + LPF1 settling before bias calibration */
    vTaskDelay(pdMS_TO_TICKS(200));

    printf("Mag Init Started \r\n");
    if (MMC5983_Init(&myMag, &hspi1, CS2_GPIO_Port, CS2_Pin) != MMC5983MA_OK) {
        printf("Magnetometer Init Failed!\r\n");
    }

    /* Clean soft reset (15 ms) so silicon matches shadow regs, 800 Hz BW, explicit RESET->SET degauss */
    MMC5983_SoftReset(&myMag);
    MMC5983_SetFilterBandwidth(&myMag, 800);
    MMC5983_PerformResetOperation(&myMag);
    MMC5983_PerformSetOperation(&myMag);
    if (!mag_diff_sr_enabled) {
        MMC5983_EnableAutomaticSetReset(&myMag);
    }
    // Keep continuous mode OFF when using GetMeasurementXYZ
    printf("Mag init successful \r\n");

    uint32_t rawX = 0, rawY = 0, rawZ = 0;
    double initial_wrld_heading = -1000.0;
    double wrld_heading = 0.0;

    // Complementary filter & stillness-gated gyro/mag boot calibration state
    const uint16_t BIAS_SAMPLES = 150;  // 1.5 s stationary calibration window

    float gyro_z_bias_dps = 0.0f;
    double gyro_bias_sum = 0.0;
    double acc_x_sum = 0.0;
    double acc_y_sum = 0.0;
    double acc_z_sum = 0.0;
    float boot_roll_deg = 0.0f;
    float boot_pitch_deg = 0.0f;
    float gx_ema = 0.0f;
    float gy_ema = 0.0f;
    float gz_ema = 0.0f;
    uint16_t still_ticks = 0U;
    uint16_t gyro_bias_count = 0;
    float gz_min = 0.0f;
    float gz_max = 0.0f;
    bool gyro_bias_ready = false;
    bool mag_bias_ready = false;
    uint16_t mag_bias_count = 0;
    double mag_x_sum = 0.0;
    double mag_y_sum = 0.0;
    double mag_norm_sum = 0.0;
    float initial_mag_norm_uT = 0.0f;
    float fused_heading_deg = 0.0f;
    float gyro_only_deg = 0.0f;
    float mag_rel_deg = 0.0f;
    float mag_norm_uT = 0.0f;
    bool heading_init = false;
    uint32_t cal_msg_ticks = 0;
    bool prev_diff_sr = mag_diff_sr_enabled;
    bool diff_sr_expect_reset = false;
    float diff_set_uT[3] = {0.0f, 0.0f, 0.0f};

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    uint32_t last_us = get_us();
    uint32_t print_divider = 0;
    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        /* Handle on-demand IMU recalibration request ("gc" when disarmed) */
        if (recal_imu_flag) {
            recal_imu_flag = false;
            gyro_bias_ready = false;
            mag_bias_ready = false;
            heading_init = false;
            imu_heading_ready = false;
            gyro_bias_count = 0;
            gyro_bias_sum = 0.0;
            acc_x_sum = 0.0;
            acc_y_sum = 0.0;
            acc_z_sum = 0.0;
            boot_roll_deg = 0.0f;
            boot_pitch_deg = 0.0f;
            gx_ema = 0.0f;
            gy_ema = 0.0f;
            gz_ema = 0.0f;
            still_ticks = 0U;
            gz_min = 0.0f;
            gz_max = 0.0f;
            mag_bias_count = 0;
            mag_x_sum = 0.0;
            mag_y_sum = 0.0;
            mag_norm_sum = 0.0;
            initial_mag_norm_uT = 0.0f;
            fused_heading_deg = 0.0f;
            gyro_only_deg = 0.0f;
            cal_msg_ticks = 0;
            printf(">>> IMU Recalibration Started: keep robot still... <<<\r\n");
        }

        /* Handle on-demand magnetometer degauss + bridge offset measurement ("dg", SPI1 owned solely by imu_task) */
        if (mag_degauss_flag) {
            mag_degauss_flag = false;
            float field_uT[3] = {0.0f, 0.0f, 0.0f};
            float off_uT[3]   = {0.0f, 0.0f, 0.0f};
            bool want_auto_sr = !mag_diff_sr_enabled;
            if (MMC5983_DegaussAndMeasureOffset(&myMag, field_uT, off_uT, want_auto_sr)) {
                float b_norm = sqrtf((field_uT[0] * field_uT[0]) +
                                     (field_uT[1] * field_uT[1]) +
                                     (field_uT[2] * field_uT[2]));
                printf(">>> Mag Degauss Done | Bridge Offset (uT): X=%.2f Y=%.2f Z=%.2f | Field (uT): X=%.2f Y=%.2f Z=%.2f | |B|=%.1f <<<\r\n",
                       off_uT[0], off_uT[1], off_uT[2],
                       field_uT[0], field_uT[1], field_uT[2],
                       b_norm);
            } else {
                printf(">>> Mag Degauss Failed (SPI/timeout) <<<\r\n");
            }
            diff_sr_expect_reset = false;
        }

        /* Handle live sr,1 / sr,0 mode transitions inside imu_task (SPI1 thread-safe) */
        bool diff_sr_now = mag_diff_sr_enabled;
        if (diff_sr_now != prev_diff_sr) {
            prev_diff_sr = diff_sr_now;
            diff_sr_expect_reset = false;
            if (diff_sr_now) {
                MMC5983_DisableAutomaticSetReset(&myMag);
            } else {
                MMC5983_PerformSetOperation(&myMag);
                MMC5983_EnableAutomaticSetReset(&myMag);
            }
        }

        /* Actual elapsed dt from DWT microsecond timer (handles ~44.74 s rollover cleanly) */
        float dt = Elapsed_dt_s(&last_us, 0.010f, 0.002f, 0.050f);

        // 1. Read IMU (Accel & Gyro)
        float gz_dps_clean = 0.0f;
        bool imu_ok = (ISM330DHCX_GYRO_GetAxes(&ism330dhcx_obj, &gyro_data) == ISM330DHCX_OK &&
                       ISM330DHCX_ACC_GetAxes(&ism330dhcx_obj, &acc_data) == ISM330DHCX_OK);

        if (imu_ok) {
            float gx_dps     = gyro_data.x / 1000.0f;
            float gy_dps     = gyro_data.y / 1000.0f;
            float gz_dps_raw = gyro_data.z / 1000.0f;

            imu_data.gyro[0] = gx_dps;
            imu_data.gyro[1] = gy_dps;
            imu_data.gyro[2] = gz_dps_raw;

            imu_data.acc[0] = (acc_data.x / 1000.0f) * 9.80665f;
            imu_data.acc[1] = (acc_data.y / 1000.0f) * 9.80665f;
            imu_data.acc[2] = (acc_data.z / 1000.0f) * 9.80665f;

            if (!gyro_bias_ready) {
                if (gyro_bias_count == 0U) {
                    gz_min = gz_dps_raw;
                    gz_max = gz_dps_raw;
                } else {
                    if (gz_dps_raw < gz_min) gz_min = gz_dps_raw;
                    if (gz_dps_raw > gz_max) gz_max = gz_dps_raw;
                }

                /* Stillness/spread gate: reject hand/table motion during bias capture */
                if ((fabsf(gz_dps_raw) > 10.0f) || ((gz_max - gz_min) > 0.6f)) {
                    gyro_bias_count = 0;
                    gyro_bias_sum = 0.0;
                    acc_x_sum = 0.0;
                    acc_y_sum = 0.0;
                    acc_z_sum = 0.0;
                    gz_min = 0.0f;
                    gz_max = 0.0f;
                    mag_bias_count = 0;
                    mag_x_sum = 0.0;
                    mag_y_sum = 0.0;
                    mag_norm_sum = 0.0;
                    mag_bias_ready = false;
                } else {
                    gyro_bias_sum += (double)gz_dps_raw;
                    acc_x_sum += (double)imu_data.acc[0];
                    acc_y_sum += (double)imu_data.acc[1];
                    acc_z_sum += (double)imu_data.acc[2];
                    if (++gyro_bias_count >= BIAS_SAMPLES) {
                        gyro_z_bias_dps = (float)(gyro_bias_sum / (double)gyro_bias_count);
                        float ax_avg = (float)(acc_x_sum / (double)gyro_bias_count);
                        float ay_avg = (float)(acc_y_sum / (double)gyro_bias_count);
                        float az_avg = (float)(acc_z_sum / (double)gyro_bias_count);
                        boot_roll_deg  = atan2f(ay_avg, az_avg) * (180.0f / (float)M_PI);
                        boot_pitch_deg = atan2f(-ax_avg, sqrtf((ay_avg * ay_avg) + (az_avg * az_avg))) * (180.0f / (float)M_PI);
                        gx_ema = gx_dps;
                        gy_ema = gy_dps;
                        gz_ema = gyro_z_bias_dps;
                        still_ticks = 0U;
                        gyro_bias_ready = true;
                    }
                }
                if (++cal_msg_ticks >= 200U) {
                    cal_msg_ticks = 0U;
                    printf("Hold still for IMU cal...\r\n");
                }
            } else {
                /* Online stationary gyro Z bias tracking (ZUPT): tracks out thermal warm-up drift */
                float odom_v, odom_omega;
                taskENTER_CRITICAL();
                odom_v     = robot_pose.v;
                odom_omega = robot_pose.omega;
                taskEXIT_CRITICAL();

                float ax_mg = (float)acc_data.x;
                float ay_mg = (float)acc_data.y;
                float az_mg = (float)acc_data.z;
                float acc_norm_mg = sqrtf((ax_mg * ax_mg) + (ay_mg * ay_mg) + (az_mg * az_mg));

                bool wheels_stopped   = (fabsf(odom_v) < 0.005f) && (fabsf(odom_omega) < 0.01f);
                bool gyro_z_near_bias = (fabsf(gz_dps_raw - gyro_z_bias_dps) < 0.50f) && (fabsf(gz_dps_raw) < 5.0f);
                bool gyro_quiet       = (fabsf(gz_dps_raw - gz_ema) < 0.25f) &&
                                        (fabsf(gx_dps - gx_ema) < 0.40f) &&
                                        (fabsf(gy_dps - gy_ema) < 0.40f);
                bool acc_1g           = (fabsf(acc_norm_mg - 1000.0f) < 80.0f);

                /* Update short-window EMAs AFTER jitter check so sudden motion trips still_ticks = 0 immediately */
                gx_ema += 0.10f * (gx_dps - gx_ema);
                gy_ema += 0.10f * (gy_dps - gy_ema);
                gz_ema += 0.10f * (gz_dps_raw - gz_ema);

                if (wheels_stopped && gyro_z_near_bias && gyro_quiet && acc_1g) {
                    if (still_ticks < 1000U) {
                        still_ticks++;
                    }
                } else {
                    still_ticks = 0U;
                }

                if (still_ticks >= 50U) {
                    float zupt_alpha = dt / 2.0f;
                    if (zupt_alpha > 0.05f) {
                        zupt_alpha = 0.05f;
                    }
                    gyro_z_bias_dps += zupt_alpha * (gz_dps_raw - gyro_z_bias_dps);
                    gyro_z_bias_dps = ClampFloat(gyro_z_bias_dps, -5.0f, 5.0f);
                    gz_dps_clean = 0.0f;
                } else {
                    gz_dps_clean = (gz_dps_raw - gyro_z_bias_dps) * gyro_z_scale;
                }
            }
        } else {
            still_ticks = 0U;
        }
        set_current_gyro_z_rads(gz_dps_clean * ((float)M_PI / 180.0f));

        // 2. Read Magnetometer (100 Hz AUTO_SR single-shot OR 50 Hz alternating software SET/RESET)
        bool mag_ok = false;
        bool mag_sample_valid = false;
        float uT_x = 0.0f, uT_y = 0.0f, uT_z = 0.0f;

        if (!diff_sr_now) {
            if (MMC5983_GetMeasurementXYZ(&myMag, &rawX, &rawY, &rawZ)) {
                uT_x = MMC5983_RawToMicroTesla(rawX);
                uT_y = MMC5983_RawToMicroTesla(rawY);
                uT_z = MMC5983_RawToMicroTesla(rawZ);
                mag_sample_valid = true;
            }
        } else {
            /* 2-tick alternating SET/RESET: ~1.5-2 ms per tick -> 50 Hz differential output with zero 100 Hz gyro slowdown */
            if (!diff_sr_expect_reset) {
                if (MMC5983_PerformSetOperation(&myMag) &&
                    MMC5983_GetMeasurementXYZ(&myMag, &rawX, &rawY, &rawZ)) {
                    diff_set_uT[0] = MMC5983_RawToMicroTesla(rawX);
                    diff_set_uT[1] = MMC5983_RawToMicroTesla(rawY);
                    diff_set_uT[2] = MMC5983_RawToMicroTesla(rawZ);
                    diff_sr_expect_reset = true;
                }
            } else {
                if (MMC5983_PerformResetOperation(&myMag) &&
                    MMC5983_GetMeasurementXYZ(&myMag, &rawX, &rawY, &rawZ)) {
                    float rst_x = MMC5983_RawToMicroTesla(rawX);
                    float rst_y = MMC5983_RawToMicroTesla(rawY);
                    float rst_z = MMC5983_RawToMicroTesla(rawZ);
                    uT_x = 0.5f * (diff_set_uT[0] - rst_x);
                    uT_y = 0.5f * (diff_set_uT[1] - rst_y);
                    uT_z = 0.5f * (diff_set_uT[2] - rst_z);
                    mag_sample_valid = true;
                }
                diff_sr_expect_reset = false;
            }
        }

        if (mag_sample_valid) {
            // Hard Iron Calibration
            float hi_x = uT_x - offset_x;
            float hi_y = uT_y - offset_y;
            float hi_z = uT_z - offset_z;

            // Soft Iron Calibration
            float cal_x = (hi_x * soft_iron[0][0]) + (hi_y * soft_iron[0][1]) + (hi_z * soft_iron[0][2]);
            float cal_y = (hi_x * soft_iron[1][0]) + (hi_y * soft_iron[1][1]) + (hi_z * soft_iron[1][2]);
            float cal_z = (hi_x * soft_iron[2][0]) + (hi_y * soft_iron[2][1]) + (hi_z * soft_iron[2][2]);

            if (motioncal_stream_enabled) {
                /* Feed raw uncalibrated differential mag values (uT) directly to MotionCal */
                imu_data.mag[0] = uT_x;
                imu_data.mag[1] = uT_y;
                imu_data.mag[2] = uT_z;
            } else {
                imu_data.mag[0] = cal_x;
                imu_data.mag[1] = cal_y;
                imu_data.mag[2] = cal_z;
            }
            mag_norm_uT = sqrtf((cal_x * cal_x) + (cal_y * cal_y) + (cal_z * cal_z));

            if (!mag_bias_ready) {
                if ((gyro_bias_count > 0U) || gyro_bias_ready) {
                    mag_x_sum += (double)cal_x;
                    mag_y_sum += (double)cal_y;
                    mag_norm_sum += (double)mag_norm_uT;
                    if (++mag_bias_count >= BIAS_SAMPLES) {
                        double avg_x = mag_x_sum / (double)mag_bias_count;
                        double avg_y = mag_y_sum / (double)mag_bias_count;
                        /* Negate atan2 so CCW (+Z up) rotation increases heading, matching +gz.
                         * Bench check: enable HD,1 with M,0, rotate 90 deg CCW -> verify both gyro_deg and mag_deg -> +90. */
                        initial_wrld_heading = (-atan2(avg_y, avg_x) / M_PI) * 180.0 + 180.0;
                        wrld_heading = initial_wrld_heading;
                        initial_mag_norm_uT = (float)(mag_norm_sum / (double)mag_bias_count);
                        mag_bias_ready = true;
                    }
                }
            } else {
                wrld_heading = (-atan2(cal_y, cal_x) / M_PI) * 180.0 + 180.0;
                mag_rel_deg = wrap_deg_360((float)(wrld_heading - initial_wrld_heading));
                mag_ok = true;
            }
        }

        // 3. Smooth Norm-Gated Complementary Filter (gyro predict + adaptive-norm-gated mag correction)
        if (!heading_init && mag_bias_ready && gyro_bias_ready) {
            fused_heading_deg = 0.0f;
            gyro_only_deg = 0.0f;
            heading_init = true;
            imu_heading_ready = true;
            OTA_ConfirmCurrentImage();
            printf(">>> IMU Ready | Bias: %.3f dps (spr %.3f) | Scale: %.3f | Tilt: R=%.1f P=%.1f deg | Mag0: %.1f deg | |B|: %.1f uT <<<\r\n",
                   gyro_z_bias_dps,
                   gz_max - gz_min,
                   gyro_z_scale,
                   boot_roll_deg,
                   boot_pitch_deg,
                   initial_wrld_heading,
                   initial_mag_norm_uT);
        } else if (heading_init) {
            if (reset_heading_flag) {
                float req_deg = wrap_deg_360(requested_heading_deg);
                fused_heading_deg = req_deg;
                gyro_only_deg = req_deg;
                if (mag_bias_ready) {
                    initial_wrld_heading = (double)wrap_deg_360((float)wrld_heading - req_deg);
                    mag_rel_deg = req_deg;
                }
                reset_heading_flag = false;
            } else {
                if (imu_ok) {
                    fused_heading_deg = wrap_deg_360(fused_heading_deg + (gz_dps_clean * dt));
                    gyro_only_deg     = wrap_deg_360(gyro_only_deg + (gz_dps_clean * dt));
                }
                /* Complementary mag pull active during motion & idle (configurable via ha,<val>; 1.0 = gyro-only) */
                float alpha = ClampFloat(imu_comp_alpha, 0.90f, 1.0f);
                if (mag_ok && (alpha < 1.0f)) {
                    float min_norm = (initial_mag_norm_uT >= 5.0f) ? (0.70f * initial_mag_norm_uT) : 15.0f;
                    float max_norm = (initial_mag_norm_uT >= 5.0f) ? (1.30f * initial_mag_norm_uT) : 90.0f;
                    if ((mag_norm_uT >= min_norm) && (mag_norm_uT <= max_norm)) {
                        float err_deg = wrap_deg_180(mag_rel_deg - fused_heading_deg);
                        fused_heading_deg = wrap_deg_360(fused_heading_deg + ((1.0f - alpha) * err_deg));
                    }
                }
            }
        }

        imu_data.heading = fused_heading_deg;
        set_current_heading_rad(imu_data.heading * ((float)M_PI / 180.0f));

        /* 6-channel drift diagnostic stream (toggle live with HD,1 / HD,0 @ 25 Hz) */
        if (heading_diag_enabled && (++print_divider >= 4U)) {
            print_divider = 0U;
            float odom_theta_rad;
            taskENTER_CRITICAL();
            odom_theta_rad = robot_pose.theta;
            taskEXIT_CRITICAL();
            float odom_deg = wrap_deg_180(odom_theta_rad * (180.0f / (float)M_PI));
            printf(">gyro_deg:%.2f>mag_deg:%.2f>fused_deg:%.2f>odom_deg:%.2f>mag_uT:%.1f>gz_dps:%.2f\r\n",
                   wrap_deg_180(gyro_only_deg),
                   wrap_deg_180(mag_rel_deg),
                   wrap_deg_180(fused_heading_deg),
                   odom_deg,
                   mag_norm_uT,
                   gz_dps_clean);
        }
        // 4. Broadcast snapshot to navigation task
        if (xImuQueue != NULL) {
            xQueueOverwrite(xImuQueue, &imu_data);
        }
    }
}

void vJoystickTask(void *parameters) {
    (void)parameters;
    char buffer[32];
    float speed = 0.0f;
    float turn = 0.0f;

    /* Cap linear speed below ~0.719 m/s motor ceiling so outer wheel keeps steering headroom */
    const float max_joy_speed_mps = 0.58f;
    /* Tune turning responsiveness (start around 4.0f - 6.0f instead of 8.0f if zig-zags snap too hard) */
    const float angular_gain = 5.0f;

    while (1) {
        if (xQueueReceive(xJoystickQueue, buffer, pdMS_TO_TICKS(50)) == pdPASS) {
            if (joystick_mode && (sscanf(buffer, "S:%f,T:%f", &speed, &turn) == 2)) {
                if (speed > max_joy_speed_mps)  speed = max_joy_speed_mps;
                if (speed < -max_joy_speed_mps) speed = -max_joy_speed_mps;

                float boosted_turn = turn * angular_gain;

                float ang_R, ang_L;
                CalcIK(speed, boosted_turn, &ang_R, &ang_L);

                int16_t target_ticks_A = METERS_TO_TICKS(ang_R);
                int16_t target_ticks_B = METERS_TO_TICKS(ang_L);
                Notify_MotorTargets(target_ticks_A, target_ticks_B);
            }
        }

        if (!joystick_mode) {
            SelfDelete_IfDisabled(&joystick_mode, &joystick_task_handler, ">>> JoystickTask exited <<<");
        }
    }
}

void set_current_heading_rad(float heading_rad)
{
    taskENTER_CRITICAL();
    g_current_heading_rad = normalize_angle(heading_rad);
    taskEXIT_CRITICAL();
}

float get_current_heading_rad(void)
{
    float h;
    taskENTER_CRITICAL();
    h = g_current_heading_rad;
    taskEXIT_CRITICAL();
    return h;
}

void set_target_heading_rad(float heading_rad)
{
    taskENTER_CRITICAL();
    g_target_heading_rad = normalize_angle(heading_rad);
    taskEXIT_CRITICAL();
}

float get_target_heading_rad(void)
{
    float h;
    taskENTER_CRITICAL();
    h = g_target_heading_rad;
    taskEXIT_CRITICAL();
    return h;
}

void set_current_gyro_z_rads(float gyro_z_rads)
{
    taskENTER_CRITICAL();
    g_current_gyro_z_rads = gyro_z_rads;
    taskEXIT_CRITICAL();
}

float get_current_gyro_z_rads(void)
{
    float gz;
    taskENTER_CRITICAL();
    gz = g_current_gyro_z_rads;
    taskEXIT_CRITICAL();
    return gz;
}

void vMotorController(void *parameters)
{
    (void)parameters;

    uint32_t packed_value = 0;
    int16_t notif_ticks_A = 0;
    int16_t notif_ticks_B = 0;

    static scurve_vel_t scurve_lin = { .vel = 0.0f, .accel = 0.0f };
    static float filt_speed_A_ms = 0.0f;
    static float filt_speed_B_ms = 0.0f;

    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    /* Initialize previous encoder references before entering the 10 ms loop */
    Read_Encoder_Deltas();

    const float base_meters_per_tick = ((float)M_PI * WHEEL_DIAMETER_M) / (float)ENCODER_TICKS_PER_REV;
    const float base_ticks_per_meter = (float)ENCODER_TICKS_PER_REV / ((float)M_PI * WHEEL_DIAMETER_M);

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    uint32_t last_us = get_us();

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        IWDG->KR = 0xAAAAU; /* Feed trial watchdog every 10 ms (no-op if IWDG inactive) */

        /* Actual elapsed dt from DWT microsecond timer (handles ~44.74 s rollover cleanly) */
        float dt = Elapsed_dt_s(&last_us, 0.010f, 0.002f, 0.050f);

        float wheel_scale_A = g_wheel_scale_A;
        float wheel_scale_B = g_wheel_scale_B;
        float meters_per_tick_A = base_meters_per_tick * wheel_scale_A;
        float meters_per_tick_B = base_meters_per_tick * wheel_scale_B;
        float ticks_per_meter_A = base_ticks_per_meter / wheel_scale_A;
        float ticks_per_meter_B = base_ticks_per_meter / wheel_scale_B;

        /* 1. Sample hardware encoder deltas once per 10 ms tick and update IMU-fused odometry */
        EncoderDeltas_t deltas = Read_Encoder_Deltas();
        bool use_imu = imu_heading_ready;
        float imu_rad = get_current_heading_rad();
        taskENTER_CRITICAL();
        UpdateOdometry(deltas.deltaA, deltas.deltaB, dt,
                       wheel_scale_A, wheel_scale_B,
                       use_imu, imu_rad);
        g_last_enc_a = deltas.deltaA;
        g_last_enc_b = deltas.deltaB;
        if (reset_odom_flag == 1) {
            Reset_Odometry();
            if (use_imu) {
                robot_pose.theta = normalize_angle(imu_rad);
            }
        }
        taskEXIT_CRITICAL();

        /* 2. Safety check: disarm or flip forces zero output and clears controller state */
        if (!motors_armed || is_robot_flipped) {
            notif_ticks_A = 0;
            notif_ticks_B = 0;
            scurve_lin.vel = 0.0f;
            scurve_lin.accel = 0.0f;
            filt_speed_A_ms = 0.0f;
            filt_speed_B_ms = 0.0f;
            Reset_PID(&speed_pid_A);
            Reset_PID(&speed_pid_B);

            Move_MotorA(0);
            Move_MotorB(0);
            HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
            continue;
        }

        HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

        /* 3. Drain latest command notification without blocking the 10 ms tick */
        if (xTaskNotifyWait(0x00, ULONG_MAX, &packed_value, 0) == pdTRUE) {
            notif_ticks_A = (int16_t)(packed_value >> 16);
            notif_ticks_B = (int16_t)(packed_value & 0xFFFF);
        }

        /* 4. Select commanded wheel speeds (m/s) for test mode vs. navigation/joystick */
        float cmd_speed_A_ms = 0.0f;
        float cmd_speed_B_ms = 0.0f;

        if (testmode) {
            cmd_speed_A_ms = user_target_speed_ms;
            cmd_speed_B_ms = user_target_speed_ms;
        } else {
            /* Decode using base_meters_per_tick so per-wheel wheel_scale_A/B is not canceled out */
            cmd_speed_A_ms = (float)notif_ticks_A * base_meters_per_tick;
            cmd_speed_B_ms = (float)notif_ticks_B * base_meters_per_tick;
        }

        bool target_is_zero = (fabsf(cmd_speed_A_ms) < 0.001f) && (fabsf(cmd_speed_B_ms) < 0.001f);
        if (target_is_zero) {
            Reset_PID(&speed_pid_A);
            Reset_PID(&speed_pid_B);
        }

        /* 5. Profile common-mode linear speed only; pass differential steering trim straight through */
        float v_common = 0.5f * (cmd_speed_A_ms + cmd_speed_B_ms);
        float v_diff   = 0.5f * (cmd_speed_A_ms - cmd_speed_B_ms);
        float ramped_common = StepSCurveVel(&scurve_lin, v_common, MAX_ACCEL_MPS2, MAX_JERK_MPS3, dt);
        float ramped_speed_A_ms = ramped_common + v_diff;
        float ramped_speed_B_ms = ramped_common - v_diff;

        float raw_speed_A_ms = ((float)deltas.deltaA / dt) * meters_per_tick_A;
        float raw_speed_B_ms = ((float)deltas.deltaB / dt) * meters_per_tick_B;

        filt_speed_A_ms = LowPass1P(filt_speed_A_ms, raw_speed_A_ms, VEL_LPF_ALPHA);
        filt_speed_B_ms = LowPass1P(filt_speed_B_ms, raw_speed_B_ms, VEL_LPF_ALPHA);

        /* 6. Stop cleanly once zero target and low speed are reached; otherwise run wheel PIDs */
        if (target_is_zero &&
            fabsf(filt_speed_A_ms) < STOP_SPEED_THRESH &&
            fabsf(filt_speed_B_ms) < STOP_SPEED_THRESH) {
            scurve_lin.vel = 0.0f;
            scurve_lin.accel = 0.0f;
            filt_speed_A_ms = 0.0f;
            filt_speed_B_ms = 0.0f;

            Move_MotorA(0);
            Move_MotorB(0);
        } else {
            float target_tps_A = ramped_speed_A_ms * ticks_per_meter_A;
            float target_tps_B = ramped_speed_B_ms * ticks_per_meter_B;

            float filt_tps_A = filt_speed_A_ms * ticks_per_meter_A;
            float filt_tps_B = filt_speed_B_ms * ticks_per_meter_B;

            float error_A = target_tps_A - filt_tps_A;
            float error_B = target_tps_B - filt_tps_B;

            float cmd_A = Compute_PID(&speed_pid_A, error_A, dt, NULL);
            float cmd_B = Compute_PID(&speed_pid_B, error_B, dt, NULL);

            Move_MotorA((int16_t)cmd_A);
            Move_MotorB((int16_t)cmd_B);
        }
    }
}


void vLocalNavigationTask(void *parameters)
{
    (void)parameters;
    tof_pack_t tof_data;
    imu_pack_t imu_data;
    robot_pose_t pose_snap;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(40); // 25 Hz
    const float Y_ERR_TOLERANCE_MM = 5.0f;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Safe 50ms timeout to prevent locking up the loop (dual-queue gate requires both ToF & IMU)
        if (xQueueReceive(xTofQueue, &tof_data, pdMS_TO_TICKS(50)) == pdPASS &&
            xQueueReceive(xImuQueue, &imu_data, pdMS_TO_TICKS(50)) == pdPASS)
        {   
            taskENTER_CRITICAL();
            pose_snap = robot_pose;
            taskEXIT_CRITICAL();
            mazeUpdateFromTof(pose_snap.x, pose_snap.y, pose_snap.theta,
                              tof_data.x_front, tof_data.y_left, tof_data.y_right);

            (void)imu_data;
            float y_left_tof = tof_data.y_left;
            float y_right_tof = tof_data.y_right;

            // 1. Lateral Error Calculation
            float y_err = y_right_tof - y_left_tof;

			if (y_err > Y_ERR_TOLERANCE_MM) {
				y_err -= Y_ERR_TOLERANCE_MM;
			} else if (y_err < -Y_ERR_TOLERANCE_MM) {
				y_err += Y_ERR_TOLERANCE_MM;
			} else {
				y_err = 0.0f;
			}

            // 2. Compute normal PID velocity and steering
            float v_cmd, omega_cmd;
            compute_wall_pid_velocity(y_err, 0.020f, &v_cmd, &omega_cmd);

            // 3. Inverse Kinematics & Motor Execution
            float ang_R, ang_L;
            CalcIK(v_cmd, omega_cmd, &ang_R, &ang_L);

            int16_t target_ticks_A = METERS_TO_TICKS(ang_R);
            int16_t target_ticks_B = METERS_TO_TICKS(ang_L);

            if (!joystick_mode && !heading_test_enabled) {
                Notify_MotorTargets(target_ticks_A, target_ticks_B);
            }

            telemetry_pack_t tel = {
                .y_err     = y_err,
                .v_cmd     = v_cmd,
                .omega_cmd = omega_cmd
            };

			if (xTelemetryQueue != NULL) {
				xQueueOverwrite(xTelemetryQueue, &tel);
			}
        }
    }
}


void xOrientationCheckTask(void *parameters)
{
    (void)parameters;
    imu_pack_t imu_data;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(50);
    const uint8_t debounce_samples = 5;
    uint8_t upside_down_count = 0;
    uint8_t upright_count = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        if (xQueuePeek(xImuQueue, &imu_data, 0) != pdPASS) {
            continue;
        }

        if (imu_data.acc[2] < -7.0f) {
            upright_count = 0;
            if (upside_down_count < debounce_samples) {
                upside_down_count++;
            }
            if (upside_down_count >= debounce_samples && !is_robot_flipped) {
                is_robot_flipped = true;
                motors_armed = false;
                printf(">>> ROBOT Disarmed (Flip Confirmed). <<<\r\n");
                printf("Motor State: 0 (disarmed)\r\n");
            }
        } else if (imu_data.acc[2] > 7.0f) {
            upside_down_count = 0;
            if (upright_count < debounce_samples) {
                upright_count++;
            }
            if (upright_count >= debounce_samples && is_robot_flipped) {
                /* Clear the sensed flip only; explicit M,1 is still required. */
                is_robot_flipped = false;
                printf(">>> Robot upright. Press emergency release to re-arm. <<<\r\n");
            }
        } else {
            upside_down_count = 0;
            upright_count = 0;
        }
    }
}
void main_task(void *parameters)
{
    (void)parameters;
    char local_rx_buffer[32];
    float p = 0.0f, i = 0.0f, d = 0.0f, val = 0.0f;
    float h_val = 0.0f;
    int toggle_val = 0;
    int odo_val = 0;
    int hr_val = 0;
    int mz_val = 0;
    int mzr_val = 0;

    while (1) {
        if (xQueueReceive(xUartRxQueue, local_rx_buffer, portMAX_DELAY) == pdPASS) {

            /* --- TESTMODE TOGGLE: "T,1" (ON) or "T,0" (OFF) --- */
            if (sscanf(local_rx_buffer, "T,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    testmode = true;
                    heading_test_enabled = false;
                    user_target_speed_ms = 0.0f;
                    Reset_PID(&speed_pid_A);
                    Reset_PID(&speed_pid_B);
                    printf(">>> Testmode ENABLED (set wheel speed with s,<m/s>). <<<\r\n");
                } else if (toggle_val == 0) {
                    testmode = false;
                    user_target_speed_ms = 0.0f;
                    Reset_PID(&speed_pid_A);
                    Reset_PID(&speed_pid_B);
                    printf(">>> Testmode DISABLED (using target ticks / wall PID). <<<\r\n");
                }
            }

            /* --- JOYSTICK MODE TOGGLE: "J,1" (ON) or "J,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "J,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (!joystick_mode) {
                        heading_test_enabled = false;
                        set_target_heading_rad(get_current_heading_rad());
                        Reset_PID(&heading_pid);
                        xQueueReset(xJoystickQueue);

                        if (Start_DynamicTask(&joystick_mode, &joystick_task_handler,
                                              vJoystickTask, "JoystickTask", 512, 2)) {
                            Notify_MotorTargets(0, 0);
                            printf(">>> Joystick Mode ENABLED. Navigation Suspended. (Free heap: %u B) <<<\r\n",
                                   (unsigned)xPortGetFreeHeapSize());
                        }
                    }
                } else if (toggle_val == 0) {
                    if (joystick_mode) {
                        joystick_mode = false;
                        xQueueReset(xJoystickQueue);
                        Notify_MotorTargets(0, 0);
                        printf(">>> Joystick Mode DISABLED. Navigation Resumed. <<<\r\n");
                    } else {
                        printf(">>> Joystick Mode is ALREADY Disabled. <<<\r\n");
                    }
                }
            }

            /* --- HEADING TEST TOGGLE: "HT,1" (ON) or "HT,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "HT,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (!imu_heading_ready) {
                        printf("Warning: IMU calibration still in progress; hold robot still!\r\n");
                    }
                    testmode = false;
                    joystick_mode = false;
                    xQueueReset(xJoystickQueue);
                    set_target_heading_rad(get_current_heading_rad());
                    Reset_PID(&heading_pid);
                    heading_test_reset_filt = true;

                    if (Start_DynamicTask(&heading_test_enabled, &heading_task_handler,
                                          vHeadingTestTask, "Heading Test", 512, 3)) {
                        printf(">>> Heading Test ENABLED (%.2f m/s | Free heap: %u B) <<<\r\n",
                               heading_test_base_speed_mps,
                               (unsigned)xPortGetFreeHeapSize());
                    }
                } else {
                    heading_test_enabled = false;
                    Reset_PID(&heading_pid);
                    heading_test_reset_filt = true;
                    Notify_MotorTargets(0, 0);
                    printf(">>> Heading Test DISABLED <<<\r\n");
                }
            }

            /* --- 6-CHANNEL DRIFT DIAGNOSTIC STREAM: "HD,1" (ON) or "HD,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "HD,%d", &toggle_val) == 1) {
                heading_diag_enabled = (toggle_val == 1);
                printf(">>> Heading Drift Diagnostics (25 Hz): %s <<<\r\n",
                       heading_diag_enabled ? "ON" : "OFF");
            }

            /* --- MANUAL TARGET HEADING, TRIM SIGN, COMP FILTER ALPHA, MAG DEGAUSS & IMU RECAL --- */
            else if (sscanf(local_rx_buffer, "h,%f", &h_val) == 1) {
                set_target_heading_rad(h_val);
                printf("Target heading set: %.3f rad (%.1f deg)\r\n", h_val, h_val * (180.0f / (float)M_PI));
            }
            else if (sscanf(local_rx_buffer, "hd,%f", &h_val) == 1) {
                float rad = h_val * ((float)M_PI / 180.0f);
                set_target_heading_rad(rad);
                printf("Target heading set: %.1f deg (%.3f rad)\r\n", h_val, rad);
            }
            else if (sscanf(local_rx_buffer, "hs,%f", &h_val) == 1) {
                heading_test_trim_sign = (h_val < 0.0f) ? -1.0f : 1.0f;
                printf("Heading trim sign set: %.1f\r\n", heading_test_trim_sign);
            }
            else if (sscanf(local_rx_buffer, "ha,%f", &h_val) == 1) {
                imu_comp_alpha = ClampFloat(h_val, 0.90f, 1.0f);
                printf("IMU comp alpha set: %.4f%s\r\n",
                       imu_comp_alpha,
                       (imu_comp_alpha >= 1.0f) ? " (gyro-only)" : "");
            }
            else if (sscanf(local_rx_buffer, "gs,%f", &h_val) == 1) {
                if ((h_val < 0.80f) || (h_val > 1.20f)) {
                    printf("Rejected gyro scale %.4f (valid range: 0.80 to 1.20)\r\n", h_val);
                } else {
                    gyro_z_scale = h_val;
                    printf(">>> Gyro Z Scale = %.4f <<<\r\n", gyro_z_scale);
                }
            }
            else if (strncmp(local_rx_buffer, "gc", 2) == 0) {
                if (motors_armed) {
                    printf("Disarm motors (M,0) before IMU recalibration.\r\n");
                } else {
                    recal_imu_flag = true;
                }
            }
            else if (strncmp(local_rx_buffer, "dg", 2) == 0) {
                mag_degauss_flag = true;
            }
            else if (sscanf(local_rx_buffer, "sr,%d", &toggle_val) == 1) {
                mag_diff_sr_enabled = (toggle_val == 1);
                printf("Mag differential SET/RESET mode: %s (%s)\r\n",
                       mag_diff_sr_enabled ? "ON (50 Hz diff)" : "OFF (100 Hz AUTO_SR)",
                       mag_diff_sr_enabled ? "re-cal MotionCal if bridge offset is large" : "using MotionCal offsets");
            }

            /* --- HEADING PID TUNING --- */
            else if (sscanf(local_rx_buffer, "hp,%f", &h_val) == 1) {
                heading_pid.Kp = h_val;
                printf("Heading PID Kp: %.3f\r\n", h_val);
            }
            else if (sscanf(local_rx_buffer, "hi,%f", &h_val) == 1) {
                heading_pid.Ki = h_val;
                printf("Heading PID Ki: %.3f\r\n", h_val);
            }
            else if (sscanf(local_rx_buffer, "hkd,%f", &h_val) == 1) {
                heading_pid.Kd = h_val;
                printf("Heading PID Kd: %.3f\r\n", h_val);
            }

            /* --- ROUTE JOYSTICK PACKETS IF MODE IS ACTIVE --- */
            else if (joystick_mode && strncmp(local_rx_buffer, "S:", 2) == 0) {
                xQueueSend(xJoystickQueue, local_rx_buffer, 0);
            }

            /* --- SYSTEM COMMANDS --- */
            else if (strncmp(local_rx_buffer, "usb", 3) == 0) {
                use_usb_logging = true;
                printf("Switched to USB logging\r\n");
            }

            /* --- MOTOR A PID TUNING --- */
            else if (sscanf(local_rx_buffer, "pA,%f", &p) == 1) {
                speed_pid_A.Kp = p;
                printf("PID Motor_A P updated: %.3f\r\n", p);
            }
            else if (sscanf(local_rx_buffer, "iA,%f", &i) == 1) {
                speed_pid_A.Ki = i;
                printf("PID Motor_A I updated: %.3f\r\n", i);
            }
            else if (sscanf(local_rx_buffer, "dA,%f", &d) == 1) {
                speed_pid_A.Kd = d;
                printf("PID Motor_A D updated: %.3f\r\n", d);
            }

            /* --- MOTOR B PID TUNING --- */
            else if (sscanf(local_rx_buffer, "pB,%f", &p) == 1) {
                speed_pid_B.Kp = p;
                printf("PID Motor_B P updated: %.3f\r\n", p);
            }
            else if (sscanf(local_rx_buffer, "iB,%f", &i) == 1) {
                speed_pid_B.Ki = i;
                printf("PID Motor_B I updated: %.3f\r\n", i);
            }
            else if (sscanf(local_rx_buffer, "dB,%f", &d) == 1) {
                speed_pid_B.Kd = d;
                printf("PID Motor_B D updated: %.3f\r\n", d);
            }

            /* --- BOTH MOTORS BULK PID --- */
            else if (sscanf(local_rx_buffer, "P,%f,%f,%f", &p, &i, &d) == 3) {
                speed_pid_A.Kp = p; speed_pid_A.Ki = i; speed_pid_A.Kd = d;
                speed_pid_B.Kp = p; speed_pid_B.Ki = i; speed_pid_B.Kd = d;
                printf("PID Both Motors updated\r\n");
            }

            /* --- WALL PID TUNING --- */
            else if (sscanf(local_rx_buffer, "wp,%f", &p) == 1) {
                wall_pid.Kp = p;
                printf("Wall PID P Wall updated: %.3f\r\n", p);
            }
            else if (sscanf(local_rx_buffer, "wi,%f", &i) == 1) {
                wall_pid.Ki = i;
                printf("Wall PID I Wall updated: %.3f\r\n", i);
            }
            else if (sscanf(local_rx_buffer, "wd,%f", &d) == 1) {
                wall_pid.Kd = d;
                printf("Wall PID D Wall updated: %.3f\r\n", d);
            }
            else if (sscanf(local_rx_buffer, "ws,%f,%f", &p, &i) == 2) {
                if ((p < 0.85f) || (p > 1.15f) || (i < 0.85f) || (i > 1.15f)) {
                    printf("Rejected wheel scale A=%.3f B=%.3f (valid range: 0.85 to 1.15)\r\n", p, i);
                } else {
                    g_wheel_scale_A = p;
                    g_wheel_scale_B = i;
                    printf(">>> Wheel Scale set: A=%.4f B=%.4f <<<\r\n", g_wheel_scale_A, g_wheel_scale_B);
                }
            }
            else if (sscanf(local_rx_buffer, "MC,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (Start_DynamicTask(&motioncal_stream_enabled, &motioncal_task_handler,
                                          vMotionCalTask, "MotionCal", 512, 1)) {
                        printf("MotionCal stream: ON (Free heap: %u B)\r\n",
                               (unsigned)xPortGetFreeHeapSize());
                    }
                } else {
                    motioncal_stream_enabled = false;
                    printf("MotionCal stream: OFF\r\n");
                }
            }

            /* --- BINARY CRC-16 TELEMETRY TOGGLE: "TEL,1" (ON) or "TEL,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "TEL,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (Start_DynamicTask(&telemetry_enabled, &telemetry_task_handler,
                                          vTelemetryTask, "Telemetry", 512, 1)) {
                        printf(">>> Binary Telemetry ENABLED (50 Hz | Free heap: %u B) <<<\r\n",
                               (unsigned)xPortGetFreeHeapSize());
                    }
                } else {
                    telemetry_enabled = false;
                    printf(">>> Binary Telemetry DISABLED <<<\r\n");
                }
            }

            /* --- OVER-THE-AIR FIRMWARE UPDATE: "OTA,1" (disarmed only) --- */
            else if (sscanf(local_rx_buffer, "OTA,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (motors_armed) {
                        printf("Cannot start OTA: disarm motors (M,0) first.\r\n");
                    } else {
                        OTA_RunBlockingSession();
                    }
                }
            }

            /* --- MOTOR STATE & SPEED --- */
            else if (sscanf(local_rx_buffer, "M,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (is_robot_flipped) {
                        motors_armed = false;
                        printf("Cannot arm: robot is still detected as flipped.\r\n");
                    } else {
                        if (!imu_heading_ready) {
                            printf("Warning: IMU calibration still in progress; hold robot still!\r\n");
                        }
                        Reset_PID(&speed_pid_A);
                        Reset_PID(&speed_pid_B);
                        Reset_PID(&heading_pid);
                        if (heading_test_enabled) {
                            set_target_heading_rad(get_current_heading_rad());
                            heading_test_reset_filt = true;
                        }
                        motors_armed = true;
                        printf("Motor State: 1 (armed)\r\n");
                    }
                } else if (toggle_val == 0) {
                    motors_armed = false;
                    printf("Motor State: 0 (disarmed)\r\n");
                }
            }
            else if (sscanf(local_rx_buffer, "s,%f", &val) == 1 || sscanf(local_rx_buffer, "v,%f", &val) == 1) {
                user_target_speed_ms = val;
                printf("Target Speed Set: %.3f m/s\r\n", user_target_speed_ms);
            }
            else if (sscanf(local_rx_buffer, "odr,%d", &odo_val) == 1) {
                if (odo_val == 1) {
                    reset_odom_flag = 1;
                    printf(">>> Odometry Reset Requested <<<\r\n");
                }
            }
            else if (sscanf(local_rx_buffer, "hr,%d", &hr_val) == 1) {
				if (hr_val == 1) {
					set_heading_deg(0.0f);
					printf(">>> Heading Reset Requested <<<\r\n");
				}
			}
            else if(sscanf(local_rx_buffer, "MZR,%d", &mzr_val) == 1){
                if(mzr_val == 1){
                    mazeInit();
                    printf(">>> Maze Reset Requested <<<\r\n");
                }
            }
            else if(sscanf(local_rx_buffer, "MZ,%d", &mz_val) == 1){
                if (mz_val == 1){
                    printf(">> Maze Visualization Requested <<\r\n");
                    mazePrint();
                }
            }

            /* --- FALLBACK --- */
            else {
                printf("Invalid format. Use: T,0/1 | J,0/1 | HT,0/1 | HD,0/1 | TEL,0/1 | MC,0/1 | OTA,1 | h/hd/hs/ha/gs | gc | dg | sr,0/1 | hp/hi/hkd | pA/iA/dA | pB/iB/dB | wp/wi/wd | ws,A,B | M | s/v | odr | usb | hr \r\n");
            }
        }
    }
}

void vTelemetryTask(void *parameters)
{
    (void)parameters;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20); /* 50 Hz binary stream */
    uint16_t seq = 0U;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (!telemetry_enabled) {
            SelfDelete_IfDisabled(&telemetry_enabled, &telemetry_task_handler,
                                  ">>> Telemetry task exited <<<");
            continue;
        }

        tof_pack_t tof_snap = {0, 0, 0};
        bool tof_valid = (xTofQueue != NULL) && (xQueuePeek(xTofQueue, &tof_snap, 0) == pdPASS);
        if (!tof_valid) {
            taskENTER_CRITICAL();
            if (g_tof_valid) {
                tof_snap = g_latest_tof;
                tof_valid = true;
            }
            taskEXIT_CRITICAL();
        }

        telemetry_pack_t nav_snap;
        bool nav_valid = (xTelemetryQueue != NULL) && (xQueuePeek(xTelemetryQueue, &nav_snap, 0) == pdPASS);

        robot_pose_t pose_snap;
        int16_t enc_a_snap;
        int16_t enc_b_snap;
        taskENTER_CRITICAL();
        pose_snap = robot_pose;
        enc_a_snap = g_last_enc_a;
        enc_b_snap = g_last_enc_b;
        taskEXIT_CRITICAL();

        uint8_t flags = 0U;
        if (motors_armed)         flags |= TELEM_FLAG_MOTORS_ARMED;
        if (is_robot_flipped)     flags |= TELEM_FLAG_ROBOT_FLIPPED;
        if (imu_heading_ready)    flags |= TELEM_FLAG_IMU_READY;
        if (heading_test_enabled) flags |= TELEM_FLAG_HEADING_TEST;
        if (joystick_mode)        flags |= TELEM_FLAG_JOYSTICK_MODE;
        if (testmode)             flags |= TELEM_FLAG_TESTMODE;
        if (tof_valid)            flags |= TELEM_FLAG_TOF_VALID;
        if (nav_valid)            flags |= TELEM_FLAG_NAV_VALID;

        /* Static (.bss) so asynchronous USB CDC_Transmit_FS() DMA/FIFO pointer remains valid across loop/exit */
        static TelemetryFrame_t frame;
        frame.sync0              = TELEM_SYNC0;
        frame.sync1              = TELEM_SYNC1;
        frame.version            = TELEM_PROTO_VERSION;
        frame.payload_len        = TELEM_PAYLOAD_LEN;
        frame.seq                = seq++;
        frame.ts_ms              = HAL_GetTick();
        frame.tof_l_mm           = (int16_t)tof_snap.y_left;
        frame.tof_f_mm           = (int16_t)tof_snap.x_front;
        frame.tof_r_mm           = (int16_t)tof_snap.y_right;
        frame.pose_x             = pose_snap.x;
        frame.pose_y             = pose_snap.y;
        frame.pose_theta         = pose_snap.theta;
        frame.pose_v             = pose_snap.v;
        frame.pose_omega         = pose_snap.omega;
        frame.imu_heading_rad    = get_current_heading_rad();
        frame.target_heading_rad = get_target_heading_rad();
        frame.gyro_z_rads        = get_current_gyro_z_rads();
        frame.y_err              = nav_valid ? nav_snap.y_err     : 0.0f;
        frame.v_cmd              = nav_valid ? nav_snap.v_cmd     : 0.0f;
        frame.omega_cmd          = nav_valid ? nav_snap.omega_cmd : 0.0f;
        frame.enc_a              = enc_a_snap;
        frame.enc_b              = enc_b_snap;
        frame.flags              = flags;
        frame.reserved           = 0U;
        frame.crc16              = Telemetry_CRC16(((const uint8_t *)&frame) + 2U, sizeof(frame) - 4U);

        (void)SysComm_SendRaw((const uint8_t *)&frame, (uint16_t)sizeof(frame));
    }
}

void vHeadingTestTask(void *parameters)
{
    (void)parameters;

    const float base_ticks_per_meter = (float)ENCODER_TICKS_PER_REV / ((float)M_PI * WHEEL_DIAMETER_M);
    const float trim_lpf_alpha = 0.50f; /* tau = 10 ms @ 100 Hz */
    const float d_lpf_alpha = 0.30f;    /* Gyro-rate D-term LPF (~6.8 Hz @ 100 Hz) */

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); /* 100 Hz control loop */
    uint32_t last_us = get_us();
    uint32_t log_divider = 0;
    float trim_filt = 0.0f;
    float gz_d_filt = 0.0f;
    bool trim_filt_init = false;
    int8_t turn_latch = 0;
    float prev_target_rad = 0.0f;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (!heading_test_enabled) {
            Reset_PID(&heading_pid);
            heading_test_reset_filt = false;
            if (!joystick_mode && !testmode) {
                Notify_MotorTargets(0, 0);
            }
            SelfDelete_IfDisabled(&heading_test_enabled, &heading_task_handler,
                                  ">>> HeadingTest task exited <<<");
            continue;
        }

        if (!motors_armed || is_robot_flipped) {
            Reset_PID(&heading_pid);
            trim_filt = 0.0f;
            gz_d_filt = 0.0f;
            trim_filt_init = false;
            turn_latch = 0;
            heading_test_reset_filt = false;
            last_us = get_us();
            continue;
        }

        float dt = 0.010f;
        if (heading_test_reset_filt) {
            Reset_PID(&heading_pid);
            trim_filt = 0.0f;
            gz_d_filt = 0.0f;
            trim_filt_init = false;
            turn_latch = 0;
            heading_test_reset_filt = false;
            last_us = get_us();
        } else {
            dt = Elapsed_dt_s(&last_us, 0.010f, 0.002f, 0.050f);
        }

        float target_rad = get_target_heading_rad();
        if (fabsf(normalize_angle(target_rad - prev_target_rad)) > 1e-3f) {
            turn_latch = 0;
            prev_target_rad = target_rad;
        }

        float current_rad = normalize_angle(get_current_heading_rad());
        float raw_err = normalize_angle(target_rad - current_rad);

        /* +-180 deg branch-cut hysteresis latch: prevents sign-flip slams when err hovers near +-pi */
        if ((turn_latch == 0) && (fabsf(raw_err) > 2.7925f)) { /* > 160 deg */
            turn_latch = (fabsf(raw_err) > 3.0543f) ? 1 : ((raw_err >= 0.0f) ? 1 : -1);
        }
        if (turn_latch != 0) {
            if ((turn_latch > 0) && (raw_err < 0.0f)) {
                raw_err += 2.0f * (float)M_PI;
            } else if ((turn_latch < 0) && (raw_err > 0.0f)) {
                raw_err -= 2.0f * (float)M_PI;
            }
            if (fabsf(raw_err) < 2.0944f) { /* < 120 deg */
                turn_latch = 0;
            }
        }
        float heading_err = raw_err;

        float gyro_z_rads = get_current_gyro_z_rads();
        gz_d_filt = LowPass1P(gz_d_filt, gyro_z_rads, d_lpf_alpha);

        /* Outer heading PID: continuous error, LPF gyro-rate D-on-measurement, +-10 deg I-zone freeze */
        float raw_trim = Compute_PID(&heading_pid, heading_err, dt, &gz_d_filt);

        if (!trim_filt_init) {
            trim_filt = raw_trim;
            trim_filt_init = true;
        } else {
            trim_filt = LowPass1P(trim_filt, raw_trim, trim_lpf_alpha);
        }

        float trim = trim_filt;
        float signed_trim = heading_test_trim_sign * trim;
        float base_v = heading_test_base_speed_mps;

        /* Canonical differential-drive mapping matching UpdateOdometry / CalcIK (Motor A = RIGHT, Motor B = LEFT):
         * +signed_trim -> v_R > v_L -> CCW (+omega), reducing positive heading_err = target - current */
        float right_sp_ms = base_v + signed_trim;
        float left_sp_ms  = base_v - signed_trim;

        int16_t ticks_A = (int16_t)lroundf(right_sp_ms * base_ticks_per_meter);
        int16_t ticks_B = (int16_t)lroundf(left_sp_ms  * base_ticks_per_meter);
        Notify_MotorTargets(ticks_A, ticks_B);

        /* Print Teleplot series every 40 ms (25 Hz) at 100 Hz control rate */
        if (++log_divider >= 4) {
            log_divider = 0;
            float target_deg = target_rad * (180.0f / (float)M_PI);
            float actual_deg = current_rad * (180.0f / (float)M_PI);
            printf(">target_deg:%.2f>actual_deg:%.2f>err_rad:%.4f>trim:%.4f\r\n",
                   target_deg,
                   actual_deg,
                   heading_err,
                   signed_trim);
        }
    }
}

void vMotionCalTask(void *parameters)
{
    (void)parameters;
    imu_pack_t imu_snapshot;

    const float ACCEL_TO_MOTIONCAL = 8192.0f / 9.80665f; // 8192 LSB per 1g
    const float GYRO_TO_MOTIONCAL  = 16.0f;              // 16 LSB per deg/s
    const float MAG_TO_MOTIONCAL   = 10.0f;              // 10 LSB per uT

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (!motioncal_stream_enabled) {
            SelfDelete_IfDisabled(&motioncal_stream_enabled, &motioncal_task_handler,
                                  ">>> MotionCal task exited <<<");
            continue;
        }

        /* Read latest IMU/Mag snapshot published by imu_task */
        if (xQueuePeek(xImuQueue, &imu_snapshot, 0) == pdPASS) {
            int ax = (int)lroundf(imu_snapshot.acc[0]  * ACCEL_TO_MOTIONCAL);
            int ay = (int)lroundf(imu_snapshot.acc[1]  * ACCEL_TO_MOTIONCAL);
            int az = (int)lroundf(imu_snapshot.acc[2]  * ACCEL_TO_MOTIONCAL);

            int gx = (int)lroundf(imu_snapshot.gyro[0] * GYRO_TO_MOTIONCAL);
            int gy = (int)lroundf(imu_snapshot.gyro[1] * GYRO_TO_MOTIONCAL);
            int gz = (int)lroundf(imu_snapshot.gyro[2] * GYRO_TO_MOTIONCAL);

            int mx = (int)lroundf(imu_snapshot.mag[0]  * MAG_TO_MOTIONCAL);
            int my = (int)lroundf(imu_snapshot.mag[1]  * MAG_TO_MOTIONCAL);
            int mz = (int)lroundf(imu_snapshot.mag[2]  * MAG_TO_MOTIONCAL);

            printf("Raw:%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                   ax, ay, az, gx, gy, gz, mx, my, mz);
        }
    }
}
