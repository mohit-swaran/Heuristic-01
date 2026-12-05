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


/* FreeRTOS Queues -----------------------------------------------------------*/
QueueHandle_t xTofQueue;
QueueHandle_t xUartRxQueue;
QueueHandle_t xImuQueue;
QueueHandle_t xTelemetryQueue;
QueueHandle_t xJoystickQueue;

BaseType_t xStatus;

/* FreeRTOS Task Handles -----------------------------------------------------*/
TaskHandle_t tof_task_handler;
TaskHandle_t main_task_handler;
TaskHandle_t imu_task_handler;
TaskHandle_t motor_task_handler;
TaskHandle_t local_navigation_task_handler;
TaskHandle_t orientation_task_handler;
TaskHandle_t telemetry_task_handler;
TaskHandle_t joystick_task_handler;
TaskHandle_t odometry_task_handler;
TaskHandle_t motor_calibration_task_handler;
TaskHandle_t heading_task_handler;
TaskHandle_t motioncal_task_handler;

volatile float g_current_heading_rad = 0.0f;
volatile float g_target_heading_rad = 0.0f;
volatile bool heading_test_enabled = false;
volatile float heading_test_base_speed_mps = 0.200f;
volatile float heading_test_trim_sign = -1.0f;
volatile bool motioncal_stream_enabled = false;


/* ==========================================================================
 * QUEUE & TASK INITIALIZATION
 * ========================================================================== */

BaseType_t TaskHandler_Init(void)
{
    BaseType_t status;

    xTofQueue = xQueueCreate(1, sizeof(tof_pack_t));
    xImuQueue = xQueueCreate(1, sizeof(imu_pack_t));
    xTelemetryQueue = xQueueCreate(1, sizeof(telemetry_pack_t));
    xUartRxQueue = xQueueCreate(5, 32);
    xJoystickQueue = xQueueCreate(5, 32);


    status = xTaskCreate(tof_task, "TOFTask", 512, NULL, 2, &tof_task_handler);
    status = xTaskCreate(imu_task, "IMUTask", 512, NULL, 2, &imu_task_handler);
    status = xTaskCreate(main_task, "MainTask", 512, NULL, 2, &main_task_handler);
    status = xTaskCreate(xOrientationCheckTask, "orientationtask", 256, NULL, 1, &orientation_task_handler);
    status = xTaskCreate(vLocalNavigationTask, "MainTask", 128, NULL, 2, &local_navigation_task_handler);
    status = xTaskCreate(vMotorController, "motorCtrl", 512, NULL, 2, &motor_task_handler);
//    status = xTaskCreate(vMotorPwmCalibrateTask, "pwmCal", 512, NULL, 2, &motor_calibration_task_handler);
//    status = xTaskCreate(vTelemetryTask, "Telemetry", 512, NULL, 1, &telemetry_task_handler);
    status = xTaskCreate(vHeadingTestTask, "Heading Test", 512, NULL, 2, &heading_task_handler);
    status = xTaskCreate(vMotionCalTask, "MotionCal", 512, NULL, 1, &motioncal_task_handler);
    printf("Initialised TASKS \r\n");

    return status;
}

/* ==========================================================================
 * FREERTOS TASKS
 * ========================================================================== */

void tof_task(void *parameters) {
    tof_pack_t tof_processed;
    vTaskDelay(pdMS_TO_TICKS(3000));
    VL53L0X_Init_All();

    // Initialize variables as integers
    int filt_left = 100;
    int filt_front = 200;
    int filt_right = 100;

    // Error tracking counters to trigger recovery only if it stays locked/corrupted
    uint8_t err_count_R = 0, err_count_F = 0, err_count_L = 0;

    // Per-sensor read timeout: keep well under the ~60ms task period since
    // all 3 sensors are polled sequentially within one loop iteration.
    const uint32_t READ_TIMEOUT_MS = 15;

    while (1) {
        uint16_t raw_s1 = 0, raw_s2 = 0, raw_s3 = 0;
        HAL_StatusTypeDef st1, st2, st3;

        // --- Read Right Sensor ---
        st1 = VL53L0X_ReadRangePolled(sensor1.addr, &raw_s1, READ_TIMEOUT_MS);
        if (st1 == HAL_OK && raw_s1 <= 500 && raw_s1 != 0) {
            err_count_R = 0;
            filt_right = (int)raw_s1;
        } else {
            filt_right = 20;
            err_count_R++;
            if (st1 == HAL_TIMEOUT) {
                printf("Sen1 timeout (stuck?)\r\n");
            }
        }
        if (err_count_R > 3) {
            printf("Reset Trig sen1\r\n");
            Reset_Locked_Sensor(&sensor1);
            err_count_R = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(5));

        // --- Read Front Sensor ---
        st2 = VL53L0X_ReadRangePolled(sensor2.addr, &raw_s2, READ_TIMEOUT_MS);
        if (st2 == HAL_OK && raw_s2 <= 500 && raw_s2 != 0) {
            err_count_F = 0;
            filt_front = (int)raw_s2;
        } else {
            filt_front = 20;
            err_count_F++;
            if (st2 == HAL_TIMEOUT) {
                printf("Sen2 timeout (stuck?)\r\n");
            }
        }
        if (err_count_F > 3) {
            printf("Reset Trig sen2\r\n");
            Reset_Locked_Sensor(&sensor2);
            err_count_F = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(5));

        // --- Read Left Sensor ---
        st3 = VL53L0X_ReadRangePolled(sensor3.addr, &raw_s3, READ_TIMEOUT_MS);
        if (st3 == HAL_OK && raw_s3 <= 500 && raw_s3 != 0) {
            err_count_L = 0;
            filt_left = (int)raw_s3;
        } else {
            filt_left = 20;
            err_count_L++;
            if (st3 == HAL_TIMEOUT) {
                printf("Sen3 timeout (stuck?)\r\n");
            }
        }
        if (err_count_L > 3) {
            printf("Reset Trig sen3\r\n");
            Reset_Locked_Sensor(&sensor3);
            err_count_L = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(5));

        // Pack values directly into integers (cos(34deg) ≈ 0.829, so we scale it or cast the result to int)
        tof_processed.x_front = filt_front;
        tof_processed.y_right = (int)((float)filt_right * 0.829f); // 0.829 is cos(34°)
        tof_processed.y_left  = (int)((float)filt_left  * 0.829f);

        // Print directly using integers
//        printf("tof_l: %d | tof_f: %d | tof_r: %d\r\n",
//               tof_processed.y_left, tof_processed.x_front, tof_processed.y_right);

        xQueueOverwrite(xTofQueue, &tof_processed);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

//void imu_task(void *parameters){
//
//    imu_pack_t imu_data;
//    ISM330DHCX_Axes_t gyro_data;
//    ISM330DHCX_Axes_t acc_data;
//
//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);  // ISM CS
//    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);  // Mag CS
//
//    ISM330DHCX_IO_t io_ctx;
//    io_ctx.BusType  = ISM330DHCX_SPI_4_WIRE;
//    io_ctx.Address  = 0;
//    io_ctx.Init     = BSP_SPI1_Init;
//    io_ctx.DeInit   = BSP_SPI1_DeInit;
//    io_ctx.WriteReg = BSP_SPI1_WriteReg;
//    io_ctx.ReadReg  = BSP_SPI1_ReadReg;
//    io_ctx.GetTick  = BSP_GetTick;
//
//    ISM330DHCX_RegisterBusIO(&ism330dhcx_obj, &io_ctx);
//
//    if (ISM330DHCX_Init(&ism330dhcx_obj) != ISM330DHCX_OK) {
//        printf("ISM330DHCX Init Failed!\r\n");
//    }
//
//    // Disable I2C on ISM to avoid bus conflicts
//    uint8_t ctrl4_val = 0x04;
//    BSP_SPI1_WriteReg(0, 0x13, &ctrl4_val, 1);
//
//    ISM330DHCX_ACC_Enable(&ism330dhcx_obj);
//    ISM330DHCX_GYRO_Enable(&ism330dhcx_obj);
//
//    printf("Mag Init Started \r\n");
//    if (MMC5983_Init(&myMag, &hspi1, CS2_GPIO_Port, CS2_Pin) != MMC5983MA_OK) {
//        printf("Magnetometer Init Failed!\r\n");
//    }
////    MMC5983_SetContinuousModeFrequency(&myMag,100);
//    MMC5983_EnableContinuousMode(&myMag);
//    MMC5983_SetFilterBandwidth(&myMag, 100);
//    MMC5983_PerformResetOperation(&myMag);
//    printf("Mag init successful \r\n");
//
//    uint32_t rawX = 0, rawY = 0, rawZ = 0;
//    double wrld_heading = 0.0, deviation = 0.0;
//
//    // FreeRTOS pacing variables for 100 Hz (10ms)
//    TickType_t xLastWakeTime = xTaskGetTickCount();
//    const TickType_t xFrequency = pdMS_TO_TICKS(10);
//
//
//    while(1){
//        // Enforce exact 100Hz execution rate
//        vTaskDelayUntil(&xLastWakeTime, xFrequency);
//        // 1. Read IMU (Accel & Gyro)
//        if (ISM330DHCX_GYRO_GetAxes(&ism330dhcx_obj, &gyro_data) == ISM330DHCX_OK &&
//            ISM330DHCX_ACC_GetAxes(&ism330dhcx_obj, &acc_data) == ISM330DHCX_OK)
//        {
//            // GYRO (Convert mdps to dps or rad/s if needed)
//            imu_data.gyro[0] = gyro_data.x / 1000.0f;
//            imu_data.gyro[1] = gyro_data.y / 1000.0f;
//            imu_data.gyro[2] = gyro_data.z / 1000.0f;
//
//            // ACCEL (Convert mg to m/s^2)
//            imu_data.acc[0] = (acc_data.x / 1000.0f) * 9.80665f;
//            imu_data.acc[1] = (acc_data.y / 1000.0f) * 9.80665f;
//            imu_data.acc[2] = (acc_data.z / 1000.0f) * 9.80665f;
//        }
//
//        // 2. Read Magnetometer
//        if (MMC5983_GetMeasurementXYZ(&myMag, &rawX, &rawY, &rawZ) == MMC5983MA_OK)
//        {
//            // Raw to MicroTesla Conversion - 18bit sensor
//            float uT_x = ((float)rawX - 131072.0f) / 131072.0f * 800.0f;
//            float uT_y = ((float)rawY - 131072.0f) / 131072.0f * 800.0f;
//            float uT_z = ((float)rawZ - 131072.0f) / 131072.0f * 800.0f;
//
//            // Hard Iron Calibration
//            float hi_x = uT_x - offset_x;
//            float hi_y = uT_y - offset_y;
//            float hi_z = uT_z - offset_z;
//
//            // Soft Iron Calibration
//            float cal_x = (hi_x * soft_iron[0][0]) + (hi_y * soft_iron[0][1]) + (hi_z * soft_iron[0][2]);
//            float cal_y = (hi_x * soft_iron[1][0]) + (hi_y * soft_iron[1][1]) + (hi_z * soft_iron[1][2]);
//            float cal_z = (hi_x * soft_iron[2][0]) + (hi_y * soft_iron[2][1]) + (hi_z * soft_iron[2][2]);
//
//            imu_data.mag[0] = cal_x;
//            imu_data.mag[1] = cal_y;
//            imu_data.mag[2] = cal_z;
//
//            wrld_heading = atan2(cal_y, cal_x);
//            wrld_heading = (wrld_heading / M_PI) * 180.0;
//            wrld_heading += 180.0;
//
//            if (initial_wrld_heading < -999.0) {
//                initial_wrld_heading = wrld_heading;
//                printf(">>> Starting Orientation Set: %.1f <<<\r\n", initial_wrld_heading);
//            }
//
//            relative_heading = wrld_heading - initial_wrld_heading;
//            if (relative_heading < 0.0)     relative_heading += 360.0;
//            if (relative_heading >= 360.0)  relative_heading -= 360.0;
//
//            imu_data.heading = (float)relative_heading;
//            set_current_heading_rad(imu_data.heading * ((float)M_PI / 180.0f));
//
//            deviation = relative_heading;
//            if (deviation > 180.0) deviation -= 360.0;
//
////             printf("rawREL: %.1f | DEV: %.1f \r\n", relative_heading, deviation);
//
//        }
//
//        // 3. Broadcast the completed snapshot to the navigation task
//        if (xImuQueue != NULL) {
//            xQueueOverwrite(xImuQueue, &imu_data);
//        }
//    }
//}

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

void imu_task(void *parameters)
{
    (void)parameters;

    imu_pack_t imu_data = {0};
    ISM330DHCX_Axes_t gyro_data = {0};
    ISM330DHCX_Axes_t acc_data = {0};

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);  // ISM CS
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);  // Mag CS

    ISM330DHCX_IO_t io_ctx = {0};
    io_ctx.BusType  = ISM330DHCX_SPI_4_WIRE;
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

    // Disable I2C on ISM to avoid bus conflicts
    uint8_t ctrl4_val = 0x04;
    BSP_SPI1_WriteReg(0, 0x13, &ctrl4_val, 1);

    ISM330DHCX_ACC_Enable(&ism330dhcx_obj);
    ISM330DHCX_GYRO_Enable(&ism330dhcx_obj);

    printf("Mag Init Started \r\n");
    if (MMC5983_Init(&myMag, &hspi1, CS2_GPIO_Port, CS2_Pin) != MMC5983MA_OK) {
        printf("Magnetometer Init Failed!\r\n");
    }

    MMC5983_SetFilterBandwidth(&myMag, 800);
    MMC5983_EnableAutomaticSetReset(&myMag);
    // Keep continuous mode OFF when using GetMeasurementXYZ
    printf("Mag init successful \r\n");

    uint32_t rawX = 0, rawY = 0, rawZ = 0;
    double wrld_heading = 0.0, deviation = 0.0;

    // Complementary filter & gyro bias calibration state
    const float dt = 0.010f;            // 100 Hz (10 ms)
    const float alpha = 0.98f;          // 98% gyro, 2% mag per step
    const uint16_t BIAS_SAMPLES = 100;  // ~1.0 s stationary at boot

    float gyro_z_bias_dps = 0.0f;
    double gyro_bias_sum = 0.0;
    uint16_t bias_count = 0;
    bool gyro_bias_ready = false;

    float fused_heading_deg = 0.0f;
    float mag_rel_deg = 0.0f;
    bool heading_init = false;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    uint32_t print_divider = 0;
    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Read IMU (Accel & Gyro)
        float gz_dps_clean = 0.0f;
        bool imu_ok = (ISM330DHCX_GYRO_GetAxes(&ism330dhcx_obj, &gyro_data) == ISM330DHCX_OK &&
                       ISM330DHCX_ACC_GetAxes(&ism330dhcx_obj, &acc_data) == ISM330DHCX_OK);

        if (imu_ok) {
            float gz_dps_raw = gyro_data.z / 1000.0f;

            imu_data.gyro[0] = gyro_data.x / 1000.0f;
            imu_data.gyro[1] = gyro_data.y / 1000.0f;
            imu_data.gyro[2] = gz_dps_raw;

            imu_data.acc[0] = (acc_data.x / 1000.0f) * 9.80665f;
            imu_data.acc[1] = (acc_data.y / 1000.0f) * 9.80665f;
            imu_data.acc[2] = (acc_data.z / 1000.0f) * 9.80665f;

            if (!gyro_bias_ready) {
                gyro_bias_sum += (double)gz_dps_raw;
                if (++bias_count >= BIAS_SAMPLES) {
                    gyro_z_bias_dps = (float)(gyro_bias_sum / (double)bias_count);
                    gyro_bias_ready = true;
                }
            } else {
                gz_dps_clean = gz_dps_raw - gyro_z_bias_dps;
            }
        }

        // 2. Read Magnetometer (single-shot)
        bool mag_ok = false;
        if (MMC5983_GetMeasurementXYZ(&myMag, &rawX, &rawY, &rawZ)) {
            float uT_x = (((float)rawX - 131072.0f) / 131072.0f) * 800.0f;
            float uT_y = (((float)rawY - 131072.0f) / 131072.0f) * 800.0f;
            float uT_z = (((float)rawZ - 131072.0f) / 131072.0f) * 800.0f;

            // Hard Iron Calibration
            float hi_x = uT_x - offset_x;
            float hi_y = uT_y - offset_y;
            float hi_z = uT_z - offset_z;

            // Soft Iron Calibration
            float cal_x = (hi_x * soft_iron[0][0]) + (hi_y * soft_iron[0][1]) + (hi_z * soft_iron[0][2]);
            float cal_y = (hi_x * soft_iron[1][0]) + (hi_y * soft_iron[1][1]) + (hi_z * soft_iron[1][2]);
            float cal_z = (hi_x * soft_iron[2][0]) + (hi_y * soft_iron[2][1]) + (hi_z * soft_iron[2][2]);

            imu_data.mag[0] = cal_x;
            imu_data.mag[1] = cal_y;
            imu_data.mag[2] = cal_z;

            wrld_heading = (atan2(cal_y, cal_x) / M_PI) * 180.0 + 180.0;

            if (initial_wrld_heading < -999.0) {
                initial_wrld_heading = wrld_heading;
                printf(">>> Starting Orientation Set: %.1f <<<\r\n", initial_wrld_heading);
            }

            mag_rel_deg = wrap_deg_360((float)(wrld_heading - initial_wrld_heading));
            mag_ok = true;
        }

        // 3. Complementary Filter (predict with Gyro Z, correct toward Mag)
        if (!heading_init && mag_ok) {
            fused_heading_deg = mag_rel_deg;
            heading_init = true;
        } else if (heading_init) {
            if (imu_ok && gyro_bias_ready) {
                fused_heading_deg = wrap_deg_360(fused_heading_deg + (gz_dps_clean * dt));
            }
            if (mag_ok) {
                float err_deg = wrap_deg_180(mag_rel_deg - fused_heading_deg);
                fused_heading_deg = wrap_deg_360(fused_heading_deg + ((1.0f - alpha) * err_deg));
            }
        }

        relative_heading = (double)fused_heading_deg;
        imu_data.heading = fused_heading_deg;
        set_current_heading_rad(imu_data.heading * ((float)M_PI / 180.0f));

        deviation = (double)wrap_deg_180(fused_heading_deg);

//        if (++print_divider >= 5) { // 5 * 10ms = 50ms (20 Hz)
//            print_divider = 0;
//            printf(">fused_deg:%.2f>mag_deg:%.2f>gz_dps:%.2f>mag_ok:%d>dev:%.2f\r\n",
//                   fused_heading_deg,
//                   mag_rel_deg,
//                   gz_dps_clean,
//                   mag_ok ? 1 : 0,
//                   deviation);
//        }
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
        if (xQueueReceive(xJoystickQueue, buffer, portMAX_DELAY) == pdPASS) {
            if (sscanf(buffer, "S:%f,T:%f", &speed, &turn) == 2) {
                if (speed > max_joy_speed_mps)  speed = max_joy_speed_mps;
                if (speed < -max_joy_speed_mps) speed = -max_joy_speed_mps;

                float boosted_turn = turn * angular_gain;

                float ang_R, ang_L;
                CalcIK(speed, boosted_turn, &ang_R, &ang_L);

                int16_t target_ticks_A = METERS_TO_TICKS(ang_R);
                int16_t target_ticks_B = METERS_TO_TICKS(ang_L);

                uint32_t packed_value = ((uint32_t)(uint16_t)target_ticks_A << 16) | (uint16_t)target_ticks_B;
                xTaskNotify(motor_task_handler, packed_value, eSetValueWithOverwrite);
            }
        }
    }
}

void vOdometryTask(void *parameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 100 Hz

    // Initialize previous counter state
    Read_Encoder_Deltas();

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Read deltas once per control loop
        EncoderDeltas_t deltas = Read_Encoder_Deltas();

        // Update global pose integration
        UpdateOdometry(deltas.deltaA, deltas.deltaB, 0.010f);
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

void vMotorController(void *parameters)
{
    (void)parameters;

    uint32_t packed_value = 0;
    int16_t notif_ticks_A = 0;
    int16_t notif_ticks_B = 0;

    static scurve_vel_t scurve_A = { .vel = 0.0f, .accel = 0.0f };
    static scurve_vel_t scurve_B = { .vel = 0.0f, .accel = 0.0f };
    static float filt_speed_A_ms = 0.0f;
    static float filt_speed_B_ms = 0.0f;

    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    /* Initialize previous encoder references before entering the 10 ms loop */
    Read_Encoder_Deltas();

    const float dt = 0.010f;
    const float base_meters_per_tick = ((float)M_PI * WHEEL_DIAMETER_M) / (float)ENCODER_TICKS_PER_REV;
    const float base_ticks_per_meter = (float)ENCODER_TICKS_PER_REV / ((float)M_PI * WHEEL_DIAMETER_M);

    /* Per-wheel calibration factors to counter physical tire/grip/diameter bias */
    const float wheel_scale_A = 1.00f;
    const float wheel_scale_B = 1.00f;

    const float meters_per_tick_A = base_meters_per_tick * wheel_scale_A;
    const float meters_per_tick_B = base_meters_per_tick * wheel_scale_B;
    const float ticks_per_meter_A = base_ticks_per_meter / wheel_scale_A;
    const float ticks_per_meter_B = base_ticks_per_meter / wheel_scale_B;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    uint32_t print_counter = 0;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        /* 1. Sample hardware encoder deltas once per 10 ms tick and update odometry */
        EncoderDeltas_t deltas = Read_Encoder_Deltas();
        UpdateOdometry(deltas.deltaA, deltas.deltaB, dt);

        if (reset_odom_flag == 1) {
            Reset_Odometry();
        }

        latest_cntA = deltas.current_cntA;
        latest_cntB = deltas.current_cntB;

        /* 2. Safety check: disarm or flip forces zero output and clears controller state */
        if (!motors_armed || is_robot_flipped) {
            notif_ticks_A = 0;
            notif_ticks_B = 0;
            scurve_A.vel = 0.0f;
            scurve_A.accel = 0.0f;
            scurve_B.vel = 0.0f;
            scurve_B.accel = 0.0f;
            filt_speed_A_ms = 0.0f;
            filt_speed_B_ms = 0.0f;
            speed_pid_A.integral = 0.0f;
            speed_pid_A.prev_error = 0.0f;
            speed_pid_B.integral = 0.0f;
            speed_pid_B.prev_error = 0.0f;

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
            cmd_speed_A_ms = (float)notif_ticks_A * meters_per_tick_A;
            cmd_speed_B_ms = (float)notif_ticks_B * meters_per_tick_B;
        }

        bool target_is_zero = (fabsf(cmd_speed_A_ms) < 0.001f) && (fabsf(cmd_speed_B_ms) < 0.001f);
        if (target_is_zero) {
            speed_pid_A.integral = 0.0f;
            speed_pid_A.prev_error = 0.0f;
            speed_pid_B.integral = 0.0f;
            speed_pid_B.prev_error = 0.0f;
        }

        /* 5. Profile target speed and measure filtered wheel speed (m/s) */
        float ramped_speed_A_ms = StepSCurveVel(&scurve_A, cmd_speed_A_ms, MAX_ACCEL_MPS2, MAX_JERK_MPS3, dt);
        float ramped_speed_B_ms = StepSCurveVel(&scurve_B, cmd_speed_B_ms, MAX_ACCEL_MPS2, MAX_JERK_MPS3, dt);

        float raw_speed_A_ms = ((float)deltas.deltaA / dt) * meters_per_tick_A;
        float raw_speed_B_ms = ((float)deltas.deltaB / dt) * meters_per_tick_B;

        filt_speed_A_ms = FilterWheelSpeed(filt_speed_A_ms, raw_speed_A_ms, VEL_LPF_ALPHA);
        filt_speed_B_ms = FilterWheelSpeed(filt_speed_B_ms, raw_speed_B_ms, VEL_LPF_ALPHA);

        /* 6. Stop cleanly once zero target and low speed are reached; otherwise run wheel PIDs */
        if (target_is_zero &&
            fabsf(filt_speed_A_ms) < STOP_SPEED_THRESH &&
            fabsf(filt_speed_B_ms) < STOP_SPEED_THRESH) {
            scurve_A.vel = 0.0f;
            scurve_A.accel = 0.0f;
            scurve_B.vel = 0.0f;
            scurve_B.accel = 0.0f;
            ramped_speed_A_ms = 0.0f;
            ramped_speed_B_ms = 0.0f;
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

            float cmd_A = Compute_PID(&speed_pid_A, error_A, dt);
            float cmd_B = Compute_PID(&speed_pid_B, error_B, dt);

            Move_MotorA((int16_t)cmd_A);
            Move_MotorB((int16_t)cmd_B);
        }

        /* 7. Optional throttled Teleplot output */
//        if (++print_counter >= TELEPLOT_DIVIDER) {
//            print_counter = 0;
//            printf(">cmd:%.3f>scurveA:%.3f>scurveB:%.3f>actualA:%.3f>actualB:%.3f\r\n",
//                   testmode ? user_target_speed_ms : ((cmd_speed_A_ms + cmd_speed_B_ms) * 0.5f),
//                   ramped_speed_A_ms,
//                   ramped_speed_B_ms,
//                   filt_speed_A_ms,
//                   filt_speed_B_ms);
//        }
    }
}


void vLocalNavigationTask(void *parameters)
{
    tof_pack_t tof_data;
    imu_pack_t imu_data;


    bool last_has_left = false;
    while (system_started == 1) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(40); // 50Hz

//    const float TARGET_WALL_DIST_MM = 100.0f;
//    const float TARGET_HEADING_RAD = 0.0f;
//    const float FRONT_OBSTACLE_THRESHOLD_MM = 100.0f; // Stop or slow down if wall is closer than 10cm ahead
    const float Y_ERR_TOLERANCE_MM = 5.0f;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Safe 50ms timeout to prevent locking up the loop
        if (xQueueReceive(xTofQueue, &tof_data, pdMS_TO_TICKS(50)) == pdPASS &&
            xQueueReceive(xImuQueue, &imu_data, pdMS_TO_TICKS(50)) == pdPASS)
        {
            float current_yaw_rad = imu_data.heading * (M_PI / 180.0f);
            float y_left_tof = tof_data.y_left;
            float y_right_tof = tof_data.y_right;
            float x_front_tof = tof_data.x_front; // <--- Your new center sensor data!

            // 1. Heading & Lateral Error Calculation
            float theta_err = TARGET_HEADING_RAD - current_yaw_rad;

            bool has_left = last_has_left
                ? (y_left_tof < WALL_THRESHOLD_MM + 20.0f)   // stay locked in
                : (y_left_tof < WALL_THRESHOLD_MM - 20.0f);  // harder to enter
            last_has_left = has_left;

            float y_err = 0.0f;
            y_err = y_right_tof - y_left_tof;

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

            // 4. Inverse Kinematics & Motor Execution
            float ang_R, ang_L;
            CalcIK(v_cmd, omega_cmd, &ang_R, &ang_L);

            int16_t target_ticks_A = METERS_TO_TICKS(ang_R);
            int16_t target_ticks_B = METERS_TO_TICKS(ang_L);

            uint32_t packed_value = ((uint32_t)(uint16_t)target_ticks_A << 16) | (uint16_t)target_ticks_B;

            if (!joystick_mode && !heading_test_enabled) {
                xTaskNotify(motor_task_handler, packed_value, eSetValueWithOverwrite);
            }

            telemetry_pack_t tel;
            tel.pose.x = robot_pose.x;
            tel.pose.y = robot_pose.y;
			tel.pose.theta = robot_pose.theta;
            tel.tof = tof_data;
			tel.imu = imu_data;
			tel.y_err = y_err;
			tel.theta_err = theta_err;
			tel.v_cmd = v_cmd;
			tel.omega_cmd = omega_cmd;
			tel.encA = latest_cntA;
			tel.encB = latest_cntB;

			if (xTelemetryQueue != NULL) {
				xQueueOverwrite(xTelemetryQueue, &tel);
			}
        }
    }
}


void xOrientationCheckTask(void *parameters)
{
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
                printf("Motor State: %d",m);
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
float h_val = 0.0f;
int h_en = 0;
void main_task(void *parameters)
{
    (void)parameters;
    char local_rx_buffer[32];
    float p = 0.0f, i = 0.0f, d = 0.0f, val = 0.0f;
    float h_val = 0.0f;
    int toggle_val = 0;
    int odo_val = 0;

    while (1) {
        if (xQueueReceive(xUartRxQueue, local_rx_buffer, portMAX_DELAY) == pdPASS) {

            /* --- TESTMODE TOGGLE: "T,1" (ON) or "T,0" (OFF) --- */
            if (sscanf(local_rx_buffer, "T,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    testmode = true;
                    heading_test_enabled = false;
                    user_target_speed_ms = 0.0f;
                    speed_pid_A.integral = 0.0f;
                    speed_pid_A.prev_error = 0.0f;
                    speed_pid_B.integral = 0.0f;
                    speed_pid_B.prev_error = 0.0f;
                    printf(">>> Testmode ENABLED (set wheel speed with s,<m/s>). <<<\r\n");
                } else if (toggle_val == 0) {
                    testmode = false;
                    user_target_speed_ms = 0.0f;
                    speed_pid_A.integral = 0.0f;
                    speed_pid_A.prev_error = 0.0f;
                    speed_pid_B.integral = 0.0f;
                    speed_pid_B.prev_error = 0.0f;
                    printf(">>> Testmode DISABLED (using target ticks / wall PID). <<<\r\n");
                }
            }

            /* --- JOYSTICK MODE TOGGLE: "J,1" (ON) or "J,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "J,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (!joystick_mode) {
                        joystick_mode = true;
                        heading_test_enabled = false;
                        set_target_heading_rad(get_current_heading_rad());
                        heading_pid.integral = 0.0f;
                        heading_pid.prev_error = 0.0f;

                        if (joystick_task_handler == NULL) {
                            xTaskCreate(vJoystickTask, "JoystickTask", 512, NULL, 2, &joystick_task_handler);
                        } else {
                            vTaskResume(joystick_task_handler);
                        }

                        uint32_t zero_pack = 0;
                        xTaskNotify(motor_task_handler, zero_pack, eSetValueWithOverwrite);
                        printf(">>> Joystick Mode ENABLED. Navigation Suspended. <<<\r\n");
                    }
                } else if (toggle_val == 0) {
                    if (joystick_mode) {
                        joystick_mode = false;
                        if (joystick_task_handler != NULL) {
                            vTaskSuspend(joystick_task_handler);
                        }
                        printf(">>> Joystick Mode DISABLED. Navigation Resumed. <<<\r\n");
                    } else {
                        printf(">>> Joystick Mode is ALREADY Disabled. <<<\r\n");
                    }
                }
            }

            /* --- HEADING TEST TOGGLE: "HT,1" (ON) or "HT,0" (OFF) --- */
            else if (sscanf(local_rx_buffer, "HT,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    heading_test_enabled = true;
                    testmode = false;
                    set_target_heading_rad(get_current_heading_rad());
                    heading_pid.integral = 0.0f;
                    heading_pid.prev_error = 0.0f;
                    printf(">>> Heading Test ENABLED (%.2f m/s) <<<\r\n", heading_test_base_speed_mps);
                } else {
                    heading_test_enabled = false;
                    heading_pid.integral = 0.0f;
                    heading_pid.prev_error = 0.0f;
                    uint32_t zero_pack = 0;
                    xTaskNotify(motor_task_handler, zero_pack, eSetValueWithOverwrite);
                    printf(">>> Heading Test DISABLED <<<\r\n");
                }
            }

            /* --- MANUAL TARGET HEADING & TRIM SIGN --- */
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
            else if (sscanf(local_rx_buffer, "MC,%d", &toggle_val) == 1) {
                motioncal_stream_enabled = (toggle_val == 1);
                printf("MotionCal stream: %s\r\n", motioncal_stream_enabled ? "ON" : "OFF");
            }

            /* --- MOTOR STATE & SPEED --- */
            else if (sscanf(local_rx_buffer, "M,%d", &toggle_val) == 1) {
                if (toggle_val == 1) {
                    if (is_robot_flipped) {
                        motors_armed = false;
                        printf("Cannot arm: robot is still detected as flipped.\r\n");
                    } else {
                        speed_pid_A.integral = 0.0f;
                        speed_pid_A.prev_error = 0.0f;
                        speed_pid_B.integral = 0.0f;
                        speed_pid_B.prev_error = 0.0f;
                        heading_pid.integral = 0.0f;
                        heading_pid.prev_error = 0.0f;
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

            /* --- FALLBACK --- */
            else {
                printf("Invalid format. Use: T,0/1 | J,0/1 | HT,0/1 | h/hd/hs | hp/hi/hkd | pA/iA/dA | pB/iB/dB | wp/wi/wd | M | s/v | odr | usb\r\n");
            }
        }
    }
}

void vTelemetryTask(void *parameters)
{
    telemetry_pack_t tel;

    while (1)
    {
        // Block until the navigation task sends new data (runs at ~50Hz)
        if (xQueueReceive(xTelemetryQueue, &tel, portMAX_DELAY) == pdPASS)
        {
            printf("%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d\r\n",
                   tel.tof.y_left,       // Accessing nested struct
                   tel.tof.x_front,      // Accessing nested struct
                   tel.tof.y_right,
				   tel.pose.x,
				   tel.pose.y,
				   tel.pose.theta,
                   tel.y_err,
                   tel.theta_err,
                   tel.v_cmd,
                   tel.omega_cmd,
                   (int)tel.encA,
                   (int)tel.encB);
        }
    }
}

/* Tuneable manual target heading & test toggle variables (can also be updated from main_task) */

static float LowPass1P(float prev, float sample, float alpha)
{
    if (alpha <= 0.0f) return prev;
    if (alpha >= 1.0f) return sample;
    return prev + alpha * (sample - prev);
}

void vHeadingTestTask(void *parameters)
{
    (void)parameters;

    const float dt = 0.010f; /* 100 Hz (10 ms) control/log loop */
    const float base_meters_per_tick = ((float)M_PI * WHEEL_DIAMETER_M) / (float)ENCODER_TICKS_PER_REV;
    const float base_ticks_per_meter = (float)ENCODER_TICKS_PER_REV / ((float)M_PI * WHEEL_DIAMETER_M);
    const float trim_lpf_alpha = 0.5f; /* Tune ~0.3f–0.7f; higher = faster, lower = smoother */

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10);
    uint32_t log_divider = 0;
    float trim_filt = 0.0f;
    bool trim_filt_init = false;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (!heading_test_enabled || !motors_armed || is_robot_flipped) {
            heading_pid.integral = 0.0f;
            heading_pid.prev_error = 0.0f;
            trim_filt = 0.0f;
            trim_filt_init = false;
            continue;
        }

        float target_rad = get_target_heading_rad();
        float current_rad = normalize_angle(get_current_heading_rad());
        float heading_err = normalize_angle(target_rad - current_rad);

        /* Outer heading PID produces steering trim (m/s split between left/right) */
        const float deadband_rad = 0.00872665f; /* ~1.7 deg deadband; test ~0.026f–0.035f (1.5–2.0 deg) */
        float pid_err = (fabsf(heading_err) < deadband_rad) ? 0.0f : heading_err;

        float raw_trim = heading_test_trim_sign * Compute_PID(&heading_pid, pid_err, dt);

        if (!trim_filt_init) {
            trim_filt = raw_trim;
            trim_filt_init = true;
        } else {
            trim_filt = LowPass1P(trim_filt, raw_trim, trim_lpf_alpha);
        }

        float trim = trim_filt;
        float base_v = heading_test_base_speed_mps;
        float left_sp_ms  = base_v - trim;
        float right_sp_ms = base_v + trim;

        int16_t ticks_A = (int16_t)lroundf(left_sp_ms * base_ticks_per_meter);
        int16_t ticks_B = (int16_t)lroundf(right_sp_ms * base_ticks_per_meter);

        uint32_t packed_value = ((uint32_t)(uint16_t)ticks_A << 16) | (uint16_t)ticks_B;
        xTaskNotify(motor_task_handler, packed_value, eSetValueWithOverwrite);

        /* Print Teleplot series every 20 ms (50 Hz) for clean step/response curves */
        if (++log_divider >= 2) {
            log_divider = 0;
            float target_deg = target_rad * (180.0f / (float)M_PI);
            float actual_deg = current_rad * (180.0f / (float)M_PI);
            printf(">target_deg:%.2f>actual_deg:%.2f>err_rad:%.4f>trim:%.4f\r\n",
                   target_deg,
                   actual_deg,
                   heading_err,
                   trim);
        }

        (void)base_meters_per_tick;
    }
}


void vMotionCalTask(void *parameters)
{
    (void)parameters;
    imu_pack_t imu_snapshot;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); /* 50 Hz stream for MotionCal */

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        if (!motioncal_stream_enabled) {
            continue;
        }

        /* Read latest IMU/Mag snapshot published by imu_task */
        if (xQueuePeek(xImuQueue, &imu_snapshot, 0) == pdPASS) {
            /* Scale uT to integer counts for MotionCal (0,0,0 for unused accel/gyro) */
            int mx = (int)lroundf(imu_snapshot.mag[0] * 10.0f);
            int my = (int)lroundf(imu_snapshot.mag[1] * 10.0f);
            int mz = (int)lroundf(imu_snapshot.mag[2] * 10.0f);

            printf("Raw:0,0,0,0,0,0,%d,%d,%d\r\n", mx, my, mz);
        }
    }
}
