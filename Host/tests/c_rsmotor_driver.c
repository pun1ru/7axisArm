#include <stdio.h>
#include <string.h>

#include "RSMotor.h"

#define TEST_MAX_FRAMES 64U

typedef struct {
    uint32_t id;
    uint8_t data[CAN_FRAME_DATA_MAX];
} TestFrame_t;

static TestFrame_t g_frames[TEST_MAX_FRAMES];
static unsigned g_frame_count;
static RSMotor_t g_motor;

uint32_t HAL_GetTick(void)
{
    return 1U;
}

int CANTransmit_Enqueue(FDCAN_HandleTypeDef *hcan, uint16_t std_id,
                        const uint8_t data[CAN_FRAME_DATA_MAX])
{
    (void)hcan;
    (void)std_id;
    (void)data;
    return 0;
}

int CANTransmit_EnqueueExtended(
    FDCAN_HandleTypeDef *hcan, uint32_t ext_id,
    const uint8_t data[CAN_FRAME_DATA_MAX])
{
    (void)hcan;
    if (g_frame_count < TEST_MAX_FRAMES) {
        g_frames[g_frame_count].id = ext_id;
        memcpy(g_frames[g_frame_count].data, data, CAN_FRAME_DATA_MAX);
        ++g_frame_count;
    }
    return 1;
}

void Motor_BaseInit(Motor_t *motor, FDCAN_HandleTypeDef *can,
                    uint16_t zero_point, bool inverse, float gear_ratio)
{
    motor->can = can;
    motor->zero_point = zero_point;
    motor->inverse = inverse;
    motor->gear_ratio = gear_ratio;
    motor->feedback_id_mask = 0xFFFFFFFFU;
    motor->feedback.status = MOTOR_NO_FEEDBACK;
}

void Motor_UpdateFeedbackAngle(Motor_t *motor, float angle_rad)
{
    motor->feedback.abs_angle_rad = angle_rad;
}

static void FloatToBytes(float value, uint8_t *data)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    data[0] = (uint8_t)bits;
    data[1] = (uint8_t)(bits >> 8U);
    data[2] = (uint8_t)(bits >> 16U);
    data[3] = (uint8_t)(bits >> 24U);
}

int main(void)
{
    char command[24];

    while (scanf("%23s", command) == 1)
    {
        if (strcmp(command, "init") == 0)
        {
            int model, motor_id, master_id, zero_point, inverse, mode;
            RSMotorConfig_t config;
            if (scanf("%d %d %d %d %d %d", &model, &motor_id, &master_id,
                      &zero_point, &inverse, &mode) != 6) {
                return 2;
            }
            memset(&config, 0, sizeof(config));
            config.model = (RSMotorModel_t)model;
            config.motor_id = (uint8_t)motor_id;
            config.master_id = (uint8_t)master_id;
            config.zero_point = (uint16_t)zero_point;
            config.inverse = inverse != 0;
            config.control_mode = (ControlMode_t)mode;
            RSMotor_Init(&g_motor, NULL, &config);
            g_frame_count = 0U;
        }
        else if (strcmp(command, "enable") == 0)
        {
            g_motor.base.motorops.enable(&g_motor.base);
        }
        else if (strcmp(command, "torque") == 0)
        {
            float torque;
            if (scanf("%f", &torque) != 1) return 2;
            g_motor.base.motorcmd.control_mode = MODE_TORQUE;
            g_motor.base.motorcmd.torque = torque;
            RSMotor_SendCommand(&g_motor);
        }
        else if (strcmp(command, "mit") == 0)
        {
            float position, velocity, kp, kd, torque;
            if (scanf("%f %f %f %f %f", &position, &velocity, &kp, &kd,
                      &torque) != 5) {
                return 2;
            }
            g_motor.base.motorcmd.control_mode = MODE_MIT;
            g_motor.base.motorcmd.position = position;
            g_motor.base.motorcmd.velocity = velocity;
            g_motor.base.motorcmd.kp = kp;
            g_motor.base.motorcmd.kd = kd;
            g_motor.base.motorcmd.torque = torque;
            RSMotor_SendCommand(&g_motor);
        }
        else if (strcmp(command, "mode") == 0)
        {
            int mode;
            if (scanf("%d", &mode) != 1) return 2;
            g_motor.base.motorcmd.control_mode = (ControlMode_t)mode;
        }
        else if (strcmp(command, "value") == 0)
        {
            float value;
            if (scanf("%f", &value) != 1) return 2;
            if (g_motor.base.motorcmd.control_mode == MODE_POSITION) {
                g_motor.base.motorcmd.position = value;
            } else if (g_motor.base.motorcmd.control_mode == MODE_VELOCITY) {
                g_motor.base.motorcmd.velocity = value;
            } else {
                g_motor.base.motorcmd.current = value;
            }
            RSMotor_SendCommand(&g_motor);
        }
        else if (strcmp(command, "feedback") == 0)
        {
            int fault, position, velocity, torque, temperature;
            uint32_t id;
            uint8_t data[CAN_FRAME_DATA_MAX];
            if (scanf("%u %d %d %d %d %d", &id, &fault, &position,
                      &velocity, &torque, &temperature) != 6) {
                return 2;
            }
            data[0] = (uint8_t)(position >> 8);
            data[1] = (uint8_t)position;
            data[2] = (uint8_t)(velocity >> 8);
            data[3] = (uint8_t)velocity;
            data[4] = (uint8_t)(torque >> 8);
            data[5] = (uint8_t)torque;
            data[6] = (uint8_t)(temperature >> 8);
            data[7] = (uint8_t)temperature;
            RSMotor_Feedback(&g_motor, data,
                             (2UL << 24U) |
                             ((uint32_t)fault << 16U) |
                             ((uint32_t)g_motor.motor_config.motor_id << 8U) |
                             g_motor.motor_config.master_id);
        }
        else if (strcmp(command, "mechpos") == 0)
        {
            float position;
            uint8_t data[CAN_FRAME_DATA_MAX] = {0x19, 0x70};
            if (scanf("%f", &position) != 1) return 2;
            FloatToBytes(position, &data[4]);
            RSMotor_Feedback(&g_motor, data,
                             (0x11UL << 24U) |
                             ((uint32_t)g_motor.motor_config.motor_id << 8U) |
                             g_motor.motor_config.master_id);
        }
        else if (strcmp(command, "dump") == 0)
        {
            printf("%.9g %.9g %.9g %.9g %u %u %u\n",
                   g_motor.base.feedback.multi_angle_rad,
                   g_motor.base.feedback.abs_angle_rad,
                   g_motor.base.feedback.omega_rads,
                   g_motor.base.feedback.torque_nm,
                   (unsigned)g_motor.base.feedback.temp,
                   (unsigned)g_motor.base.feedback.status,
                   g_motor.base.feedback.timestamp);
        }
        else if (strcmp(command, "frames") == 0)
        {
            for (unsigned i = 0U; i < g_frame_count; ++i) {
                printf("%08X", g_frames[i].id);
                for (unsigned j = 0U; j < CAN_FRAME_DATA_MAX; ++j) {
                    printf(" %02X", g_frames[i].data[j]);
                }
                printf("\n");
            }
            printf("END\n");
        }
        else if (strcmp(command, "clearframes") == 0)
        {
            g_frame_count = 0U;
        }
    }
    return 0;
}
