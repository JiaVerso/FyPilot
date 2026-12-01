#include <stdbool.h>
#include <stdint.h>

#include "control_task.h"
#include "uMcn.h"
#include "config.h"
#include "mp_time.h"
#include "receiver_crsf.h"
#include "attitude_task.h"
#include "uMcn_topic.h"
#include "SEGGER_RTT.h"
#include "pid.h"
#include "pid_init.h"
#include "QuaternionEKF.h"
#include "common/filter_math.h"

static struct rt_thread control_thread;
static uint8_t control_stack[CONTROL_THREAD_STACK_SIZE];
static bool started;
static rt_tick_t last_tick;

extern mcn_sub_t control_rc_sub;
extern mcn_sub_t control_attitude_sub;

 /*  */
rc_channels_msg_t rc;
attitude_msg_t attitude;

static rate_param_t rateConfig[XYZ_AXIS_COUNT] = {
        [FD_ROLL] =  { .rcCommandf = 0.0f, .centerSensitivity = 250.0f, .maxRate = 800.0f},
        [FD_PITCH] = { .rcCommandf = 0.0f, .centerSensitivity = 250.0f, .maxRate = 800.0f},
        [FD_YAW] =   { .rcCommandf = 0.0f, .centerSensitivity = 150.0f, .maxRate = 500.0f},
    };

/* 读取最新遥控器、姿态和陀螺仪快照，不要求话题有更新。 */
static bool control_read_input(void)
{
    if (mcn_copy(control_rc_sub, &rc, RT_FALSE) != MCN_OK)
        return false;

    if (mcn_copy(control_attitude_sub, &attitude, RT_FALSE) != MCN_OK)
        return false;

    if (!rc.valid || !attitude.valid)
        return false;

    // SEGGER_RTT_printf(0, "rc_channel[0]=%u, rc_channel[1]=%u, rc_channel[2]=%u, rc_channel[3]=%u\n", 
    //     (uint16_t)rc.raw[0],
    //     (uint16_t)rc.raw[1],
    //     (uint16_t)rc.raw[2],
    //     (uint16_t)rc.raw[3]
    // );

    // SEGGER_RTT_printf(0, "ROLL=%d mrad, PITCH=%d mrad, YAW=%d mrad\n",
    //     (int)(attitude.angle_rad[0] * 1000.0f),
    //     (int)(attitude.angle_rad[1] * 1000.0f),
    //     (int)(attitude.angle_rad[2] * 1000.0f)
    // );

    return true;
}

/* 清零 PID 积分、微分历史和外环分频计数 */
static void control_init(void)
{
    pidResetState(); 
}   

 /* 混控：throttle + 三轴控制量 -> motor[0..3] */
static bool mixer_update(const pidInput_t *input, float motor[4])
{
    (void)input;
    (void)motor;
    
    return false;
}

static float channel_to_rate(float normal, float centerSensitivity, float maxrate)
{
    /*  */
    float rcCommandf = normal;
    rcCommandf = constrainf(rcCommandf, -1.0f, 1.0f);
    float rcCommandfPow3 = rcCommandf * rcCommandf * rcCommandf;
    float value = centerSensitivity * rcCommandf + (maxrate - centerSensitivity) * rcCommandfPow3;

    return value;
}

/* 
 * input: 目标姿态与估计姿态 / (目标角速度与 gyro_rad_s -> 三轴控制量)
 * motor[]: 角度微调值，单位为 deg
 */
static bool control_update(pidInput_t *input, rate_param_t *rates, float motor[4])
{
    rates[FD_ROLL].rcCommandf  = crsf_to_normal(rc.raw[0]);
    rates[FD_PITCH].rcCommandf = crsf_to_normal(rc.raw[1]);
    rates[FD_YAW].rcCommandf   = crsf_to_normal(rc.raw[3]);

    float throttle = ((float)rc.raw[2] - (float)CRSF_RC_MIN_VALUE) / (float)(CRSF_RC_MAX_VALUE - CRSF_RC_MIN_VALUE);
    throttle = constrainf(throttle, 0.0f, 1.0f);

    switch (input->mode)
    {
    case PID_MODE_RATE:
        /* code */     

        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) 
        {
            input->gyro_deg_s[axis]   = attitude.gyro_rad_s[axis] * RAD_TO_DEG;
            input->attitude_deg[axis] = attitude.angle_rad[axis] * RAD_TO_DEG;

            input->rate_setpoint_deg_s[axis] = channel_to_rate(rates[axis].rcCommandf, rates[axis].centerSensitivity, rates[axis].maxRate);
                                    
            input->max_rc_rate_deg_s[axis] = rates[axis].maxRate;
        }

        input->throttle = throttle;
        input->mode = PID_MODE_RATE;

        pidController(pidProfiles(0), input);
        
        return true;

    case PID_MODE_ANGLE:
        /* code */
        break;

    case PID_MODE_HORIZON:
        /* code */
        break;
    
    default:
        break;
    }
    
    return false;
}

 /* 接入 PWM/DShot 驱动，按协议映射归一化电机命令 */
static void control_write_motor(const float motor[4])
{
    (void)motor;
}

static void control_thread_entry(void *parameter)
{
    (void)parameter;

    while (1)
    {
        pidInput_t input = {0};
        float motor[4] = {0};

        if (!control_read_input() || !control_update(&input, rateConfig, motor))
        {
            control_init();
            rt_memset(motor, 0, sizeof(motor));
        }

        control_write_motor(motor);
        rt_thread_delay_until(&last_tick, 4);
    }
    
}

rt_err_t mp_control_start(void)
{
    if (started)
        return -RT_EBUSY;

    control_init();

    pidResetProfiles();
    pidProfile_t *profile = pidProfilesMutable(0);
    if (!pidInit(profile, 4000)) {
        SEGGER_RTT_printf(0, "pidInit run failed...\n");
        return -RT_ERROR;
    }

    rt_err_t err = rt_thread_init(&control_thread, "mp_control",
                                control_thread_entry, RT_NULL,
                                control_stack, sizeof(control_stack),
                                7,
                                1);
    if (err != RT_EOK)
        return err;

    err = rt_thread_startup(&control_thread);
    if (err != RT_EOK)
    {
        rt_thread_detach(&control_thread);
        return err;
    }

    started = true;
    return RT_EOK;
}
