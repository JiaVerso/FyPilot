/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

 /* 段属性宏 */
#ifndef FAST_DATA_ZERO_INIT
#define FAST_DATA_ZERO_INIT  __attribute__((section(".fastram_bss"), aligned(4)))
#endif
#ifndef FAST_DATA
#define FAST_DATA            __attribute__((section(".fastram_data"), aligned(4)))
#endif
#ifndef FAST_CODE
#define FAST_CODE            __attribute__((section(".tcm_code")))
#endif

#define QUAD_MOTOR_COUNT 4

#define DYN_LPF_THROTTLE_STEPS           100
#define DYN_LPF_THROTTLE_UPDATE_DELAY_US 5000 

#ifndef MAX_SUPPORTED_MOTORS
#define MAX_SUPPORTED_MOTORS 8
#endif

 /* 支持的机架布局 */
typedef enum mixerMode
{
    MIXER_QUADX = 0,         /* 四轴 X */
    MIXER_QUADP = 1,         /* 四轴 P */
    MIXER_HEX6X = 2,         /* 六轴 X */
    MIXER_HEX6H = 3,         /* 六轴 H */
    MIXER_HEX6P = 4,         /* 六轴 P */
    MIXER_OCTOFLATX = 5,     /* 八轴平面 X8 */
} mixerMode_e;

 /* 混控算法 */
typedef enum mixerType
{
    MIXER_LEGACY = 0,           /* 经典混控 */
    MIXER_LINEAR = 1,           /* 线性混控 */
    MIXER_DYNAMIC = 2,          /* 动态混控 */
    MIXER_EZLANDING = 3,        /* 降落辅助 */
} mixerType_e;

 /* 单个电机的不同混控系数 */
typedef struct motorMixer_s {
    float throttle;
    float roll;
    float pitch;
    float yaw;
} motorMixer_t;

PG_DECLARE_ARRAY(motorMixer_t, MAX_SUPPORTED_MOTORS, customMotorMixer);

typedef struct mixerConfig_s {
    uint8_t mixerMode;
    bool yaw_motors_reversed;
    uint8_t crashflip_motor_percent;
    uint8_t crashflip_expo;
    uint8_t mixer_type;
#ifdef USE_RPM_LIMIT
    bool rpm_limit;
    uint16_t rpm_limit_p;
    uint16_t rpm_limit_i;
    uint16_t rpm_limit_d;
    uint16_t rpm_limit_value;
#endif
} mixerConfig_t;

PG_DECLARE(mixerConfig_t, mixerConfig);

#define CHANNEL_FORWARDING_DISABLED (uint8_t)0xFF

#ifdef USE_RPM_LIMIT
#define RPM_LIMIT_ACTIVE mixerConfig()->rpm_limit
#else
#define RPM_LIMIT_ACTIVE false
#endif

extern const mixer_t mixers[];

 /* 电机输出 */
extern float motor[MAX_SUPPORTED_MOTORS];

 /* 未解锁时的电机输出 */
extern float motor_disarmed[MAX_SUPPORTED_MOTORS];
struct rxConfig_s;

uint8_t getMotorCount(void);
float getMotorMixRange(void);
bool areMotorsRunning(void);
bool areMotorsSaturated(void);

void mixerLoadMix(int index, motorMixer_t *customMixers);
void initEscEndpoints(void);
void mixerInit(mixerMode_e mixerMode);
void mixerInitProfile(void);
void mixerResetRpmLimiter(void);
void mixerResetDisarmedMotors(void);
void mixTable(timeUs_t currentTimeUs);
void stopMotors(void);
void writeMotors(void);

bool mixerIsTricopter(void);

void mixerSetThrottleAngleCorrection(int correctionValue);
float mixerGetThrottle(void);
mixerMode_e getMixerMode(void);
bool mixerModeIsFixedWing(mixerMode_e mixerMode);
bool isFixedWing(void);

float getMotorOutputLow(void);
float getMotorOutputHigh(void);