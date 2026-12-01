/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-11-23 17:15:55
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-01 17:02:37
 * @FilePath: /FyPilot/applications/core/mixer/mixer_init.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "mixer.h"

typedef struct mixerRuntime_s {
    uint8_t motorCount;
    motorMixer_t currentMixer[MAX_SUPPORTED_MOTORS];
    bool feature3dEnabled;
    float motorOutputLow;
    float motorOutputHigh;
    float disarmMotorOutput;
    float deadbandMotor3dHigh;
    float deadbandMotor3dLow;
#ifdef USE_DYN_IDLE
    float dynIdleMaxIncrease;
    float dynIdleStartIncrease;
    float idleThrottleOffset;
    float dynIdleMinRps;
    float dynIdlePGain;
    float prevMinRps;
    float dynIdleIGain;
    float dynIdleDGain;
    float dynIdleI;
    float minRpsDelayK;
#endif
    float ezLandingThreshold;
    float ezLandingLimit;
    float ezLandingSpeed;
} mixerRuntime_t;

extern mixerRuntime_t mixerRuntime;