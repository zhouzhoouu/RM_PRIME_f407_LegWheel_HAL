#ifndef F407_RM_TMPLATE_HAL_LEG_H
#define F407_RM_TMPLATE_HAL_LEG_H

namespace Leg{

    void SetEnable(bool en);
    void SetForce(float torR, float torL, float NR, float NL);

    void UpdateState(
            float* torR, float* torL,
            float* thetaR, float* thetaL,
            float* omegaR, float* omegaL,

            float* NR, float* NL,
            float* LenR, float* LenL,
            float* dlenR, float* dlenL);
}

#endif //F407_RM_TMPLATE_HAL_LEG_H
