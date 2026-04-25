#ifndef F407_RM_TMPLATE_HAL_WHEEL_H
#define F407_RM_TMPLATE_HAL_WHEEL_H

namespace Wheel{

    void SetTor(float torR, float torL);
    void SetRadZero();
    void SetEnable(bool en);

    float GetOmegaR();
    float GetOmegaL();
    float GetTorR();
    float GetTorL();
    float GetRadR();
    float GetRadL();

}

#endif
