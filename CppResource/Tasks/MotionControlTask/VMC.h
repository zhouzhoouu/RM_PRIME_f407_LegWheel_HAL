#ifndef F407_RM_TMPLATE_HAL_VMC_H
#define F407_RM_TMPLATE_HAL_VMC_H

#include "ConnectedRod.h"
using namespace Component;

using vector2f = Component::ConnectedRod::vector2f;

namespace VMC{


    vector2f VMCloop(bool enable,  float leg_len);
    vector2f GetAngle();
    vector2f GetOmega();

    float GetVMC_theta();
    float GetVMC_omega();
    float GetL();
    float GetN();
    float GetM();

    void SetM(float m);
}

#endif //F407_RM_TMPLATE_HAL_VMC_H
