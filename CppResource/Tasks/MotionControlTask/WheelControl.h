#ifndef F407_RM_TMPLATE_HAL_WHEELCONTROL_H
#define F407_RM_TMPLATE_HAL_WHEELCONTROL_H


namespace WheelControl{

    void WheelControlLoop(bool enable);
    void SetTor(float comTor, float diffTor);

    void AddComRad(float inc);

    void SetRadZero();
    float GetComWheelOmega();
    float GetDiffWheelOmega();
    float GetComTor();
    float GetComRad();
    float GetDiffRad();

}


#endif //F407_RM_TMPLATE_HAL_WHEELCONTROL_H
