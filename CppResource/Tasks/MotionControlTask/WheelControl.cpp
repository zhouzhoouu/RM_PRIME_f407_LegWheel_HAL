#include "WheelControl.h"
#include "DJiMotorGroup.h"
#include "arm_math.h"
using namespace Device;

namespace WheelControl{

    constexpr float MAX_TOR = 1.6f;
    constexpr float GEAR_RATIO = 36.f;
    constexpr float tor_constant = (1.f/10000)*10.f*0.18f;

    DJiMotorGroup wheel_motor_group(&hcan2, 0x201, 0x200);

    float torCom = 0.f;
    float torDiff = 0.f;

    float RadR_tmp = 0.f;
    float RadL_tmp = 0.f;
    float RadR = 0.f;
    float RadL = 0.f;


    float AngMod_RAD(float angle){
        while (angle > PI) angle -= 2*PI;
        while (angle < -PI) angle += 2*PI;
        return angle;
    }


    short Tor2Cur(float tor){
        if(tor > MAX_TOR) return (short)(MAX_TOR * (1/tor_constant));
        else if(tor < -MAX_TOR) return -(short)(MAX_TOR * (1/tor_constant));
        else return (short)(tor * (1/tor_constant));
    }

    void SetTor(float comTor, float diffTor){
        torCom = -comTor;
        torDiff = diffTor;
    }

    void WheelControlLoop(bool enable){

        short tmpcur[] = {0, 0, 0, 0};
        float dummy_diff = -((GetDiffWheelOmega()*0.3f)+(GetDiffRad()*0.f));

        if(enable)
        {
            tmpcur[0] = Tor2Cur(dummy_diff+torDiff-torCom);
            tmpcur[1] = Tor2Cur(dummy_diff+torDiff+torCom);
        }
        wheel_motor_group.setMotorCurrent(tmpcur);
    }


    void AddComRad(float inc){
        RadR += inc;
        RadL -= inc;
    }

    float GetComWheelOmega(){
        auto w1 = wheel_motor_group.getMotorState(0).speed;
        auto w2 = wheel_motor_group.getMotorState(1).speed;
        return (w2 - w1)*0.5f * 2*PI*(1.f/GEAR_RATIO)/60.f;
    }

    float GetComTor(){
        auto c1 = wheel_motor_group.getMotorState(0).current;
        auto c2 = wheel_motor_group.getMotorState(1).current;
        return (c2 - c1)*0.5f * tor_constant;
    }

    float GetComRad(){
        auto aL = wheel_motor_group.getMotorState(0).angle * (2*PI)*(1.f/8191);
        auto aR = wheel_motor_group.getMotorState(1).angle * (2*PI)*(1.f/8191);

        RadR += AngMod_RAD(aR-RadR_tmp)*(1.f/GEAR_RATIO);
        RadL += AngMod_RAD(aL-RadL_tmp)*(1.f/GEAR_RATIO);

        RadR_tmp = aR;
        RadL_tmp = aL;

        return (RadR - RadL)*0.5f;
//        return RadL * 180 / PI;
    }

    float GetDiffRad(){
        GetComRad();
        return (RadR + RadL)*0.5f;
    }

    float GetDiffWheelOmega(){
        auto w1 = wheel_motor_group.getMotorState(0).speed;
        auto w2 = wheel_motor_group.getMotorState(1).speed;
        return (w2 + w1)*0.5f * 2*PI*(1.f/GEAR_RATIO)/60.f;
    }

    void SetRadZero(){
        RadR_tmp = 0.f;
        RadL_tmp = 0.f;
        RadR = 0.f;
        RadL = 0.f;
    }

}