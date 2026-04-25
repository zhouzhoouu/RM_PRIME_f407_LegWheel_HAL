#include "Wheel.h"
#include "DJiMotorGroup.h"
#include "arm_math.h"

using namespace Device;

namespace Wheel{

    constexpr float MAX_TOR = 1.6f;
    constexpr float GEAR_RATIO = 36.f;
    constexpr float tor_constant = (1.f/10000)*10.f*0.18f;

    DJiMotorGroup wheel_motor_group(&hcan2, 0x201, 0x200);

    static bool enable = false;
    static float RadR_tmp = 0.f;
    static float RadL_tmp = 0.f;
    static float RadR = 0.f;
    static float RadL = 0.f;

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

    void SetEnable(bool en){
        enable = en;
    }

    void SetTor(float tr, float tl){

        short current[] = {0, 0, 0, 0};
        if(enable)
        {
            current[0] = Tor2Cur(-tl);
            current[1] = Tor2Cur(tr);
        }
        wheel_motor_group.setMotorCurrent(current);

    }

    float GetOmegaR(){
        auto w2 = wheel_motor_group.getMotorState(1).speed;
        return (float)w2 * 2*PI*(1.f/GEAR_RATIO)/60.f;
    }
    float GetOmegaL(){
        auto w1 = -wheel_motor_group.getMotorState(0).speed;
        return (float)w1 * 2*PI*(1.f/GEAR_RATIO)/60.f;
    }
    float GetTorR(){
        auto c2 = wheel_motor_group.getMotorState(1).current;
        return (float)c2 * tor_constant;
    }
    float GetTorL(){
        auto c1 = -wheel_motor_group.getMotorState(0).current;
        return (float)c1 * tor_constant;
    }
    float GetRadR(){
        auto aR = (float)wheel_motor_group.getMotorState(1).angle * (2*PI)*(1.f/8191);
        RadR += AngMod_RAD(aR-RadR_tmp)*(1.f/GEAR_RATIO);
        RadR_tmp = aR;
        return RadR;
    }
    float GetRadL(){
        auto aL = -(float)wheel_motor_group.getMotorState(0).angle * (2*PI)*(1.f/8191);
        RadL += AngMod_RAD(aL-RadL_tmp)*(1.f/GEAR_RATIO);
        RadL_tmp = aL;
        return RadL;
    }
    void SetRadZero(){
        RadR_tmp = 0.f;
        RadL_tmp = 0.f;
        RadR = 0.f;
        RadL = 0.f;
    }

}