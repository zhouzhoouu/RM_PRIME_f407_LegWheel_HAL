#include "LQR.h"
#include "INS_Device.h"
#include "VMC.h"
#include "DBus.h"
#include "WheelControl.h"
#include "arm_math.h"

using namespace VMC;
using namespace WheelControl;
using namespace Device;
namespace LQR{

    constexpr float N_Leave = 30.f;

    float AngMod_RAD(float angle){
        while (angle > PI) angle -= 2*PI;
        while (angle < -PI) angle += 2*PI;
        return angle;
    }

    auto& hINS = INS_Device::getInstance();
    auto& hDus = DBus::getInstance();
    state CurretState {};

    state GetState(){
        return CurretState;
    }

    void flash_state(){

        float theta_rod = GetVMC_theta();
        float dtheta_rod = GetVMC_omega();

        CurretState.theta = AngMod_RAD(theta_rod + hINS.getAngle().pitch + 0.2f);
        CurretState.dtheta = AngMod_RAD(dtheta_rod + hINS.getOmiga().pitch);
        CurretState.psi = -hINS.getAngle().pitch;
        CurretState.dpsi = -hINS.getOmiga().pitch;

        CurretState.dphi = -GetComWheelOmega();
        CurretState.phi = -GetComRad();

        CurretState.M_body = GetM();
        CurretState.M_wheel = GetComTor();

        CurretState.t = HAL_GetTick();
    }

//    float K_lqr[2][6] = {
//            {-.3f, 10.45f, -0.1291f, -.07f, 0.8916f, -0.1089f},
//            {0, 0, 4.73625156f, 0, 0, .20162591f}
//    };



    float K_lqr[2][6] = {
            {-0.25f, 9.96927883f, -0.1091f, -0.0832531f, 0.85836497f, -0.1089f},
            {0.f, 0, 5.55888144f, 0., 0, 0.40840911f}
    };

    float lg_len = 0.20f;

    void Loop(uint8_t s1, uint8_t s2){

        float tor_diff = 0.f;

        if(GetN() < N_Leave){
            SetRadZero();
        } else{
            AddComRad(hDus.getState()->ch[3] * 0.05f * 0.001f);
            tor_diff = hDus.getState()->ch[2] * 0.007f;
        }


        flash_state();

        float tor_wheel = 0;
        tor_wheel += CurretState.phi * K_lqr[0][0];-.3f;
        tor_wheel += CurretState.dphi * K_lqr[0][3];-.07f;
        tor_wheel += CurretState.theta * K_lqr[0][1];10.45f;
        tor_wheel += CurretState.dtheta * K_lqr[0][4];0.8916f;
        tor_wheel += CurretState.psi * K_lqr[0][2];-0.1291f;
        tor_wheel += CurretState.dpsi * K_lqr[0][5];-0.1089f;

        lg_len += (hDus.getState()->ch[4])*0.001f * (0.05f/660.f);
        if(lg_len < 0.15f) lg_len = 0.15f;
        if(lg_len > 0.24f) lg_len = 0.24f;

        if(GetN() < N_Leave){
            tor_wheel = 0.f;
        }


        float tor_rod = 0.f;
        tor_rod += CurretState.phi * K_lqr[1][0];0.f;
        tor_rod += CurretState.dphi * K_lqr[1][3];0.f;
        tor_rod += CurretState.theta * K_lqr[1][1];0;
        tor_rod += CurretState.dtheta * K_lqr[1][4];0;

        if(GetN() > N_Leave){

            tor_rod += CurretState.psi * K_lqr[1][2];5.f;
            tor_rod += CurretState.dpsi * K_lqr[1][5];.2f;
        }

        if(s1 == 3 && s2 ==3){
            SetM(-tor_rod);
            SetTor(-tor_wheel, tor_diff);
        } else{
            SetM(0);
            SetTor(0, 0);
        }
//        SetM(hDus.getState()->ch[0]*0.005f);
//        SetTor((hDus.getState()->ch[1])*0.005f, 0);


        VMCloop(s1 == 3, lg_len);
        WheelControlLoop(s2 == 3);
    }

}
