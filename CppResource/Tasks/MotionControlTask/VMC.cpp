#include "VMC.h"
#include "DJiMotorGroup.h"
#include "DM4310.h"
#include "arm_math.h"
#include "Debug.h"
#include "AHRS_middleware.h"

using namespace Device;

namespace VMC{

    constexpr float T_SAMPLE = 0.001f;
    constexpr short MAX_CUR = 16000;
    //constexpr float PI = 3.1415926f;
    constexpr float l1 = 0.090f;
    constexpr float l2 = 0.120f;
    constexpr float a_x = 0.00f;
    constexpr float a_y = -0.0f;

    constexpr float K_D_N = 30.f;
    constexpr float K_P_N = 1000.f;

    constexpr float K_D_tau = 1.f;
    constexpr float K_P_tau = 50.f;

    float AngMod_RAD(float angle){
        while (angle > PI) angle -= 2*PI;
        while (angle < -PI) angle += 2*PI;
        return angle;
    }
    float AngMod_DEG(float angle){
        while (angle > 180.f) angle -= 360.f;
        while (angle < -180.f) angle += 360.f;
        return angle;
    }

    short Current_Limit(float inp){
        if(inp > MAX_CUR) return MAX_CUR;
        else if(inp < -MAX_CUR) return -MAX_CUR;
        else return static_cast<short>(inp);
    }

    short Tor2Cur(float inp){
        if(inp > MAX_CUR) return MAX_CUR;
        else if(inp < -MAX_CUR) return -MAX_CUR;

        int ref_c = inp * (16384.f/(0.741*3));
        return static_cast<short>(ref_c);
    }

    float Cur2Tor(short inp){
        return inp * (0.741f*3.f)*(1.f/16384.f);
    }


    //ID为1的是左电机，ID为2的是右电机
    DJiMotorGroup GroupGM6020(&hcan1, 0x205, 0x1FE);
    DM4310 MotorJ2R(&hcan1, 2, PI);
    DM4310 MotorJ2L(&hcan1, 1, PI);

    vector2f angle_offset_R = {{60.f,-120.f}};
    vector2f angle_offset_L = {{92.5f,46.55f}};

    ConnectedRod LegR(l1, l2, {{a_x,a_y}});
    ConnectedRod LegL(l1, l2, {{a_x,a_y}});

    float RodTheta = 0.f;
    float RodOmega = 0.f;
    float target_M = 0.f;

    vector2f GetAngle(DM4310& dmmotor, int gm6020id, vector2f offset = {{0.f,0.f}}){
        vector2f angles{};

        float tmp1 = (
                GroupGM6020.getMotorState(gm6020id).angle*(1.f/4096.f)
                + (offset.theta1*(1.f/180.f))
                )*PI;
        float tmp2 = dmmotor.getMotorState().pos + offset.theta2*(PI/180.f);

        angles.theta1 = AngMod_RAD(tmp1);
        angles.theta2 = AngMod_RAD(tmp2);

        return angles;

    }

    vector2f GetOmega(DM4310& dmmotor, int gm6020id){
        vector2f omega{};
        omega.theta1 = GroupGM6020.getMotorState(gm6020id).speed * 2*PI * (1.f/60.f);
        omega.theta2 = dmmotor.getMotorState().vel;

        return omega;

    }

    vector2f GetTor(DM4310& dmmotor, int gm6020id){
        vector2f tor;
        tor.theta1 = Cur2Tor(GroupGM6020.getMotorState(gm6020id).current);
        tor.theta2 = dmmotor.getMotorState().tor;
        return tor;
    }

    void Leg_length_set(ConnectedRod& leg, vector2f *added_tor, float target_length = 0.23f){
        float leglen = leg.GetEndEffectorPosition_Polar().x;
        float v_leg = leg.GetEndEffectorVelocity_Polar().x;

        float tt = (target_length - leglen) * K_P_N + (0.0f - v_leg) * K_D_N;

        *added_tor += leg.InverseKinematicsForce_inPolar({{tt,0.f}});

    }

    void Leg_Sync(vector2f* tR, vector2f* tL){

        auto wR = LegR.GetPolarOmega();
        auto wL = LegL.GetPolarOmega();

        auto thetaRf = LegR.GetPolarTheta();
        auto thetaLf = LegL.GetPolarTheta();

        auto theta_err = AngMod_RAD(thetaLf - thetaRf);
        auto omega_err = wL - wR;

        RodTheta = (thetaLf + thetaRf)*0.5f + PI/2.f;
        RodOmega = (wL + wR)*0.5f;

        auto righting_force_t = theta_err*K_P_tau + omega_err*K_D_tau;

        auto righting_force_n = (LegL.GetPolarR() - LegR.GetPolarR())*K_P_N;

        auto tmp_torR = LegR.InverseKinematicsForce_inPolar({{righting_force_n, righting_force_t}});
        auto tmp_torL = LegL.InverseKinematicsForce_inPolar({{-righting_force_n, -righting_force_t}});

        *tR += tmp_torR;
        *tL += tmp_torL;
    }

    vector2f VMCloop(bool enable, float leg_len){

        auto anglesL = -GetAngle(MotorJ2L, 0, angle_offset_L);
        auto anglesR = GetAngle(MotorJ2R, 1, angle_offset_R);

        auto omegaL = -GetOmega(MotorJ2L, 0);
        auto omegaR = GetOmega(MotorJ2R, 1);

        auto torL_m = -GetTor(MotorJ2L, 0);
        auto torR_m = GetTor(MotorJ2R, 1);

        LegL.ForwardKinematicsUpdate({anglesL, omegaL, torL_m});
        LegR.ForwardKinematicsUpdate({anglesR, omegaR, torR_m});

        vector2f torR = {{0.0f,0.f}};
        vector2f torL = {{0.0f,0.f}};

        Leg_length_set(LegR, &torR, leg_len);
        Leg_length_set(LegL, &torL, leg_len);

        Leg_Sync(&torR, &torL);

        float lr = LegR.GetEndEffectorPosition_Polar().x;
        float ll = LegL.GetEndEffectorPosition_Polar().x;
        torR += LegR.InverseKinematicsForce_inPolar({{0.f,target_M/lr}});
        torL += LegL.InverseKinematicsForce_inPolar({{0.f,target_M/ll}});

        short curcmd[] = {0, 0, 0, 0};
        if(enable){
            curcmd[0] = Tor2Cur(-torL.theta1);
            curcmd[1] = Tor2Cur(torR.theta1);
            MotorJ2R.setMITcmd(0,0,0,0,torR.theta2);
            MotorJ2L.setMITcmd(0,0,0,0,-torL.theta2);
        } else{

            MotorJ2R.setMITcmd(0,0,0,0,0);
            MotorJ2L.setMITcmd(0,0,0,0,0);
        }
        GroupGM6020.setMotorCurrent(curcmd);

        Debug::write_list(anglesL.theta1, 0);
        Debug::write_list(anglesR.theta1, 1);

        return {{RodTheta, RodOmega}};

    }

    float GetVMC_theta(){
        return (RodTheta);
    }

    float GetVMC_omega(){
        return RodOmega;
    }

    float GetL(){
        return (LegR.GetEndEffectorPosition_Polar().x + LegL.GetEndEffectorPosition_Polar().x)*0.5f;
    }

    float GetM(){
        return (LegL.GetEndEffectorForce_Polar().y + LegR.GetEndEffectorForce_Polar().y)*0.5f;
    }
    float GetN(){
        return (LegL.GetEndEffectorForce_Polar().x + LegR.GetEndEffectorForce_Polar().x);
    }

    void SetM(float m){
        target_M = m;
    }



}