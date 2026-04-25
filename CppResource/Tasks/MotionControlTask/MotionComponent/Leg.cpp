#include "Leg.h"
#include "DJiMotorGroup.h"
#include "DM4310.h"
#include "ConnectedRod.h"
#include "arm_math.h"

namespace Leg{

    using namespace Device;
    using namespace Component;
    using vector2f = Component::ConnectedRod::vector2f;

    constexpr short MAX_CUR = 16000;
    constexpr float l1 = 0.090f;
    constexpr float l2 = 0.120f;
    constexpr float a_x = 0.00f;
    constexpr float a_y = -0.0f;

    DJiMotorGroup GroupGM6020(&hcan1, 0x205, 0x1FE);
    DM4310 MotorJ2R(&hcan1, 2, PI);
    DM4310 MotorJ2L(&hcan1, 1, PI);

    vector2f angle_offset_R = {{60.f,-120.f}};
    vector2f angle_offset_L = {{92.5f,46.55f}};

    ConnectedRod LegR(l1, l2, {{a_x,a_y}});
    ConnectedRod LegL(l1, l2, {{a_x,a_y}});

    static bool enable = false;

    static float AngMod_RAD(float angle){
        while (angle > PI) angle -= 2*PI;
        while (angle < -PI) angle += 2*PI;
        return angle;
    }
    static float AngMod_DEG(float angle){
        while (angle > 180.f) angle -= 360.f;
        while (angle < -180.f) angle += 360.f;
        return angle;
    }
    static short Current_Limit(float inp){
        if(inp > MAX_CUR) return MAX_CUR;
        else if(inp < -MAX_CUR) return -MAX_CUR;
        else return static_cast<short>(inp);
    }
    static short Tor2Cur(float inp){
        if(inp > MAX_CUR) return MAX_CUR;
        else if(inp < -MAX_CUR) return -MAX_CUR;

        auto ref_c = (short)(inp * (16384.f/(0.741f*3)));
        return ref_c;
    }
    static float Cur2Tor(short inp){
        return (float)inp * (0.741f*3.f)*(1.f/16384.f);
    }

    static vector2f GetAngle(DM4310& dmmotor, int gm6020id, vector2f offset = {{0.f,0.f}}){
        vector2f angles{};

        float tmp1 = (
                        (float)GroupGM6020.getMotorState(gm6020id).angle*(1.f/4096.f)
                        + (offset.theta1*(1.f/180.f))
                     )*PI;
        float tmp2 = dmmotor.getMotorState().pos + offset.theta2*(PI/180.f);

        angles.theta1 = AngMod_RAD(tmp1);
        angles.theta2 = AngMod_RAD(tmp2);

        return angles;

    }
    static vector2f GetOmega(DM4310& dmmotor, int gm6020id){
        vector2f omega{};
        omega.theta1 = (float)GroupGM6020.getMotorState(gm6020id).speed * 2*PI * (1.f/60.f);
        omega.theta2 = dmmotor.getMotorState().vel;

        return omega;

    }
    static vector2f GetTor(DM4310& dmmotor, int gm6020id){
        vector2f tor;
        tor.theta1 = Cur2Tor(GroupGM6020.getMotorState(gm6020id).current);
        tor.theta2 = dmmotor.getMotorState().tor;
        return tor;
    }


    void SetEnable(bool en){
        enable = en;
    }

    void SetForce(float torR, float torL, float NR, float NL){

        float lr = LegR.GetEndEffectorPosition_Polar().x;
        float ll = LegL.GetEndEffectorPosition_Polar().x;
        auto torR_m = LegR.InverseKinematicsForce_inPolar({{NR,torR/lr}});
        auto torL_m = LegL.InverseKinematicsForce_inPolar({{NL,torL/ll}});

        short current[] = {0, 0, 0, 0};
        if(enable){
            current[0] = Tor2Cur(-torL_m.theta1);
            current[1] = Tor2Cur(torR_m.theta1);
            MotorJ2R.setMITcmd(0,0,0,0,torR_m.theta2);
            MotorJ2L.setMITcmd(0,0,0,0,-torL_m.theta2);
        } else{

            MotorJ2R.setMITcmd(0,0,0,0,0);
            MotorJ2L.setMITcmd(0,0,0,0,0);
        }
        GroupGM6020.setMotorCurrent(current);
    }

    void UpdateState(
            float* torR, float* torL,
            float* thetaR, float* thetaL,
            float* omegaR, float* omegaL,

            float* NR, float* NL,
            float* LenR, float* LenL,
            float* dlenR, float* dlenL){

        auto anglesL = -GetAngle(MotorJ2L, 0, angle_offset_L);
        auto anglesR = GetAngle(MotorJ2R, 1, angle_offset_R);

        auto wL = -GetOmega(MotorJ2L, 0);
        auto wR = GetOmega(MotorJ2R, 1);

        auto torL_m = -GetTor(MotorJ2L, 0);
        auto torR_m = GetTor(MotorJ2R, 1);

        LegL.ForwardKinematicsUpdate({anglesL, wL, torL_m});
        LegR.ForwardKinematicsUpdate({anglesR, wR, torR_m});

        *torL = LegL.GetEndEffectorForce_Polar().y;
        *torR = LegR.GetEndEffectorForce_Polar().y;
        *thetaL = LegL.GetPolarTheta();
        *thetaR = LegR.GetPolarTheta();
        *omegaL = LegL.GetPolarOmega();
        *omegaR = LegR.GetPolarOmega();

        *NL = LegL.GetEndEffectorForce_Polar().x;
        *NR = LegR.GetEndEffectorForce_Polar().x;
        *LenL = LegL.GetEndEffectorPosition_Polar().x;
        *LenR = LegR.GetEndEffectorPosition_Polar().x;
        *dlenL = LegL.GetEndEffectorVelocity_Polar().x;
        *dlenR = LegR.GetEndEffectorVelocity_Polar().x;

    }
}