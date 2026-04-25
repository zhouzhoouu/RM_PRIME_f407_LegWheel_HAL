#include "MotionFSM.h"

bool MotionFSM::isReadyStand(const MotionFSM::RawInput &event) {

    static int cnt = 0;
    //机体姿态是否正确
    if(abs_fx(event.INS_Pitch - (-0.03f)) < 0.08f && abs_fx(event.INS_Roll) < 0.08f){
        //腿部姿态是否正确
        if(abs_fx(event.LegLen_L - READ_STAND_LEG_LEN) < 0.008f && abs_fx(event.LegLen_R - READ_STAND_LEG_LEN) < 0.008f){
            //判断腿角度是否正确
            if(abs_fx(event.LegTheta_L - READ_STAND_LEG_THETA) < 0.05f && abs_fx(event.LegTheta_L - READ_STAND_LEG_THETA) < 0.05f){
                cnt++;
                if(cnt > 500) return true;
                else return false;
            }
        }
    }
    cnt = 0;
    return false;
}

bool MotionFSM::isStand(const MotionFSM::RawInput &event) {
    if(abs_fx(RADY_STAND_THETA_BIAS - event.INS_Pitch - event.LegTheta_R) < 0.06f){
        if(abs_fx(RADY_STAND_THETA_BIAS - event.INS_Pitch - event.LegTheta_L) < 0.06f)
            return true;
    }
    return false;
}

bool MotionFSM::isStanderror (const RawInput& event){

    if(abs_fx(RADY_STAND_THETA_BIAS - event.INS_Pitch - event.LegTheta_R) > 0.3f ||
            abs_fx(RADY_STAND_THETA_BIAS - event.INS_Pitch - event.LegTheta_L) > 0.3f){

            return true;
    }
//    if(abs_fx(event.WheelOmega_L) > 5.f || abs_fx(event.WheelOmega_R) > 5.f)
//        return true;

    return false;
}
