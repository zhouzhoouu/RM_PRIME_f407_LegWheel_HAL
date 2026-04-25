#include "MotionFSM.h"
#include "PDpositionControl.h"
#include "Debug.h"

#define IS_BODy_READY (abs_fx(Input.INS_Pitch + 0.03f) < 0.08f && Input.INS_ACCEL_Z > 8.f)

using namespace MotionFSM;
using namespace Component;
static PDpositionControl legLen_L_control(2500.f, 18.f, 0.02f, 0.08f, T_SAMPLE);
static PDpositionControl legLen_R_control(2500.f, 18.f, 0.02f, 0.08f, T_SAMPLE);
static PDpositionControl legTheta_L_control(35.f, .8f, 0.05f, 0.5f, T_SAMPLE);
static PDpositionControl legTheta_R_control(35.f, .8f, 0.05f, 0.5f, T_SAMPLE);

static enum {
    TO_LONG_LEG_STATE = 0,
    TO_BODY_UP_STATE = 1,
    TO_SHORT_LEG_STATE = 2,
    TO_THETA_STATE = 3,
} to_ready_stand_loop_state;

static float theta_r, theta_l;

MotorForce MotionFSM::ToReadyStandLoop(const RawInput& Input, FSMContext *ctx) {

    if(ctx->loop_init_flag){
        if(IS_BODy_READY)
            to_ready_stand_loop_state = TO_SHORT_LEG_STATE;
        else
            to_ready_stand_loop_state = TO_LONG_LEG_STATE;
        ctx->loop_init_flag = false;
    }

    bool fn_en = false, ft_en = false;
    float target_len = READ_STAND_LEG_LEN;
    float target_theta_r = READ_STAND_LEG_THETA,  target_theta_l = READ_STAND_LEG_THETA;

    if(to_ready_stand_loop_state == TO_LONG_LEG_STATE)
    {
        fn_en = true;
        target_len = READ_STAND_LEG_LONG_LEN;
        if(abs(Input.LegLen_L - target_len) < 0.01f && abs(Input.LegLen_R - target_len) < 0.01f){
            to_ready_stand_loop_state = TO_BODY_UP_STATE;
            theta_r = Input.LegTheta_R;
            theta_l = Input.LegTheta_L;
        }
    } else if(to_ready_stand_loop_state == TO_BODY_UP_STATE){

        if(IS_BODy_READY){
            to_ready_stand_loop_state = TO_SHORT_LEG_STATE;
        } else{
            theta_r = AngMod_RAD(theta_r + 1.0f*T_SAMPLE);
            theta_l = AngMod_RAD(theta_l + 1.0f*T_SAMPLE);
        }

        ft_en = true;
        fn_en = true;
        target_len = READ_STAND_LEG_LONG_LEN;
        target_theta_r = theta_r;
        target_theta_l = theta_l;
    } else if(to_ready_stand_loop_state == TO_SHORT_LEG_STATE){
        fn_en = true;
        target_len = READ_STAND_LEG_LEN;
        if(abs(Input.LegLen_L - target_len) < 0.008f && abs(Input.LegLen_R - target_len) < 0.008f){
            to_ready_stand_loop_state = TO_THETA_STATE;
        }
    } else if(to_ready_stand_loop_state == TO_THETA_STATE){
        ft_en = true;
        fn_en = true;
        target_len = READ_STAND_LEG_LEN;
        target_theta_r = READ_STAND_LEG_THETA;
        target_theta_l = READ_STAND_LEG_THETA;
    }




    float N_L = 0.f;
    float N_R = 0.f;
    if(fn_en){
        N_L = legLen_L_control(target_len, Input.LegLen_L, Input.LegVLen_L);
        N_R = legLen_R_control(target_len, Input.LegLen_R, Input.LegVLen_R);
    }

    float theta_err_R = AngMod_RAD(target_theta_r - Input.LegTheta_R);
    float theta_err_L = AngMod_RAD(target_theta_l - Input.LegTheta_L);
    float ml = 0;
    float mr = 0;
    if(ft_en){
        ml = legTheta_L_control(0, -theta_err_L, Input.LegOmega_L);
        mr = legTheta_R_control(0, -theta_err_R, Input.LegOmega_R);
    }

//    Debug::write_list(theta_err_R, 0);
//    Debug::write_list(theta_err_L, 1);
    return {
            .LegM_R = mr,
            .LegM_L = ml,
            .LegN_R = N_R,
            .LegN_L = N_L,
            .WheelT_R = 0.f,
            .WheelT_L = 0.f
    };

}
