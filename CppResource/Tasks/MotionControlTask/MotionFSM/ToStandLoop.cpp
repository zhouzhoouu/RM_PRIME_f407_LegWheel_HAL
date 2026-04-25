#include "MotionFSM.h"
#include "Debug.h"
#include "PDpositionControl.h"

using namespace MotionFSM;
using namespace Component;

static PDpositionControl legLen_L_control(3000.f, 20.f, 0.01f, 0.08f, T_SAMPLE);
static PDpositionControl legLen_R_control(3000.f, 20.f, 0.01f, 0.08f, T_SAMPLE);
static PDpositionControl legTheta_L_control(28.f, .6f, 0.08f, 0.5f, T_SAMPLE);
static PDpositionControl legTheta_R_control(28.f, .6f, 0.08f, 0.5f, T_SAMPLE);

MotorForce MotionFSM::ToStandLoop(const RawInput& Input, FSMContext* ctx){

    if(ctx->loop_init_flag){
        ctx->loop_init_flag = false;
    }
    float target_len = READ_STAND_LEG_LEN;
    float target_theta = RADY_STAND_THETA_BIAS - Input.INS_Pitch;


    float N_L = 0.f;
    float N_R = 0.f;
    float ml = 0;
    float mr = 0;

    float theta_err_R = AngMod_RAD(target_theta - Input.LegTheta_R);
    float theta_err_L = AngMod_RAD(target_theta - Input.LegTheta_L);

    N_L = legLen_L_control(target_len, Input.LegLen_L, Input.LegVLen_L);
    N_R = legLen_R_control(target_len, Input.LegLen_R, Input.LegVLen_R);
    ml = legTheta_L_control(0, -theta_err_L, Input.LegOmega_L);
    mr = legTheta_R_control(0, -theta_err_R, Input.LegOmega_R);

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
