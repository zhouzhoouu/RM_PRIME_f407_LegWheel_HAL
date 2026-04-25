#include "MotionFSM.h"
#include "DBus.h"
#include "Debug.h"
#include "arm_math.h"
#include "Wheel.h"
#include "PDpositionControl.h"

using namespace MotionFSM;
using namespace Component;
static auto& hDBus = Device::DBus::getInstance();

static float Leg_Len;
static float Target_Wheel_Rad_R,Target_Wheel_Rad_L;

static void Leg_length_set(const RawInput& Input, float *nr, float *nl, float leg_len){
    *nl += (leg_len - Input.LegLen_L) * LEG_STAND_K_P_N + (0.0f - Input.LegVLen_L) * LEG_STAND_K_D_N;
    *nr += (leg_len - Input.LegLen_R) * LEG_STAND_K_P_N + (0.0f - Input.LegVLen_R) * LEG_STAND_K_D_N;
}


static void Leg_Sync(const RawInput& Input, float* mr, float* ml, float *nr, float *nl){

    auto theta_err = AngMod_RAD(Input.LegTheta_L - Input.LegTheta_R);
    auto omega_err = Input.LegOmega_L - Input.LegOmega_R;

    auto righting_force_t = theta_err*LEG_STAND_K_P_tau + omega_err*LEG_STAND_K_D_tau;

    auto righting_force_n = (Input.LegLen_L - Input.LegLen_R)*LEG_STAND_K_P_N;

    *mr += righting_force_t;
//    *nr += righting_force_n;
    *ml += -righting_force_t;
//    *nl += -righting_force_n;
}

static void Wheel_Sync(const RawInput& Input, float* tr, float* tl){

    auto phi_err = Input.WheelRad_L - Target_Wheel_Rad_L - Input.WheelRad_R + Target_Wheel_Rad_R;
    auto omega_err = Input.WheelOmega_L - Input.WheelOmega_R;

    auto righting_force = phi_err*WHEEL_STAND_K_P + omega_err*WHEEL_STAND_K_D;

    *tr += righting_force;
    *tl += -righting_force;
}

static float Leg_Len_Limt(float leg_len){
    if(leg_len < STAND_LEG_LEN_MIN) return STAND_LEG_LEN_MIN;
    if(leg_len > STAND_LEG_LEN_MAX) return STAND_LEG_LEN_MAX;
    return leg_len;
}

static float Middle_Angle(float a, float b){

    float d = AngMod_RAD(b - a);
    // 特殊情况：两点正好相反（d = ±180）
    if (d == PI || d == -PI) {
        // 取垂直于 a 的方向（例如逆时针 90°）
        float bis = a + PI*0.5f;
        return (bis);
    }
    float bis = a + d*0.5f;             // 平分线
    return (bis);
}

//20cm到15cm
const float K_lqr_23[2][6] = {
        {0.25f, -9.96927883f, 0.1091f, 0.0832531f, -0.85836497f, 0.1089f},
        {0.f, 0.f, 5.5f, 0.f, 0.f, 0.40f}
};

const float K_lqr_16[2][6] = {
        {0.25f, -6.f, 0.10f, 0.08f, -0.6f, 0.1f},
        {0.f, 0.f, 5.5f, 0.f, 0.f, 0.40f}
};

static void LQR_control(const RawInput& Input, float* M_Leg, float* T_Wheel){

    float Leg_Theta_L_tran = AngMod_RAD(Input.LegTheta_L + PI/2.f);
    float Leg_Theta_R_tran = AngMod_RAD(Input.LegTheta_R + PI/2.f);

    float theta_rod = Middle_Angle(Leg_Theta_L_tran, Leg_Theta_R_tran);
    float dot_theta_rod = (Input.LegOmega_L + Input.LegOmega_R)*0.5f;

    float dot_phi = -(Input.WheelOmega_L + Input.WheelOmega_R)*0.5f;
    float phi = -(Input.WheelRad_L + Input.WheelRad_R - Target_Wheel_Rad_R - Target_Wheel_Rad_L)*0.5f;
    float theta = AngMod_RAD(theta_rod + Input.INS_Pitch - STAND_THETA_BIAS);
    float dot_theta = AngMod_RAD(dot_theta_rod + Input.INS_Omega_Pitch);
    float psi = -Input.INS_Pitch;
    float dot_psi = -Input.INS_Omega_Pitch;

    float fn = Input.LegN_L + Input.LegN_R;

//    Debug::write_list(phi, 0);
//    Debug::write_list(dot_phi, 1);
//    Debug::write_list(theta, 2);
//    Debug::write_list(dot_theta, 3);
//    Debug::write_list(psi, 4);
//    Debug::write_list(dot_psi, 5);
//    Debug::write_list(fn, 6);

//    Debug::write_list(Input.LegTheta_L, 7);
//    Debug::write_list(Input.LegTheta_R, 8);

//    fn = 50.f;

    //插值
    float K_lqr[2][6];
    float t = (Leg_Len - STAND_LEG_LEN_MIN) / (STAND_LEG_LEN_MAX - STAND_LEG_LEN_MIN);
    for (int i = 0; i < 6; ++i) {
        K_lqr[0][i] = K_lqr_16[0][i] + t * (K_lqr_23[0][i] - K_lqr_16[0][i]);
        K_lqr[1][i] = K_lqr_16[1][i] + t * (K_lqr_23[1][i] - K_lqr_16[1][i]);
    }
    
    *T_Wheel += phi * K_lqr[0][0];
    *T_Wheel += dot_phi * K_lqr[0][3];
    *T_Wheel += theta * K_lqr[0][1];
    *T_Wheel += dot_theta * K_lqr[0][4];
    *T_Wheel += psi * K_lqr[0][2];
    *T_Wheel += dot_psi * K_lqr[0][5];


    *M_Leg += phi * K_lqr[1][0];
    *M_Leg += dot_phi * K_lqr[1][3];
    *M_Leg += theta * K_lqr[1][1];
    *M_Leg += dot_theta * K_lqr[1][4];

    if(fn > 30.f){
        *M_Leg += psi * K_lqr[1][2];
        *M_Leg += dot_psi * K_lqr[1][5];
    } else{
        Wheel::SetRadZero();
        *T_Wheel = 0.f;
    }

}

MotorForce MotionFSM::StandLoop(const RawInput& Input, FSMContext* ctx){

    float omega_yaw = (float)hDBus.getState()->ch[2]*(1.f/660.f)*7.f;
    float v_forward = -(float)hDBus.getState()->ch[3]*(1.f/660.f)*10.f;
    float v_len = (float )(hDBus.getState()->ch[1]) * (0.05f/660.f);

    if(ctx->loop_init_flag){
        Leg_Len = STAND_LEG_LEN_MIN;
        Wheel::SetRadZero();
        Target_Wheel_Rad_R = 0.f;
        Target_Wheel_Rad_L = 0.f;
        ctx->loop_init_flag = false;
    }

    Leg_Len = Leg_Len_Limt(Leg_Len + v_len * T_SAMPLE);
    Target_Wheel_Rad_R += (v_forward + omega_yaw) * T_SAMPLE;
    Target_Wheel_Rad_L += (v_forward - omega_yaw) * T_SAMPLE;

//    Debug::write_list(Input.WheelRad_R, 0);
//    Debug::write_list(Target_Wheel_Rad_R, 1);
//    Debug::write_list(Input.WheelRad_L, 2);
//    Debug::write_list(Target_Wheel_Rad_L, 3);


    float mr = 0.f, ml = 0.f, nr = 0.f, nl = 0.f, wl = 0.f, wr = 0.f;

    Leg_Sync(Input, &mr, &ml, &nr, &nl);
    Leg_length_set(Input, &nr, &nl, Leg_Len);
    Wheel_Sync(Input, &wr, &wl);

    float LQR_M = 0.f, LQR_T = 0.f;
    LQR_control(Input, &LQR_M, &LQR_T);
    mr -= LQR_M;
    ml -= LQR_M;
    wr -= LQR_T;
    wr -= LQR_T;

    return {
            .LegM_R = mr,
            .LegM_L = ml,
            .LegN_R = nr,
            .LegN_L = nl,
            .WheelT_R = wr,
            .WheelT_L = wl
    };
}
