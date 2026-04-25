#include "PDpositionControl.h"

using namespace Component;

#define abs_float(x) ((x)>0?(x):-(x))

PDpositionControl::PDpositionControl(float kp, float kd, float max_err_pos, float ref_vel, float ts) :
kp(kp), kd(kd), max_err_pos(max_err_pos), ts(ts), ref_vel(ref_vel) {

}

float PDpositionControl::operator()(float target_pos, float current_pos, float current_vel){

    float err_pos = target_pos - current_pos;
    float real_err_pos = real_target_pos - current_pos;

//    float dv = ref_vel - current_vel;
//    float k = ts*100.0f/abs_float(dv);
//    if(k < 1.f)
//        dv *= k;
//    float real_ref_vel = current_vel + dv;

    float real_ref_vel = ref_vel;

    if(abs_float(err_pos) < abs_float(real_err_pos)){
        real_target_pos = target_pos;
    } else{
        if(abs_float(real_err_pos) < max_err_pos)
        {
            int dir = err_pos > 0 ? 1 : -1;
            real_target_pos += (float)dir*ts*real_ref_vel;
        } else{
            int dir = real_err_pos > 0 ? 1 : -1;
            real_target_pos = current_pos + (float)dir*max_err_pos;
        }

    }

    return kp*(real_target_pos - current_pos) - kd*current_vel;
}