#ifndef F407_RM_TMPLATE_HAL_PDPOSITIONCONTROL_H
#define F407_RM_TMPLATE_HAL_PDPOSITIONCONTROL_H

namespace Component{

    class PDpositionControl {

    public:
        PDpositionControl(float kp, float kd, float max_err_pos, float ref_vel, float ts = 0.001f);
        float operator()(float target_pos, float current_pos, float current_vel);

    private:
        float kp;
        float kd;
        float max_err_pos;
        float ts;
        float ref_vel;

        float real_target_pos;

    };
}


#endif //F407_RM_TMPLATE_HAL_PDPOSITIONCONTROL_H
