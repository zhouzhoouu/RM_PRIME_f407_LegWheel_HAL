#ifndef F407_RM_TMPLATE_HAL_LQR_H
#define F407_RM_TMPLATE_HAL_LQR_H
#include "main_cpp.h"

namespace LQR{

    union state{
        struct {
            float phi;     //轮毂转角
            float dphi;    //轮毂转角速度
            float theta;   //摆杆倾角
            float dtheta;  //摆杆角速度
            float psi;     //机体倾角
            float dpsi;    //机体角速度
            float M_body;  //机体力矩
            float M_wheel; //轮毂力矩
            float t;       //时间戳
        };
        float data[9];
    };

    state GetState();

    void Loop(uint8_t s1, uint8_t s2);

}


#endif
