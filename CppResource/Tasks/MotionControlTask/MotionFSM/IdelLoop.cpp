#include "MotionFSM.h"
#include "Wheel.h"

using namespace MotionFSM;

MotorForce MotionFSM::IdelLoop(const RawInput& Input, FSMContext*){

    return {
            .LegM_R = 0.f,
            .LegM_L = 0.f,
            .LegN_R = 0.f,
            .LegN_L = 0.f,
            .WheelT_R = 0.f,
            .WheelT_L = 0.f
    };
}
