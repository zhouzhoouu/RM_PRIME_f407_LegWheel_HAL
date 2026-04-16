#include "main_cpp.h"
#include "TaskList.h"
#include "Debug.h"
#include "LQR.h"
#include "DBus.h"

#include "VMC.h"

using namespace VMC;
using namespace Device;

LQR::state tmp_data;
//DJiMotorGroup GroupGM6020(&hcan1, 0x201, 0x200);


[[noreturn]] void MotionControlTask(void const * argument){

    auto& hDBus = DBus::getInstance();

    while (true){


        LQR::Loop(hDBus.getState()->s[1],hDBus.getState()->s[0]);
        tmp_data = LQR::GetState();

        osDelay(1);
    }
}


//SupCap supCap(&hcan1);
[[noreturn]] void DebugTask(void const * argument){


    float pack[4];

    while (true){

//        vector2f angles = tmp_data;

//        pack[2] = angles.theta1 * 180 / 3.1415926;
//        pack[3] = angles.theta2 * 180 / 3.1415926;
//        pack[0] = GetN();
//        Debug::print_vofa(pack, 1);
//        Debug::print_vofa(tmp_data.data, 9);

        Debug::send_list();

        osDelay(50);
    }
}