#include "main_cpp.h"
#include "TaskList.h"
#include "Debug.h"
#include "DBus.h"
#include "Leg.h"
#include "Wheel.h"
#include "INS_Device.h"
#include "MotionFSM/MotionFSM.h"


[[noreturn]] void MotionControlTask(void const * argument){

    using namespace Device;
    using namespace MotionFSM;

    auto& hIns = INS_Device::getInstance();
    auto& hDBus = Device::DBus::getInstance();

    bool istriggered = false;
    RawInput raw_input{};
    FSMContext ctx{.current_handler = IdelLoop};
    fsm::sm<motionTransition> sm{ctx};

    while (true){

        bool en = hDBus.getState()->s[0] == 3;
        auto whe = hDBus.getState()->ch[4];

        if(!en) sm.process_event(ErrorOccured{});
        Wheel::SetEnable(en);
        Leg::SetEnable(en);

        if(whe > 600){
            if(!istriggered){
                if(sm.is(fsm::state<Failed>))
                    sm.process_event(WantToReadyStand{});
                else if(sm.is(fsm::state<ReadyStand>))
                    sm.process_event(WantToStand{});

                istriggered = true;
            }
        } else if(whe < 400){
            istriggered = false;
        }

        Leg::UpdateState(
                &raw_input.LegM_R, &raw_input.LegM_L,
                &raw_input.LegTheta_R, &raw_input.LegTheta_L,
                &raw_input.LegOmega_R, &raw_input.LegOmega_L,
                &raw_input.LegN_R, &raw_input.LegN_L,
                &raw_input.LegLen_R, &raw_input.LegLen_L,
                &raw_input.LegVLen_R, &raw_input.LegVLen_L
        );
        raw_input.WheelOmega_L = Wheel::GetOmegaL();
        raw_input.WheelOmega_R = Wheel::GetOmegaR();
        raw_input.WheelT_L = Wheel::GetTorL();
        raw_input.WheelT_R = Wheel::GetTorR();
        raw_input.WheelRad_L = Wheel::GetRadL();
        raw_input.WheelRad_R = Wheel::GetRadR();

        raw_input.INS_Pitch = hIns.getAngle().pitch;
        raw_input.INS_Roll = hIns.getAngle().roll;
        raw_input.INS_Yaw = hIns.getAngle().yaw;
        raw_input.INS_ACCEL_Z = hIns.getAccel().z;
        raw_input.INS_Omega_Pitch = hIns.getOmiga().pitch;

        sm.process_event(raw_input);

        auto output = ctx.current_handler(raw_input, &ctx);

        Wheel::SetTor(output.WheelT_R, output.WheelT_L);

        Leg::SetForce(output.LegM_R, output.LegM_L, output.LegN_R, output.LegN_L);



//        Debug::write_list(sm.is(fsm::state<Init>), 2);
//        Debug::write_list(sm.is(fsm::state<Failed>), 3);
//        Debug::write_list(sm.is(fsm::state<ToReadyStand>), 4);
//        Debug::write_list(sm.is(fsm::state<ReadyStand>), 5);
//        Debug::write_list(sm.is(fsm::state<ToStand>), 6);
//        Debug::write_list(sm.is(fsm::state<Stand>), 0);

        osDelay(1);
    }
}

[[noreturn]] void DebugTask(void const * argument){

    while (true){

        Debug::send_list();
        osDelay(50);
    }
}