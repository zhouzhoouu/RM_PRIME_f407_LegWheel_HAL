#ifndef F407_RM_TMPLATE_HAL_MOTIONFSM_H
#define F407_RM_TMPLATE_HAL_MOTIONFSM_H
#include "boost/sml.hpp"

#define PI_FSM 3.1415926f
#define abs_fx(x) ((x)>0?(x):-(x))
inline float AngMod_RAD(float angle) {
    while (angle > PI_FSM) angle -= 2*PI_FSM;
    while (angle < -PI_FSM) angle += 2*PI_FSM;
    return angle;
}

namespace MotionFSM{

    static constexpr float T_SAMPLE = 0.001f;

    static constexpr float LEG_STAND_K_D_N = 32.f;
    static constexpr float LEG_STAND_K_P_N = 1000.f;
    static constexpr float LEG_STAND_K_P_tau = 30.f;
    static constexpr float LEG_STAND_K_D_tau = .3f;
    static constexpr float WHEEL_STAND_K_P = 1.f;
    static constexpr float WHEEL_STAND_K_D = .1f;

    static constexpr float STAND_THETA_BIAS = -0.2f;
    static constexpr float STAND_LEG_LEN_MIN = 0.16f;
    static constexpr float STAND_LEG_LEN_MAX = 0.23f;


    static constexpr float READ_STAND_LEG_LONG_LEN = 0.20f;
    static constexpr float READ_STAND_LEG_LEN = 0.12f;
    static constexpr float READ_STAND_LEG_THETA = -1.2f;
    static constexpr float RADY_STAND_THETA_BIAS = -(PI_FSM/2.f - STAND_THETA_BIAS - 0.05f);


    namespace fsm = boost::sml;

    //状态定义
    struct Init{};
    struct Failed{};
    struct ToReadyStand{};
    struct ReadyStand{};
    struct ToStand{};
    struct Stand{};

    //事件定义
    struct RawInput{
        float LegM_R, LegM_L;
        float LegN_R, LegN_L;

        float LegTheta_R, LegTheta_L;
        float LegOmega_R, LegOmega_L;
        float LegLen_R, LegLen_L;
        float LegVLen_R, LegVLen_L;

        float WheelT_R, WheelT_L;

        float WheelOmega_R, WheelOmega_L;
        float WheelRad_R, WheelRad_L;

        float INS_Yaw, INS_Pitch, INS_Roll, INS_ACCEL_Z, INS_Omega_Pitch;
    };
    struct WantToReadyStand{};
    struct WantToStand{};
    struct ErrorOccured{};

    //状态循环参数定义
    struct MotorForce{
        float LegM_R, LegM_L;
        float LegN_R, LegN_L;
        float WheelT_R, WheelT_L;
    };
    struct FSMContext;
    using StateHandler = MotorForce(*)(const RawInput&, FSMContext*);
    struct FSMContext{
        StateHandler current_handler;
        bool loop_init_flag = false;
    };
    template<StateHandler Handler>
    auto set_handler = [](FSMContext& ctx) {
        ctx.loop_init_flag = true;
        ctx.current_handler = Handler;
    };
    MotorForce IdelLoop(const RawInput&, FSMContext*);
    MotorForce ToReadyStandLoop(const RawInput&, FSMContext *);
    MotorForce ToStandLoop(const RawInput&, FSMContext*);
    MotorForce StandLoop(const RawInput&, FSMContext*);

    bool isReadyStand (const RawInput& event);
    bool isStand (const RawInput& event);
    bool isStanderror (const RawInput& event);

    struct motionTransition{
        auto operator()() const{
            using namespace boost::sml;

            auto Guard_isReadyStand = [](const RawInput& event) {
                return isReadyStand(event);
            };
            auto Guard_canStand = [](const RawInput& event) {
                return isStand(event);
            };
            auto Guard_isStanderror = [](const RawInput& event) {
                return isStanderror(event);
            };

            return make_transition_table(
                    *state<Init>            + event<RawInput>                       / set_handler<IdelLoop>             = state<Failed>,
                     state<Failed>          + event<WantToReadyStand>               / set_handler<ToReadyStandLoop>     = state<ToReadyStand>,
                     state<ToReadyStand>    + event<RawInput>[Guard_isReadyStand]   / set_handler<IdelLoop>             = state<ReadyStand>,
                     state<ReadyStand>      + event<WantToStand>                    / set_handler<ToStandLoop>          = state<ToStand>,
                     state<ToStand>         + event<RawInput>[Guard_canStand]       / set_handler<StandLoop>            = state<Stand>,
                     state<Stand>           + event<RawInput>[Guard_isStanderror] / set_handler<IdelLoop>               = state<Failed>,
                     state<_>               + event<ErrorOccured>                   / set_handler<IdelLoop>             = state<Failed>
            );
        }
    };

}


#endif
