#include "ConnectedRod.h"

#include "arm_math.h"
#include "AHRS_middleware.h"

namespace Component{

    ConnectedRod::ConnectedRod(float l1_,float l2_,vector2f PolarOrigin_)
            : l1(l1_), l2(l2_), PolarOrigin(PolarOrigin_),
              endEffectorPosition{{0.f,0.f}}, endEffectorVelocity{{0.f,0.f}}, endEffectorForce{{0.f,0.f}},
              endEffectorPosition_Polar{{0.f,0.f}}, endEffectorVelocity_Polar{{0.f,0.f}}, endEffectorForce_Polar{{0.f,0.f}},
              Nj1{{0.f,0.f}}, Nj2{{0.f,0.f}}, Np_0{{1.f,0.f}}
    {}

    void ConnectedRod::ForwardKinematicsUpdate(VMC_State jointState){
        vector2f angles = jointState.position;
        vector2f omega = jointState.velocity;
        vector2f tao_m = jointState.force;

        arm_sin_cos_f32(angles.theta1 * 180*(1.f/PI), &Nj1.y, &Nj1.x);
        arm_sin_cos_f32(angles.theta2 * 180*(1.f/PI), &Nj2.y, &Nj2.x);

        Nj2 = -Nj2;

        endEffectorPosition.x = l1 * Nj1.x + l2 * Nj2.x;
        endEffectorPosition.y = l1 * Nj1.y + l2 * Nj2.y;

        endEffectorVelocity.x = -l1 * Nj1.y * omega.theta1 + -l2 * Nj2.y * omega.theta2;
        endEffectorVelocity.y =  l1 * Nj1.x * omega.theta1 +  l2 * Nj2.x * omega.theta2;
        // 正解力
        float D = l1*l2*(-Nj1.x*Nj2.y + Nj1.y*Nj2.x);
        endEffectorForce.x =
                -(tao_m.theta1 * l2*Nj2.x - tao_m.theta2 * l1*Nj1.x)/D;
        endEffectorForce.y =
                -(tao_m.theta1 * l2*Nj2.y - tao_m.theta2 * l1*Nj1.y)/D;

        //极坐标更新;
        Np_0 = {
                {endEffectorPosition.x - PolarOrigin.x,
                 endEffectorPosition.y - PolarOrigin.y}
        };
        float d0;
        arm_sqrt_f32(Np_0.x*Np_0.x + Np_0.y*Np_0.y, &d0);
        float k2 = 1.f / d0;
        Np_0.x *= k2;
        Np_0.y *= k2;
        endEffectorPosition_Polar.x = d0;
        endEffectorPosition_Polar.y = AHRS_atan2f(Np_0.y,Np_0.x);

        endEffectorVelocity_Polar = Cartesian2Polar(endEffectorVelocity);
        endEffectorVelocity_Polar.y /= d0;

        endEffectorForce_Polar = Cartesian2Polar(endEffectorForce);
        endEffectorForce_Polar.y *= d0;
    }

    ConnectedRod::vector2f
    ConnectedRod::InverseKinematicsForce(ConnectedRod::vector2f endEffectorForce){
        float tau1 = (-Nj1.y*endEffectorForce.x + Nj1.x*endEffectorForce.y)*l1;
        float tau2 = (-Nj2.y*endEffectorForce.x + Nj2.x*endEffectorForce.y)*l2;

        return { {tau1, tau2} };

    }

    ConnectedRod::vector2f
    ConnectedRod::InverseKinematicsForce_inPolar(ConnectedRod::vector2f endEffectorForce_Polar){
        ConnectedRod::vector2f endEffectorForce_Cartesian = Polar2Cartesian(endEffectorForce_Polar);
        return InverseKinematicsForce(endEffectorForce_Cartesian);
    }

    ConnectedRod::vector2f
    ConnectedRod::Polar2Cartesian(ConnectedRod::vector2f polarCoord){
        float Fx = Np_0.x*polarCoord.x - Np_0.y*polarCoord.y;
        float Fy = Np_0.y*polarCoord.x + Np_0.x*polarCoord.y;
        return {{Fx, Fy}};
    }

    ConnectedRod::vector2f
    ConnectedRod::Cartesian2Polar(vector2f cartesianCoord){
        float Fp = Np_0.x*cartesianCoord.x + Np_0.y*cartesianCoord.y;
        float Ft = -Np_0.y*cartesianCoord.x + Np_0.x*cartesianCoord.y;
        return {{Fp, Ft}};
    }

    ConnectedRod::vector2f
    ConnectedRod::GetPolarN(){
        return Np_0;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorPosition(){
        return endEffectorPosition;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorVelocity(){
        return endEffectorVelocity;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorForce(){
        return endEffectorForce;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorPosition_Polar(){
        return endEffectorPosition_Polar;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorVelocity_Polar(){
        return endEffectorVelocity_Polar;
    }

    ConnectedRod::vector2f
    ConnectedRod::GetEndEffectorForce_Polar(){
        return endEffectorForce_Polar;
    }

    float ConnectedRod::GetPolarTheta(){
        return endEffectorPosition_Polar.y;
    }

    float ConnectedRod::GetPolarOmega(){
        return endEffectorVelocity_Polar.y;
    }

    float ConnectedRod::GetPolarR(){
        return endEffectorPosition_Polar.x;
    }

}
