#ifndef F407_RM_TMPLATE_HAL_CONNECTEDROD_H
#define F407_RM_TMPLATE_HAL_CONNECTEDROD_H

namespace Component{

    class ConnectedRod {
    public:

        union vector2f{
            struct {
                float x;
                float y;
            };
            struct {
                float theta1;
                float theta2;
            };
            float data[2];

            // 向量加法（按分量）
            vector2f operator+(const vector2f &o) const {
                return {{x + o.x, y + o.y}};
            }

            // 复合赋值加
            vector2f& operator+=(const vector2f &o) {
                x += o.x;
                y += o.y;
                return *this;
            }

            vector2f& operator-=(const vector2f& o) {
                x -= o.x;
                y -= o.y;
                return *this;
            }

            vector2f operator-() const {
                return {{-x, -y}};
            }
        };

        struct VMC_State{
            vector2f position;
            vector2f velocity;
            vector2f force;
        };

        ConnectedRod(float l1_,float l2_, vector2f PolarOrigin_ = {{0.f, 0.f}});

        void ForwardKinematicsUpdate(VMC_State jointState);

        vector2f InverseKinematicsForce(vector2f endEffectorForce);
        vector2f InverseKinematicsForce_inPolar(vector2f endEffectorForce_Polar);
        vector2f GetPolarN();

        //读取接口
        float GetPolarR();
        float GetPolarTheta();
        float GetPolarOmega();
        vector2f GetEndEffectorPosition();
        vector2f GetEndEffectorVelocity();
        vector2f GetEndEffectorForce();
        vector2f GetEndEffectorPosition_Polar();
        vector2f GetEndEffectorVelocity_Polar();
        vector2f GetEndEffectorForce_Polar();

    private:
        vector2f Polar2Cartesian(vector2f polarCoord);
        vector2f Cartesian2Polar(vector2f cartesianCoord);

        const float l1, l2;

        vector2f PolarOrigin;

        vector2f endEffectorPosition;
        vector2f endEffectorVelocity;
        vector2f endEffectorForce;

        vector2f endEffectorPosition_Polar;
        vector2f endEffectorVelocity_Polar;
        vector2f endEffectorForce_Polar;

        vector2f Nj1, Nj2; //单位向量
        vector2f Np_0; //极坐标系原点指向末端执行器的单位向量
    };


}

#endif
