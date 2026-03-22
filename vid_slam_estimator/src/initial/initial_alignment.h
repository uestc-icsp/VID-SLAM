#pragma once
#include <eigen3/Eigen/Dense>
#include <iostream>
#include "../factor/imu_factor.h"
#include "../utility/utility.h"
#include <ros/ros.h>
#include <map>
#include <unordered_map>
#include "../feature_manager.h"
#include <ceres/ceres.h>

using namespace Eigen;
using namespace std;

class ImageFrame
{
    public:
        ImageFrame(){};
        ImageFrame(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>>& _points, double _t):t{_t},is_key_frame{false}        
        {
            points = _points;
        };
        map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>> > > points;                  //本帧包含的特征点id及其在本帧中的观测信息
        double t;                                                                           //该帧的时间戳
        Matrix3d R;                                                                         //该帧此时IMU的相对帧l相机坐标系（参考世界坐标系）的旋转
        Vector3d T;                                                                         //该相机帧(初始化阶段为相机的位移，初始化完成后为相机对应的IMU的位移)相对帧l相机坐标系（参考世界坐标系）的位移
                        
        Vector3d Bg;
        IntegrationBase *pre_integration;                                                   //图像对应的预积分对象地址
        
        bool is_key_frame;                                                                  //该帧是否为关键帧的标志位（true是/false不是）
};

class solveGravityBasCostfunction : public ceres::SizedCostFunction<3, 3, 3> 
{
    public:
        solveGravityBasCostfunction() = delete;
        solveGravityBasCostfunction(Eigen::Matrix3d _Ri, Eigen::Matrix3d _Rj, Eigen::Vector3d _Vi, Eigen::Vector3d _Vj, IntegrationBase *_pre_integration)
        {
            Ri = _Ri;
            Rj = _Rj;
            Vi = _Vi;
            Vj = _Vj;
            pre_integration = _pre_integration;
        }
    
        virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
        {
            Eigen::Vector3d Bacc_i(parameters[0][0], parameters[0][1], parameters[0][2]);
            Eigen::Vector3d Gravity(parameters[1][0], parameters[1][1], parameters[1][2]);

            Eigen::Vector3d dba = Bacc_i - pre_integration->linearized_ba;      
            Eigen::Matrix3d dv_dba = pre_integration->jacobian.block<3, 3>(O_V, O_BA);      
            Eigen::Vector3d corrected_delta_v = pre_integration->delta_v + dv_dba * dba;      

            Eigen::Map<Eigen::Matrix<double, 3, 1>> residual(residuals);

            residual = (corrected_delta_v - Ri.transpose()*Gravity*pre_integration->sum_dt) - (Ri.transpose()*Rj*Vj-Vi);

            if (jacobians)
            {
                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> jacobian_bacc_i(jacobians[0]);      
                    jacobian_bacc_i = dv_dba;
                }

                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> jacobian_gravity(jacobians[1]);        
                    jacobian_gravity = -Ri.transpose()*pre_integration->sum_dt;
                }
            }
            return true;
        }
        Eigen::Matrix3d Ri;
        Eigen::Matrix3d Rj;
        Eigen::Vector3d Vi;
        Eigen::Vector3d Vj;
        IntegrationBase *pre_integration;
};


class solveGravityScaleIndexCostfunction : public ceres::SizedCostFunction<3, 3, 1> 
{
    public:
        solveGravityScaleIndexCostfunction() = delete;
        solveGravityScaleIndexCostfunction(Eigen::Matrix3d _Ri, Eigen::Vector3d _Vi, Eigen::Vector3d _Ti, Eigen::Vector3d _Tj, IntegrationBase *_pre_integration)
        {
            Ri = _Ri;
            Vi = _Vi;
            Ti = _Ti;
            Tj = _Tj;
            pre_integration = _pre_integration;
        }
    
        virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
        {
            Eigen::Vector3d Gravity(parameters[0][0], parameters[0][1], parameters[0][2]);
            double scale_index = parameters[1][0];

            Eigen::Map<Eigen::Matrix<double, 3, 1>> residual(residuals);

            double dt = pre_integration->sum_dt;
            residual = (pre_integration->delta_p + Vi*dt) - 0.5*Ri.transpose()*Gravity*dt*dt - Ri.transpose()*(Tj - Ti)*scale_index;

            if (jacobians)
            {
                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> jacobian_gravity(jacobians[0]);        
                    jacobian_gravity = -0.5*Ri.transpose()*dt*dt;
                }

                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 1>> jacobian_scale_index(jacobians[1]);        
                    jacobian_scale_index = -Ri.transpose()*(Tj - Ti);
                }
            }
            return true;
        }
        Eigen::Matrix3d Ri;
        Eigen::Vector3d Vi;
        Eigen::Vector3d Ti;
        Eigen::Vector3d Tj;
        IntegrationBase *pre_integration;
};

bool VisualIMUAlignment(map<double, ImageFrame> &all_image_frame, Vector3d* Bgs, Vector3d &g, VectorXd &x);             //视觉IMU对齐函数：计算尺度因子，帧l坐标系下的重力向量，状态向量（帧的速度、扰动、尺度因子）

