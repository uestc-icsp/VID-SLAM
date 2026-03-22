#pragma once
#include <ros/assert.h>
#include <iostream>
#include <eigen3/Eigen/Dense>
#include "../utility/utility.h"
#include "../parameters.h"
#include <ceres/ceres.h>

class DVLfactor : public ceres::SizedCostFunction<3, 7, 9>
{
    public:
        DVLfactor() = delete;                                                               //禁止dvl因子的空构造
        DVLfactor(const Eigen::Vector3d &_dvl_measurement, const Eigen::Vector3d &_dvl_angular_vel);
        virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const;      //计算残差的函数（内部包含对参数的雅可比矩阵）

        Eigen::Vector3d dvl_measurement;                                                    //dvl因子对应的dvl在IMU坐标系中的速度测量值
        Eigen::Vector3d dvl_angular_vel;                                                    //dvl因子对应的imu角速度测量值

        static Eigen::Matrix3d sqrt_info;                                                   //静态变量：dvl误差的信息矩阵（等效为权重）

};

