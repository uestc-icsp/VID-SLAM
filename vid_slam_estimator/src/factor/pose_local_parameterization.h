#pragma once

#include <eigen3/Eigen/Dense>
#include <ceres/ceres.h>
#include "../utility/utility.h"

class PoseLocalParameterization : public ceres::LocalParameterization                           //位姿的加法和雅克比矩阵的计算方法
{
    virtual bool Plus(const double *x, const double *delta, double *x_plus_delta) const;        //位姿广义加法的定义
    virtual bool ComputeJacobian(const double *x, double *jacobian) const;                      //求解雅可比矩阵的函数
    virtual int GlobalSize() const { return 7; };                                               //位姿的自由度=7
    virtual int LocalSize() const { return 6; };                                                //位姿正切空间的自由度=6
};
