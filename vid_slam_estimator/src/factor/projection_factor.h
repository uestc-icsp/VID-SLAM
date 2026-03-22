#pragma once

#include <ros/assert.h>
#include <ceres/ceres.h>
#include <Eigen/Dense>
#include "../utility/utility.h"
#include "../utility/tic_toc.h"
#include "../parameters.h"

class ProjectionFactor : public ceres::SizedCostFunction<2, 7, 7, 7, 1>                     //特征点重投影误差因子：输出维度2，i帧（起始帧）相机IMU位姿维度7,j帧相机IMU位姿维度7,相机与IMU外参维度7,特征点逆深度维度1
{
  public:
    ProjectionFactor(const Eigen::Vector3d &_pts_i, const Eigen::Vector3d &_pts_j);         //重投影误差因子的构造
    virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const;          //计算残差的函数（内部包含对参数的雅可比矩阵）
    void check(double **parameters);

    Eigen::Vector3d pts_i, pts_j;                                                           //特征点在两帧中的归一相机坐标
    Eigen::Matrix<double, 2, 3> tangent_base;                                               //若采用正切空间的误差计算方式，与j帧归一相机坐标单位向量正切的两个单位向量
    static Eigen::Matrix2d sqrt_info;                                                       //静态变量：重投影误差的信息矩阵（等效为权重）
    static double sum_t;                                                                    //静态变量：计算重投影误差及雅可比矩阵的总时间
};
