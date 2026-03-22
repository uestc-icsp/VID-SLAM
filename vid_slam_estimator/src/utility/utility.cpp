#include "utility.h"

Eigen::Matrix3d Utility::g2R(const Eigen::Vector3d &g)                                      //将初始化得到的重力向量方向转为矫正重力方向所需的旋转矩阵函数
{
    Eigen::Matrix3d R0;
    Eigen::Vector3d ng1 = g.normalized();                                                   //得到重力方向的单位向量
    Eigen::Vector3d ng2{0, 0, 1.0};                                                         //标准的方向为z轴
    R0 = Eigen::Quaterniond::FromTwoVectors(ng1, ng2).toRotationMatrix();                   //得到旋转矩阵Rng1=ng2
    double yaw = Utility::R2ypr(R0).x();                                                    //得到欧拉角的偏航角yaw
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;                                  //得到只将重力方向转到z轴方向的旋转矩阵（反方向转一个yaw），这是因为yaw是退化的，yaw有很多值均满足将重力向量转到z轴
    // R0 = Utility::ypr2R(Eigen::Vector3d{-90, 0, 0}) * R0;
    return R0;
}
