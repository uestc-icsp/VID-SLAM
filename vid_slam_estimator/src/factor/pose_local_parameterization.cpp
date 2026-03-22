#include "pose_local_parameterization.h"

bool PoseLocalParameterization::Plus(const double *x, const double *delta, double *x_plus_delta) const
{
    Eigen::Map<const Eigen::Vector3d> _p(x);                                                //将位移转为eigen格式
    Eigen::Map<const Eigen::Quaterniond> _q(x + 3);                                         //将四元数转为eigen格式的四元数

    Eigen::Map<const Eigen::Vector3d> dp(delta);                                            //将位移增量转为eigen格式

    Eigen::Quaterniond dq = Utility::deltaQ(Eigen::Map<const Eigen::Vector3d>(delta + 3));  //将四元数增量转为eigen格式的四元数

    Eigen::Map<Eigen::Vector3d> p(x_plus_delta);                                            //得到计算后的结果的引用
    Eigen::Map<Eigen::Quaterniond> q(x_plus_delta + 3);

    p = _p + dp;                                                                            //计算添加增量后的位移
    q = (_q * dq).normalized();                                                             //计算添加增量后的四元数

    return true;
}
bool PoseLocalParameterization::ComputeJacobian(const double *x, double *jacobian) const
{
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> j(jacobian);                   //设置x+delta关于delta的雅可比
    j.topRows<6>().setIdentity();
    j.bottomRows<1>().setZero();

    return true;
}
