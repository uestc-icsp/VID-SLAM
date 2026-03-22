#include "dvl_factor.h"

Eigen::Matrix3d DVLfactor::sqrt_info;

DVLfactor::DVLfactor(const Eigen::Vector3d &_dvl_measurement, const Eigen::Vector3d &_dvl_angular_vel)
{
    dvl_measurement = _dvl_measurement;                                                     //将构造DVL因子的两个参数传到该因子中
    dvl_angular_vel = _dvl_angular_vel;
}


bool DVLfactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
{
    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);               //得到eigen格式下该帧的位姿信息
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);      
    //注意在进行格式转换时的四元数顺序和构造四元数时的顺序差异
    Eigen::Matrix3d Ri = Qi.toRotationMatrix();

    Eigen::Vector3d Vi(parameters[1][0], parameters[1][1], parameters[1][2]);               //得到eigen格式下该帧的速度零偏信息
    Eigen::Vector3d Bai(parameters[1][3], parameters[1][4], parameters[1][5]);
    Eigen::Vector3d Bgi(parameters[1][6], parameters[1][7], parameters[1][8]);

    Eigen::Map<Eigen::Vector3d> residual(residuals);                                        //得到残差的引用

    residual = dvl_measurement-S*(dvl_angular_vel-Bgi)-Ri.transpose()*Vi;                   //计算dvl残差

    /*Eigen::Vector3d w_f = S*(dvl_angular_vel-Bgi);
    Eigen::Vector3d v_vi = Ri.transpose()*Vi;
    ROS_INFO("dvl_m_x: %f,dvl_m_y: %f,dvl_m_z: %f", dvl_measurement.x(),dvl_measurement.y(),dvl_measurement.z());
    ROS_INFO("dvl_m_norm: %f", dvl_measurement.norm());
    ROS_INFO("w_feed_x: %f, w_feed_y: %f, w_feed_z: %f", w_f.x(), w_f.y(), w_f.z());
    ROS_INFO("v_vi_x: %f, v_vi_y: %f, V_vi_z: %f", v_vi.x(), v_vi.y(), v_vi.z());
    ROS_INFO("v_vi_norm : %f", v_vi.norm());
    ROS_WARN("dvl res: %f",residual.norm());
    */
    
    residual = sqrt_info*residual;                                                          //通过信息矩阵调整dvl因子的权重
    //ROS_INFO("dvl res: %f",residual.norm());
    
    if (jacobians)                                                                          //计算雅克比
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> jacobian_pose(jacobians[0]);
            jacobian_pose.setZero();

            jacobian_pose.block<3, 3>(0, 3) = Utility::skewSymmetric(-Ri.transpose()*Vi);   //计算dvl因子对该帧旋转四元数的雅克比
        }

        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> jacobian_speedbias(jacobians[1]);
            jacobian_speedbias.setZero();

            jacobian_speedbias.block<3, 3>(0, 0) = -Ri.transpose();                         //计算dvl因子对该帧速度的雅克比
            jacobian_speedbias.block<3, 3>(0, 6) = S;                                       //计算dvl因子对该帧角速度零偏的雅克比
        }
    }
    return true;
}
