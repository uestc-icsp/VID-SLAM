#include "projection_factor.h"

Eigen::Matrix2d ProjectionFactor::sqrt_info;
double ProjectionFactor::sum_t;

ProjectionFactor::ProjectionFactor(const Eigen::Vector3d &_pts_i, const Eigen::Vector3d &_pts_j) : pts_i(_pts_i), pts_j(_pts_j)         //将两帧中特征点归一相机坐标传到相关属性中
{
#ifdef UNIT_SPHERE_ERROR                                                                    //若采用在正切空间上的重投影误差
    Eigen::Vector3d b1, b2;
    Eigen::Vector3d a = pts_j.normalized();                                                 //计算j帧归一相机坐标的单位向量
    Eigen::Vector3d tmp(0, 0, 1);
    if(a == tmp)
        tmp << 1, 0, 0;
    b1 = (tmp - a * (a.transpose() * tmp)).normalized();                                    //计算得到与j帧归一单位向量相切的两个方向向量
    b2 = a.cross(b1);
    tangent_base.block<1, 3>(0, 0) = b1.transpose();                                        //将计算得到的两个正切向量存入相关属性
    tangent_base.block<1, 3>(1, 0) = b2.transpose();
#endif
};

bool ProjectionFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const           //重投影误差的计算函数
{
    TicToc tic_toc;                                                                         //开始计时
    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);               //得到i帧IMU（起始帧）的位姿参数变量
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);               //得到j帧IMU的位姿参数变量
    Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

    Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);              //得到相机与IMU之间的外参变量
    Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

    double inv_dep_i = parameters[3][0];                                                    //得到特征点在起始帧的逆深度

    Eigen::Vector3d pts_camera_i = pts_i / inv_dep_i;                                       //计算特征点在i帧坐标系中的坐标
    Eigen::Vector3d pts_imu_i = qic * pts_camera_i + tic;                                   //计算特征点在i帧IMU坐标系中的坐标
    Eigen::Vector3d pts_w = Qi * pts_imu_i + Pi;                                            //计算特征点在世界坐标系中的坐标
    Eigen::Vector3d pts_imu_j = Qj.inverse() * (pts_w - Pj);                                //计算特征点在j帧IMU坐标系中的坐标
    Eigen::Vector3d pts_camera_j = qic.inverse() * (pts_imu_j - tic);                       //计算特征点在j帧坐标系中的坐标
    Eigen::Map<Eigen::Vector2d> residual(residuals);                                        //得到残差的引用

#ifdef UNIT_SPHERE_ERROR                                                                    //若采用在正切空间上的重投影误差
    residual =  tangent_base * (pts_camera_j.normalized() - pts_j.normalized());            //计算单位重投影误差在两个正切分量中的分量
#else                                                                                       //若采用常规的重投影误差
    double dep_j = pts_camera_j.z();                                                        //得到重投影点j帧的深度
    residual = (pts_camera_j / dep_j).head<2>() - pts_j.head<2>();                          //计算常规的归一相机坐标XY值的重投影误差
#endif

    residual = sqrt_info * residual;                                                        //计算乘上信息矩阵的误差

    if (jacobians)                                                                          //若雅可比矩阵的地址不为空，即四个参数块不全是常量（在优化中不改变值）
    {
        Eigen::Matrix3d Ri = Qi.toRotationMatrix();                                         //计算得到i帧IMU，j帧IMU，相机与IMU之间的旋转矩阵
        Eigen::Matrix3d Rj = Qj.toRotationMatrix();
        Eigen::Matrix3d ric = qic.toRotationMatrix();
        Eigen::Matrix<double, 2, 3> reduce(2, 3);                                           //重投影误差关于特征点在j帧坐标系中的坐标的雅可比矩阵
#ifdef UNIT_SPHERE_ERROR                                                                    //若采用在正切空间上的重投影误差  
        double norm = pts_camera_j.norm();                                                  //计算特征点在j帧坐标系中的归一相机坐标
        Eigen::Matrix3d norm_jaco;
        double x1, x2, x3;
        x1 = pts_camera_j(0);                                                               //得到特征点在j帧坐标系中的三个坐标
        x2 = pts_camera_j(1);
        x3 = pts_camera_j(2);                                                               //计算得到（pts_camera_j/pts_camera_j.norm()-pts_j）对pts_camera_j的雅可比，对应论文式（17），注意论文中计算残差顺序与代码中相反
        norm_jaco << 1.0 / norm - x1 * x1 / pow(norm, 3), - x1 * x2 / pow(norm, 3),            - x1 * x3 / pow(norm, 3),        
                     - x1 * x2 / pow(norm, 3),            1.0 / norm - x2 * x2 / pow(norm, 3), - x2 * x3 / pow(norm, 3),
                     - x1 * x3 / pow(norm, 3),            - x2 * x3 / pow(norm, 3),            1.0 / norm - x3 * x3 / pow(norm, 3);
        reduce = tangent_base * norm_jaco;                                                  //计算得到单位球重投影误差对pts_camera_j的雅可比
#else                                                                                       //若采用常规的重投影误差
        reduce << 1. / dep_j, 0, -pts_camera_j(0) / (dep_j * dep_j),                        //计算重投影误差关于特征点在j帧坐标系中的坐标pts_camera_j的雅可比矩阵
            0, 1. / dep_j, -pts_camera_j(1) / (dep_j * dep_j);
#endif
        reduce = sqrt_info * reduce;                                                        //乘上信息矩阵，计算得到残差关于特征点在j帧坐标系中的坐标pts_camera_j的雅可比矩阵

        if (jacobians[0])                                                                   //若优化参数中包含i帧IMU位姿
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_pose_i(jacobians[0]);                 //得到i帧IMU位姿雅可比矩阵的引用

            Eigen::Matrix<double, 3, 6> jaco_i;                                             //特征点在j帧坐标系中的坐标pts_camera_j关于i帧位姿的雅可比矩阵
            jaco_i.leftCols<3>() = ric.transpose() * Rj.transpose();                        //特征点在j帧坐标系中的坐标pts_camera_j关于i帧位移的雅可比矩阵
            jaco_i.rightCols<3>() = ric.transpose() * Rj.transpose() * Ri * -Utility::skewSymmetric(pts_imu_i);     //特征点在j帧坐标系中的坐标pts_camera_j关于i帧旋转的雅可比矩阵

            jacobian_pose_i.leftCols<6>() = reduce * jaco_i;                                //传递计算残差关于i帧IMU位姿雅可比矩阵
            jacobian_pose_i.rightCols<1>().setZero();
        }

        if (jacobians[1])                                                                   //若优化参数中包含j帧IMU位姿
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_pose_j(jacobians[1]);                 //得到j帧IMU位姿雅可比矩阵的引用

            Eigen::Matrix<double, 3, 6> jaco_j;                                             //特征点在j帧坐标系中的坐标pts_camera_j关于j帧位姿的雅可比矩阵
            jaco_j.leftCols<3>() = ric.transpose() * -Rj.transpose();                       //特征点在j帧坐标系中的坐标pts_camera_j关于j帧位移的雅可比矩阵
            jaco_j.rightCols<3>() = ric.transpose() * Utility::skewSymmetric(pts_imu_j);    //特征点在j帧坐标系中的坐标pts_camera_j关于j帧旋转的雅可比矩阵

            jacobian_pose_j.leftCols<6>() = reduce * jaco_j;                                //传递计算残差关于j帧IMU位姿雅可比矩阵
            jacobian_pose_j.rightCols<1>().setZero();
        }
        if (jacobians[2])                                                                   //若需要计算IMU与相机之间的外参（本系统中不需要）
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_ex_pose(jacobians[2]);                //得到相机与IMU位姿外参雅可比矩阵的引用
            Eigen::Matrix<double, 3, 6> jaco_ex;
            jaco_ex.leftCols<3>() = ric.transpose() * (Rj.transpose() * Ri - Eigen::Matrix3d::Identity());
            Eigen::Matrix3d tmp_r = ric.transpose() * Rj.transpose() * Ri * ric;
            jaco_ex.rightCols<3>() = -tmp_r * Utility::skewSymmetric(pts_camera_i) + Utility::skewSymmetric(tmp_r * pts_camera_i) +
                                     Utility::skewSymmetric(ric.transpose() * (Rj.transpose() * (Ri * tic + Pi - Pj) - tic));
            jacobian_ex_pose.leftCols<6>() = reduce * jaco_ex;
            jacobian_ex_pose.rightCols<1>().setZero();
        }
        if (jacobians[3])                                                                   //残差对逆深度的雅可比不为空
        {
            Eigen::Map<Eigen::Vector2d> jacobian_feature(jacobians[3]);                     //得到特征点逆深度的雅可比矩阵的引用
#if 1
            jacobian_feature = reduce * ric.transpose() * Rj.transpose() * Ri * ric * pts_i * -1.0 / (inv_dep_i * inv_dep_i);       //计算残差关于特征点逆深度的雅可比矩阵
#else
            jacobian_feature = reduce * ric.transpose() * Rj.transpose() * Ri * ric * pts_i;
#endif
        }
    }
    sum_t += tic_toc.toc();                                                                 //计算重投影误差及雅可比的时间累积

    return true;
}

void ProjectionFactor::check(double **parameters)
{
    double *res = new double[15];
    double **jaco = new double *[4];
    jaco[0] = new double[2 * 7];
    jaco[1] = new double[2 * 7];
    jaco[2] = new double[2 * 7];
    jaco[3] = new double[2 * 1];
    Evaluate(parameters, res, jaco);
    puts("check begins");

    puts("my");

    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 1>>(res).transpose() << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>>(jaco[0]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>>(jaco[1]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>>(jaco[2]) << std::endl
              << std::endl;
    std::cout << Eigen::Map<Eigen::Vector2d>(jaco[3]) << std::endl
              << std::endl;

    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

    Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
    Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);
    double inv_dep_i = parameters[3][0];

    Eigen::Vector3d pts_camera_i = pts_i / inv_dep_i;
    Eigen::Vector3d pts_imu_i = qic * pts_camera_i + tic;
    Eigen::Vector3d pts_w = Qi * pts_imu_i + Pi;
    Eigen::Vector3d pts_imu_j = Qj.inverse() * (pts_w - Pj);
    Eigen::Vector3d pts_camera_j = qic.inverse() * (pts_imu_j - tic);


    Eigen::Vector2d residual;
#ifdef UNIT_SPHERE_ERROR 
    residual =  tangent_base * (pts_camera_j.normalized() - pts_j.normalized());
#else
    double dep_j = pts_camera_j.z();
    residual = (pts_camera_j / dep_j).head<2>() - pts_j.head<2>();
#endif
    residual = sqrt_info * residual;

    puts("num");
    std::cout << residual.transpose() << std::endl;

    const double eps = 1e-6;
    Eigen::Matrix<double, 2, 19> num_jacobian;
    for (int k = 0; k < 19; k++)
    {
        Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
        Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

        Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
        Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

        Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
        Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);
        double inv_dep_i = parameters[3][0];

        int a = k / 3, b = k % 3;
        Eigen::Vector3d delta = Eigen::Vector3d(b == 0, b == 1, b == 2) * eps;

        if (a == 0)
            Pi += delta;
        else if (a == 1)
            Qi = Qi * Utility::deltaQ(delta);
        else if (a == 2)
            Pj += delta;
        else if (a == 3)
            Qj = Qj * Utility::deltaQ(delta);
        else if (a == 4)
            tic += delta;
        else if (a == 5)
            qic = qic * Utility::deltaQ(delta);
        else if (a == 6)
            inv_dep_i += delta.x();

        Eigen::Vector3d pts_camera_i = pts_i / inv_dep_i;
        Eigen::Vector3d pts_imu_i = qic * pts_camera_i + tic;
        Eigen::Vector3d pts_w = Qi * pts_imu_i + Pi;
        Eigen::Vector3d pts_imu_j = Qj.inverse() * (pts_w - Pj);
        Eigen::Vector3d pts_camera_j = qic.inverse() * (pts_imu_j - tic);

        Eigen::Vector2d tmp_residual;
#ifdef UNIT_SPHERE_ERROR 
        tmp_residual =  tangent_base * (pts_camera_j.normalized() - pts_j.normalized());
#else
        double dep_j = pts_camera_j.z();
        tmp_residual = (pts_camera_j / dep_j).head<2>() - pts_j.head<2>();
#endif
        tmp_residual = sqrt_info * tmp_residual;
        num_jacobian.col(k) = (tmp_residual - residual) / eps;
    }
    std::cout << num_jacobian << std::endl;
}
