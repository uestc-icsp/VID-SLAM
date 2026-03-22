#include "initial_alignment.h"

#define ITERAT_NUM_COM_GRAVITY 4                                                            //求解重力加速度扰动量的迭代次数


void solveGyroscopeBias(map<double, ImageFrame> &all_image_frame, Vector3d* Bgs)            //求解角速度零偏增量并更新窗口内预积分角速度零偏的函数
{
    Matrix3d A;
    Vector3d b;
    Vector3d delta_bg;                                                                      //零偏的扰动
    A.setZero();
    b.setZero();
    map<double, ImageFrame>::iterator frame_i;                                              //ij两帧数据的地址
    map<double, ImageFrame>::iterator frame_j;
    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++)
    {                                                                                       //遍历所有图像数据库中除最后一帧的其他帧
        frame_j = next(frame_i);                                                            //得到本帧对应的下一帧的地址
        MatrixXd tmp_A(3, 3);
        tmp_A.setZero();
        VectorXd tmp_b(3);
        tmp_b.setZero();
        Eigen::Quaterniond q_ij(frame_i->second.R.transpose() * frame_j->second.R);         //得到下一帧IMU相对本帧IMU的旋转
        
        tmp_A = frame_j->second.pre_integration->jacobian.template block<3, 3>(O_R, O_BG);  //得到j帧关于bg的雅可比矩阵
        tmp_b = 2 * (frame_j->second.pre_integration->delta_q.inverse() * q_ij).vec();      //根据4元数相关定理计算b=qij（-1）*qij
        //A*delta=b
        A += tmp_A.transpose() * tmp_A;
        b += tmp_A.transpose() * tmp_b;

    }
    delta_bg = A.ldlt().solve(b);                                                           //求解得到角速度零偏的增量并打印输出相关信息
    ROS_WARN_STREAM("gyroscope bias initial calibration " << delta_bg.transpose());

    for (int i = 0; i <= WINDOW_SIZE; i++)                                                  //更新窗口内预积分的零偏
        Bgs[i] += delta_bg;

    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end( ); frame_i++)
    {                                                                                       //按照新的零偏值重新计算预积分
        frame_j = next(frame_i);
        frame_j->second.pre_integration->repropagate(Vector3d::Zero(), Bgs[0]);             //按加速度零偏为0，第一帧的角速度零偏为准更新数据库内的预积分
    }
}

MatrixXd TangentBasis(Vector3d &g0)                                                         //计算得到与g0正交的两个也正交的单位向量（返回矩阵的行向量）的函数
{
    Vector3d b, c;
    Vector3d a = g0.normalized();                                                           //得到传入向量的单位方向向量
    Vector3d tmp(0, 0, 1);
    if(a == tmp)                                                                            //如果传入向量的单位方向向量与z轴重合，则将tmp置为x轴方向向量
        tmp << 1, 0, 0;
    b = (tmp - a * (a.transpose() * tmp)).normalized();                                     //得到一个与重力方向正交的向量b
    c = a.cross(b);                                                                         //axb得到第三个正交的单位向量
    MatrixXd bc(3, 2);
    bc.block<3, 1>(0, 0) = b;                                                               //将得到的两个正交向量传入矩阵并返回
    bc.block<3, 1>(0, 1) = c;
    return bc;
}


void RefineGravity(map<double, ImageFrame> &all_image_frame, Vector3d &g, VectorXd &x)      //利用计算得到的重力向量和尺度因子等将坐标系进行方向矫正
{
    Vector3d g0 = g.normalized() * G.norm();                                                //在先前计算得到的重力方向上得到对应重力加速度大小的重力向量
    Vector3d lx, ly;                                                                        //重力加速度在帧l坐标系上x,y轴上的扰动
    //VectorXd x;
    int all_frame_count = all_image_frame.size();                                           //所有的图像个数
    int n_state = all_frame_count * 3 + 2 + 1;                                              //状态估计总数：各帧IMU在帧lIMU的坐标系下的速度，重力加速度在帧l中XY坐标的最优扰动，尺度因子

    MatrixXd A{n_state, n_state};                                                           //求解Ax=b的系数矩阵和b的初始化
    A.setZero();
    VectorXd b{n_state};
    b.setZero();

    map<double, ImageFrame>::iterator frame_i;                                              //相邻两帧的地址
    map<double, ImageFrame>::iterator frame_j;
    for(int k = 0; k < ITERAT_NUM_COM_GRAVITY; k++)                                         //迭代计算重力向量的最优桡动量4次
    {
        MatrixXd lxly(3, 2);
        lxly = TangentBasis(g0);                                                            //计算得到与g0正交的两个也正交的单位向量（返回矩阵的行向量）
        int i = 0;
        for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++, i++)
        {                                                                                   //遍历图像数据库中的帧
            frame_j = next(frame_i);                                                        //得到本帧对应的下一帧

            MatrixXd tmp_A(6, 9);                                                           //初始化每个预积分对象对应的Ax=b所需的矩阵（x是状态估计值）
            tmp_A.setZero();
            VectorXd tmp_b(6);
            tmp_b.setZero();

            double dt = frame_j->second.pre_integration->sum_dt;                            //得到两帧之间的预积分的时间长度
                                                                                            //将最优扰动量deltab,deltac作为状态量改写VINS论文中的公式(10)(11)
            tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
            tmp_A.block<3, 2>(0, 6) = frame_i->second.R.transpose() * dt * dt / 2 * Matrix3d::Identity() * lxly;
            tmp_A.block<3, 1>(0, 8) = frame_i->second.R.transpose() * (frame_j->second.T - frame_i->second.T) / 100.0;     
            tmp_b.block<3, 1>(0, 0) = frame_j->second.pre_integration->delta_p + frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0] - frame_i->second.R.transpose() * dt * dt / 2 * g0;

            tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
            tmp_A.block<3, 3>(3, 3) = frame_i->second.R.transpose() * frame_j->second.R;
            tmp_A.block<3, 2>(3, 6) = frame_i->second.R.transpose() * dt * Matrix3d::Identity() * lxly;
            tmp_b.block<3, 1>(3, 0) = frame_j->second.pre_integration->delta_v - frame_i->second.R.transpose() * dt * Matrix3d::Identity() * g0;


            Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Zero();                    //将协方差矩阵设置为单位阵
            //cov.block<6, 6>(0, 0) = IMU_cov[i + 1];
            //MatrixXd cov_inv = cov.inverse();
            cov_inv.setIdentity();

            MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;                             //转为A（T）Ax = A(T)b进行求解状态量X
            VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;

            A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();                       //将该预积分得到的约束加入到矩阵A(T)A和A(T)b当中
            b.segment<6>(i * 3) += r_b.head<6>();

            A.bottomRightCorner<3, 3>() += r_A.bottomRightCorner<3, 3>();
            b.tail<3>() += r_b.tail<3>();

            A.block<6, 3>(i * 3, n_state - 3) += r_A.topRightCorner<6, 3>();
            A.block<3, 6>(n_state - 3, i * 3) += r_A.bottomLeftCorner<3, 6>();
        }
            A = A * 1000.0;
            b = b * 1000.0;
            x = A.ldlt().solve(b);                                                          //进行状态量的求解
            VectorXd dg = x.segment<2>(n_state - 3);                                        //得到最优的扰动量deltab,deltac
            g0 = (g0 + lxly * dg).normalized() * G.norm();                                  //更新重力向量
            //double s = x(n_state - 1);
    }   
    g = g0;                                                                                 //迭代结束，将优化后的重力向量给返回值（注意此时尺度因子是真实的尺度因子的100倍）
}

bool LinearAlignment(map<double, ImageFrame> &all_image_frame, Vector3d &g, VectorXd &x)    //对齐IMU预积分和图像帧的函数
{
    int all_frame_count = all_image_frame.size();                                           //得到数据库中图像的个数
    int n_state = all_frame_count * 3 + 3 + 1;                                              //状态量的个数：各帧IMU在各自坐标系下的速度，重力加速度在帧l中的坐标，尺度因子

    MatrixXd A{n_state, n_state};                                                           //求解Ax=b的系数矩阵和b的初始化
    A.setZero();
    VectorXd b{n_state};
    b.setZero();

    map<double, ImageFrame>::iterator frame_i;                                              //相邻两帧的地址
    map<double, ImageFrame>::iterator frame_j;
    int i = 0;
    for (frame_i = all_image_frame.begin(); next(frame_i) != all_image_frame.end(); frame_i++, i++)
    {                                                                                       //遍历图像数据库中的帧
        frame_j = next(frame_i);                                                            //得到本帧对应的下一帧

        MatrixXd tmp_A(6, 10);                                                              //初始化每个预积分对象对应的Ax=b所需的矩阵（x是状态估计值）
        tmp_A.setZero();                                                                    //计算初始化需要的矩阵，见VINS论文公式(10)(11)
        VectorXd tmp_b(6);
        tmp_b.setZero();

        double dt = frame_j->second.pre_integration->sum_dt;                                //得到两帧之间的预积分的时间长度
                                                                                            //计算初始化需要的矩阵，见VINS论文公式(10)(11)
        tmp_A.block<3, 3>(0, 0) = -dt * Matrix3d::Identity();
        tmp_A.block<3, 3>(0, 6) = frame_i->second.R.transpose() * dt * dt / 2 * Matrix3d::Identity();
        tmp_A.block<3, 1>(0, 9) = frame_i->second.R.transpose() * (frame_j->second.T - frame_i->second.T) / 100.0;     
        tmp_b.block<3, 1>(0, 0) = frame_j->second.pre_integration->delta_p + frame_i->second.R.transpose() * frame_j->second.R * TIC[0] - TIC[0];
        //cout << "delta_p   " << frame_j->second.pre_integration->delta_p.transpose() << endl;
        tmp_A.block<3, 3>(3, 0) = -Matrix3d::Identity();
        tmp_A.block<3, 3>(3, 3) = frame_i->second.R.transpose() * frame_j->second.R;
        tmp_A.block<3, 3>(3, 6) = frame_i->second.R.transpose() * dt * Matrix3d::Identity();
        tmp_b.block<3, 1>(3, 0) = frame_j->second.pre_integration->delta_v;
        //cout << "delta_v   " << frame_j->second.pre_integration->delta_v.transpose() << endl;

        Matrix<double, 6, 6> cov_inv = Matrix<double, 6, 6>::Zero();                        //将协方差矩阵设置为单位阵
        //cov.block<6, 6>(0, 0) = IMU_cov[i + 1];
        //MatrixXd cov_inv = cov.inverse();
        cov_inv.setIdentity();

        MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;                                 //转为A（T）Ax = A(T)b进行求解状态量X
        VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;

        A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();                           //将该预积分得到的约束加入到矩阵A(T)A和A(T)b当中
        b.segment<6>(i * 3) += r_b.head<6>();

        A.bottomRightCorner<4, 4>() += r_A.bottomRightCorner<4, 4>();
        b.tail<4>() += r_b.tail<4>();

        A.block<6, 4>(i * 3, n_state - 4) += r_A.topRightCorner<6, 4>();
        A.block<4, 6>(n_state - 4, i * 3) += r_A.bottomLeftCorner<4, 6>();
    }
    A = A * 1000.0;
    b = b * 1000.0;
    x = A.ldlt().solve(b);                                                                  //进行状态量的求解
    double s = x(n_state - 1) / 100.0;                                                      //尺度因子除以100是因为在上面对应的系数矩阵除以100，因此计算得到的尺度因子是真实值的100倍（增加数值稳定性）
    ROS_DEBUG("estimated scale: %f", s);
    g = x.segment<3>(n_state - 4);                                                          //得到重力加速度向量在帧l坐标系中的坐标
    ROS_DEBUG_STREAM(" result g     " << g.norm() << " " << g.transpose());                 //打印输出计算得到的重力加速度向量
    if(fabs(g.norm() - G.norm()) > 1.0 || s < 0)                                            //若得到的重力加速度向量大小与真实的大小相差1或者尺度因子为负，则返回false表示计算失败
    {
        return false;
    }

    RefineGravity(all_image_frame, g, x);                                                   //利用计算得到的加速度向量和状态量进行重力方向矫正
    s = (x.tail<1>())(0) / 100.0;                                                           //由于重力方向优化后的尺度因子是真实值的100倍，故需要缩放
    (x.tail<1>())(0) = s;                                                                   //将真实的尺度因子传给状态量
    ROS_DEBUG_STREAM(" refine     " << g.norm() << " " << g.transpose());          
    if(s < 0.0 )                                                                            //若尺度因子小于0，则返回false,表示对齐失败，否则返回true
        return false;   
    else
        return true;
}

bool VisualIMUAlignment(map<double, ImageFrame> &all_image_frame, Vector3d* Bgs, Vector3d &g, VectorXd &x)              //视觉IMU对齐函数：计算尺度因子，帧l坐标系下的重力向量，状态向量（帧的速度、扰动、尺度因子）
{   
    solveGyroscopeBias(all_image_frame, Bgs);                                               //更新窗口内预积分角速度零偏并重新计算预积分

    if(LinearAlignment(all_image_frame, g, x))                                              //若线性对齐成功，则返回true表示视觉IMU对齐成功，否则返回false表示对齐失败
        return true;
    else 
        return false;
}





