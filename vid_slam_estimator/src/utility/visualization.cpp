#include "visualization.h"

using namespace ros;
using namespace Eigen;
ros::Publisher pub_odometry, pub_latest_odometry;                                           //里程计发布器，最新位姿发布器（通过IMU测量值和估计器状态预测）
ros::Publisher pub_path, pub_relo_path;                                                     //路径位姿信息发布器，重定位后的路径位姿信息发布器
ros::Publisher pub_point_cloud, pub_margin_cloud;                                           //特征点点云信息的发布器；即将边缘化的特征点的点云信息发布器
ros::Publisher pub_key_poses;                                                               //每次优化滑窗后滑窗中关键帧的位置信息发布器
ros::Publisher pub_relo_relative_pose;                                                      //估计器回环优化后漂移信息发布器
ros::Publisher pub_camera_pose;                                                             //最新图像帧的相机位姿信息
ros::Publisher pub_camera_pose_visual;                                                      //最新图像帧的相机位姿可视化信息发布器
nav_msgs::Path path, relo_path;                                                             //路径位姿信息发布器，重定位后的路径位姿信息发布器

ros::Publisher pub_keyframe_pose;                                                           //优化滑窗后最新帧的前一帧的位姿发布器
ros::Publisher pub_keyframe_point;                                                          //优化滑窗后最新帧的前一帧包含的点云信息（不含该帧起始的特征点）的发布器
ros::Publisher pub_extrinsic;                                                               //相机与IMU之间的外参发布器

CameraPoseVisualization cameraposevisual(0, 1, 0, 1);                                       //设置可视化信息的颜色及透明度参数
CameraPoseVisualization keyframebasevisual(0.0, 0.0, 1.0, 1.0);                                 
static double sum_of_path = 0;                                                              //载具经过的路径总长度
static Vector3d last_path(0.0, 0.0, 0.0);                                                   //上一次求解时最新帧对应的位置

void registerPub(ros::NodeHandle &n)                                                        //设置节点发布器的函数
{
    pub_latest_odometry = n.advertise<nav_msgs::Odometry>("imu_propagate", 1000);                           
    pub_path = n.advertise<nav_msgs::Path>("path", 1000);                                                   
    pub_relo_path = n.advertise<nav_msgs::Path>("relocalization_path", 1000);                               
    pub_odometry = n.advertise<nav_msgs::Odometry>("odometry", 1000);                                       
    pub_point_cloud = n.advertise<sensor_msgs::PointCloud>("point_cloud", 1000);                            
    pub_margin_cloud = n.advertise<sensor_msgs::PointCloud>("history_cloud", 1000);                         
    pub_key_poses = n.advertise<visualization_msgs::Marker>("key_poses", 1000);                             
    pub_camera_pose = n.advertise<nav_msgs::Odometry>("camera_pose", 1000);                                 
    pub_camera_pose_visual = n.advertise<visualization_msgs::MarkerArray>("camera_pose_visual", 1000);      
    pub_keyframe_pose = n.advertise<nav_msgs::Odometry>("keyframe_pose", 1000);                             
    pub_keyframe_point = n.advertise<sensor_msgs::PointCloud>("keyframe_point", 1000);                      
    pub_extrinsic = n.advertise<nav_msgs::Odometry>("extrinsic", 1000);                                     
    pub_relo_relative_pose=  n.advertise<nav_msgs::Odometry>("relo_relative_pose", 1000);                   

    cameraposevisual.setScale(1);                                                           //设置节点可视化信息的尺度因子以及连接线粗细度
    cameraposevisual.setLineWidth(0.05);
    keyframebasevisual.setScale(0.1);
    keyframebasevisual.setLineWidth(0.01);
}

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q, const Eigen::Vector3d &V, const std_msgs::Header &header)
{                                                                                           //发布最新（预测）位姿的函数（只能在非线性优化阶段，通过IMU的测量值进行位姿的预测）
    Eigen::Quaterniond quadrotor_Q = Q ;

    nav_msgs::Odometry odometry;                                                            //构造导航信息
    odometry.header = header;                                                               //添加IMU头信息及帧ID信息
    odometry.header.frame_id = "world";
    odometry.pose.pose.position.x = P.x();                                                  //添加位移信息
    odometry.pose.pose.position.y = P.y();
    odometry.pose.pose.position.z = P.z();
    odometry.pose.pose.orientation.x = quadrotor_Q.x();                                     //添加旋转信息
    odometry.pose.pose.orientation.y = quadrotor_Q.y();
    odometry.pose.pose.orientation.z = quadrotor_Q.z();
    odometry.pose.pose.orientation.w = quadrotor_Q.w();
    odometry.twist.twist.linear.x = V.x();                                                  //添加速度信息
    odometry.twist.twist.linear.y = V.y();      
    odometry.twist.twist.linear.z = V.z();
    pub_latest_odometry.publish(odometry);                                                  //发布最新导航信息
}

void printStatistics(const Estimator &estimator, double t)                                  //终端打印估计器求解的最新帧的位置、速度信息、最新帧估计器优化的耗时、最新帧与次新帧之间的位移长度、估计器优化总耗时、路径总长度、（时延和外参）的函数
{
    if (estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR)                         //若估计器不是非线性优化阶段则直接返回
        return;
    printf("position: %f, %f, %f\r", estimator.Ps[WINDOW_SIZE].x(), estimator.Ps[WINDOW_SIZE].y(), estimator.Ps[WINDOW_SIZE].z());          //打印输出最新帧的位置信息
    ROS_DEBUG_STREAM("position: " << estimator.Ps[WINDOW_SIZE].transpose());                //打印输出最新帧的位置信息和速度信息
    ROS_DEBUG_STREAM("orientation: " << estimator.Vs[WINDOW_SIZE].transpose());
    for (int i = 0; i < NUM_OF_CAM; i++)                                                    //遍历相机
    {
        //ROS_DEBUG("calibration result for camera %d", i);
        ROS_DEBUG_STREAM("extirnsic tic: " << estimator.tic[i].transpose());                //打印输出相机与IMU之间的外参
        ROS_DEBUG_STREAM("extrinsic ric: " << Utility::R2ypr(estimator.ric[i]).transpose());
        if (ESTIMATE_EXTRINSIC)                                                             //若需要在线标定外参（本系统不需要，忽略）
        {
            cv::FileStorage fs(EX_CALIB_RESULT_PATH, cv::FileStorage::WRITE);
            Eigen::Matrix3d eigen_R;
            Eigen::Vector3d eigen_T;
            eigen_R = estimator.ric[i];
            eigen_T = estimator.tic[i];
            cv::Mat cv_R, cv_T;
            cv::eigen2cv(eigen_R, cv_R);
            cv::eigen2cv(eigen_T, cv_T);
            fs << "extrinsicRotation" << cv_R << "extrinsicTranslation" << cv_T;
            fs.release();
        }
    }

    static double sum_of_time = 0;                                                          //局部函数的静态变量，只进行一次初始化
    static int sum_of_calculation = 0;
    sum_of_time += t;                                                                       //累积求解优化的耗时
    sum_of_calculation++;                                                                   //求解的次数加一
    ROS_DEBUG("vo solver costs: %f ms", t);                                                 //打印本次求解耗时
    ROS_DEBUG("average of time %f ms", sum_of_time / sum_of_calculation);                   //打印求解最新帧位姿平均耗时

    sum_of_path += (estimator.Ps[WINDOW_SIZE] - last_path).norm();                          //累积经过的路径总长度
    last_path = estimator.Ps[WINDOW_SIZE];                                                  //更新上一次求解时最新帧对应的位置
    ROS_DEBUG("sum of path %f", sum_of_path);                                               //打印输出累积经过的路径总长度
    if (ESTIMATE_TD)                                                                        //若需要在线估计IMU与相机之间的时延，则打印估计的时延信息
        ROS_INFO("td %f", estimator.td);
}

void pubOdometry(const Estimator &estimator, const std_msgs::Header &header)                //发布并文本记录里程计中最新帧的位姿信息，发布路径位姿、重定位路径位姿信息的函数
{
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)                         //估计器必须在非线性优化阶段才发布里程计定位信息
    {
        nav_msgs::Odometry odometry;                                                        //新建导航信息
        odometry.header = header;                                                           //将图像的头设置为里程计信息的头
        odometry.header.frame_id = "world";                                                 //设置头的ID
        odometry.child_frame_id = "world";
        Quaterniond tmp_Q;
        tmp_Q = Quaterniond(estimator.Rs[WINDOW_SIZE]);                                     //得到最新帧的旋转
        odometry.pose.pose.position.x = estimator.Ps[WINDOW_SIZE].x();                      //获取最新帧的位置
        odometry.pose.pose.position.y = estimator.Ps[WINDOW_SIZE].y();
        odometry.pose.pose.position.z = estimator.Ps[WINDOW_SIZE].z();
        odometry.pose.pose.orientation.x = tmp_Q.x();                                       //获取最新帧的旋转
        odometry.pose.pose.orientation.y = tmp_Q.y();
        odometry.pose.pose.orientation.z = tmp_Q.z();
        odometry.pose.pose.orientation.w = tmp_Q.w();
        odometry.twist.twist.linear.x = estimator.Vs[WINDOW_SIZE].x();                      //得到最新帧的速度
        odometry.twist.twist.linear.y = estimator.Vs[WINDOW_SIZE].y();
        odometry.twist.twist.linear.z = estimator.Vs[WINDOW_SIZE].z();
        pub_odometry.publish(odometry);                                                     //将最新帧的里程计信息进行发布

        geometry_msgs::PoseStamped pose_stamped;                                            //新建位姿信息
        pose_stamped.header = header;                                                       //将图像的头设置为位姿信息的头
        pose_stamped.header.frame_id = "world";                                             //设置头的ID
        pose_stamped.pose = odometry.pose.pose;                                             //将里程计的位姿信息赋给位姿信息
        path.header = header;                                                               //更改路径信息的头
        path.header.frame_id = "world";                                                     //更改路径信息的ID
        path.poses.push_back(pose_stamped);                                                 //将最新帧的位姿信息加入到路径位姿信息中
        pub_path.publish(path);                                                             //发布路径位姿信息

        Vector3d correct_t;
        Vector3d correct_v;
        Quaterniond correct_q;
        correct_t = estimator.drift_correct_r * estimator.Ps[WINDOW_SIZE] + estimator.drift_correct_t;     
        correct_q = estimator.drift_correct_r * estimator.Rs[WINDOW_SIZE];
        odometry.pose.pose.position.x = correct_t.x();                                      //记录重定位后的最新帧的位置
        odometry.pose.pose.position.y = correct_t.y();
        odometry.pose.pose.position.z = correct_t.z();
        odometry.pose.pose.orientation.x = correct_q.x();                                   //记录重定位后的最新帧的旋转
        odometry.pose.pose.orientation.y = correct_q.y();
        odometry.pose.pose.orientation.z = correct_q.z();
        odometry.pose.pose.orientation.w = correct_q.w();

        pose_stamped.pose = odometry.pose.pose;                                             //将重定位位姿信息赋给位姿信息
        relo_path.header = header;                                                          //更改重定位后的路径信息的头
        relo_path.header.frame_id = "world";                                                //更改重定位后的路径信息的ID
        relo_path.poses.push_back(pose_stamped);                                            //将最新帧的重定位后的位姿信息加入到重定位后路径位姿信息中
        pub_relo_path.publish(relo_path);                                                   //发布重定位后路径位姿信息

        // write result to file
        ofstream foutC(VID_SLAM_RESULT_PATH, ios::app);                                     //以追加的方式打开里程计输出的文本文件
        foutC.setf(ios::fixed, ios::floatfield);                                            //设置为输出常规小数的格式，设置输出位数控制的是小数点部分
        foutC.precision(0);                                                                 //固定0为小数点（即不要小数点）
        foutC << header.stamp.toSec() * 1e9 << ",";                                         //打印输出时间戳
        foutC.precision(5);                                                                 //固定为小数点后5位
        foutC << estimator.Ps[WINDOW_SIZE].x() << ","                                       //记录输出最新帧的位置信息
              << estimator.Ps[WINDOW_SIZE].y() << ","
              << estimator.Ps[WINDOW_SIZE].z() << ","
              << tmp_Q.w() << ","                                                           //记录输出最新帧的旋转信息
              << tmp_Q.x() << ","
              << tmp_Q.y() << ","
              << tmp_Q.z() << ","
              << estimator.Vs[WINDOW_SIZE].x() << ","                                       //记录输出最新帧的速度、零偏信息
              << estimator.Vs[WINDOW_SIZE].y() << ","
              << estimator.Vs[WINDOW_SIZE].z() << ","
              << estimator.Bas[WINDOW_SIZE].x() << ","
              << estimator.Bas[WINDOW_SIZE].y() << ","
              << estimator.Bas[WINDOW_SIZE].z() << "," 
              << estimator.Bgs[WINDOW_SIZE].x() << ","
              << estimator.Bgs[WINDOW_SIZE].y() << ","
              << estimator.Bgs[WINDOW_SIZE].z() << ","<< endl;
        foutC.close();                                                                      //关闭文本文件

        Quaterniond Q_0;
        Q_0 = Quaterniond(estimator.Rs[0]);  
        ofstream foutF(VID_SLAM_RESULT_FINAL_PATH, ios::app);                               //以追加的方式打开里程计输出的文本文件
        foutF.setf(ios::fixed, ios::floatfield);                                            //设置为输出常规小数的格式，设置输出位数控制的是小数点部分
        foutF.precision(0);                                                                 //固定0为小数点（即不要小数点）
        foutF << estimator.Headers[0].stamp.toSec() * 1e9 << ",";                           //打印输出时间戳
        foutF.precision(5);                                                                 //固定为小数点后5位
        foutF << estimator.Ps[0].x() << ","                                                 //记录输出最老图像帧的位置信息
              << estimator.Ps[0].y() << ","
              << estimator.Ps[0].z() << ","
              << Q_0.w() << ","                                                             //记录输出最老图像帧的旋转信息
              << Q_0.x() << ","
              << Q_0.y() << ","
              << Q_0.z() << ","
              << estimator.Vs[0].x() << ","                                                 //记录输出最老图像帧的速度信息
              << estimator.Vs[0].y() << ","
              << estimator.Vs[0].z() << ","
              << estimator.Bas[0].x() << ","
              << estimator.Bas[0].y() << ","
              << estimator.Bas[0].z() << "," 
              << estimator.Bgs[0].x() << ","
              << estimator.Bgs[0].y() << ","
              << estimator.Bgs[0].z() << ","<< endl;
        foutF.close();                                                                      //关闭文本文件
    }
}

void pubKeyPoses(const Estimator &estimator, const std_msgs::Header &header)                //发布每次优化滑窗完成后窗口中图像关键帧世界坐标位置的函数
{
    if (estimator.key_poses.size() == 0)                                                    //若优化滑窗完成后窗口中关键帧世界坐标位置向量为空则直接返回（只有在非线性优化阶段才可能会不为空）
        return;
    visualization_msgs::Marker key_poses;                                                   //关键帧的位置信息
    key_poses.header = header;                                                              //图像的头信息设置为关键帧位置信息的头
    key_poses.header.frame_id = "world";                                                    //设置发布位置信息的相关属性
    key_poses.ns = "key_poses";
    key_poses.type = visualization_msgs::Marker::SPHERE_LIST;
    key_poses.action = visualization_msgs::Marker::ADD;
    key_poses.pose.orientation.w = 1.0;                                                     //设置关键帧的旋转为0
    key_poses.lifetime = ros::Duration();                                                   //设置关键帧信息的生存时间

    //static int key_poses_id = 0;
    key_poses.id = 0; //key_poses_id++;                                                     //设置关键帧的位置信息的ID
    key_poses.scale.x = 0.05;                                                               //对位置信息进行尺度放缩
    key_poses.scale.y = 0.05;
    key_poses.scale.z = 0.05;
    key_poses.color.r = 1.0;                                                                //设置关键帧点的颜色
    key_poses.color.a = 1.0;

    for (int i = 0; i <= WINDOW_SIZE; i++)                                                  //遍历窗口中的图像关键帧
    {
        geometry_msgs::Point pose_marker;                                                   //建立关键帧的位置标记
        Vector3d correct_pose;
        correct_pose = estimator.key_poses[i];                                              //得到该帧的位置
        pose_marker.x = correct_pose.x();                                                   //记录位置信息
        pose_marker.y = correct_pose.y();
        pose_marker.z = correct_pose.z();
        key_poses.points.push_back(pose_marker);                                            //将记录的该帧的位置信息插入到关键帧的位置信息中
    }
    pub_key_poses.publish(key_poses);                                                       //发布本次优化滑窗后的关键帧的位置信息
}

void pubCameraPose(const Estimator &estimator, const std_msgs::Header &header)              //发布每次优化滑窗后窗口中最后一个图像帧的相机位姿信息及其可视化信息的函数
{
    int idx2 = WINDOW_SIZE - 1;

    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)                         //估计器必须处于非线性优化阶段
    {
        int i = idx2;
        Vector3d P = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[0];                  //得到该帧对应的相机位置
        Quaterniond R = Quaterniond(estimator.Rs[i] * estimator.ric[0]);                    //得到该帧对应的相机旋转

        nav_msgs::Odometry odometry;                                                        //创建里程计信息
        odometry.header = header;                                                           //设置里程计信息的头和ID
        odometry.header.frame_id = "world";
        odometry.pose.pose.position.x = P.x();                                              //记录该帧对应相机的位置
        odometry.pose.pose.position.y = P.y();
        odometry.pose.pose.position.z = P.z();
        odometry.pose.pose.orientation.x = R.x();                                           //记录该帧对应的相机的旋转
        odometry.pose.pose.orientation.y = R.y();
        odometry.pose.pose.orientation.z = R.z();
        odometry.pose.pose.orientation.w = R.w();

        pub_camera_pose.publish(odometry);                                                  //发布该帧的相机的位姿信息

        cameraposevisual.reset();                                                           //重置相机可视化信息容器
        cameraposevisual.add_pose(P, R);                                                    //将该帧的位姿信息转换为可视化信息
        cameraposevisual.publish_by(pub_camera_pose_visual, odometry.header);               //发布最新图像帧的位姿的可视化信息
    }
}


void pubPointCloud(const Estimator &estimator, const std_msgs::Header &header)          //发布窗口+中特征点世界坐标位置信息及边缘化特征点世界坐标位置信息的函数
{
    sensor_msgs::PointCloud point_cloud, loop_point_cloud;                                  //创建点云信息，并按图像的头设置头信息
    point_cloud.header = header;
    loop_point_cloud.header = header;

    for (auto &it_per_id : estimator.f_manager.feature)                                     //遍历特征点管理器中的特征点
    {
        int used_num;
        used_num = it_per_id.feature_per_frame.size();                                      //得到该特征点的观测次数
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))                    //若该特征点无效则跳过
            continue;
        if (it_per_id.start_frame > WINDOW_SIZE * 3.0 / 4.0 || it_per_id.solve_flag != 1)   //若其深度求解失败或者起始位置位于窗口前75%位置之后，则停止本次循环
            continue;
        int imu_i = it_per_id.start_frame;                                                  //得到其起始帧的帧号
        Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;  //得到其在起始帧中的归一相机坐标
        Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];           //得到该特征点的世界坐标

        geometry_msgs::Point32 p;
        p.x = w_pts_i(0);                                                                   //记录该特征点的世界坐标
        p.y = w_pts_i(1);
        p.z = w_pts_i(2);
        point_cloud.points.push_back(p);                                                    //将该点的世界坐标位置信息插入点云信息中
    }
    pub_point_cloud.publish(point_cloud);                                                   //发布点云信息

    // pub margined potin
    sensor_msgs::PointCloud margin_cloud;                                                   //即将边缘化的特征点的点云（即只在窗口最老两帧中观测到的特征点）
    margin_cloud.header = header;                                                           //设置头信息

    for (auto &it_per_id : estimator.f_manager.feature)                                     //遍历特征点管理器中的特征点
    { 
        int used_num;
        used_num = it_per_id.feature_per_frame.size();                                      //得到该特征点的观测次数
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))                    //若该特征点无效则跳过
            continue;
        //if (it_per_id->start_frame > WINDOW_SIZE * 3.0 / 4.0 || it_per_id->solve_flag != 1)
        //        continue;

        if (it_per_id.start_frame == 0 && it_per_id.feature_per_frame.size() <= 2 
            && it_per_id.solve_flag == 1 )                                                  //若该特征点深度求解成功，且只在最老两帧中观测到
        {
            int imu_i = it_per_id.start_frame;                                              //得到其起始帧的帧号
            Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;                                  //得到其在起始帧中的归一相机坐标
            Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];       //得到该特征点的世界坐标

            geometry_msgs::Point32 p;       
            p.x = w_pts_i(0);                                                               //记录该特征点的世界坐标
            p.y = w_pts_i(1);
            p.z = w_pts_i(2);
            margin_cloud.points.push_back(p);                                               //将该点的世界坐标位置信息插入边缘化点云信息中
        }
    }
    pub_margin_cloud.publish(margin_cloud);                                                 //发布边缘化点云信息
}


void pubTF(const Estimator &estimator, const std_msgs::Header &header)                      //广播最新帧坐标系到世界坐标系的转换关系（位姿）、相机到IMU坐标系之间的转换关系、发布相机与IMU之间的外参信息的函数
{
    if( estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR)                         //估计器必须处于非线性优化阶段
        return;
    static tf::TransformBroadcaster br;                                                     //静态广播器
    tf::Transform transform;                                                                //坐标转换
    tf::Quaternion q;
    // body frame
    Vector3d correct_t;
    Quaterniond correct_q;
    correct_t = estimator.Ps[WINDOW_SIZE];                                                  //得到优化滑窗后窗口中最新帧的位姿
    correct_q = estimator.Rs[WINDOW_SIZE];

    transform.setOrigin(tf::Vector3(correct_t(0),                                           //设置最新帧坐标系到世界坐标系的位移
                                    correct_t(1),
                                    correct_t(2)));
    q.setW(correct_q.w());                                                                  //记录最新帧坐标系到世界坐标系的旋转
    q.setX(correct_q.x());
    q.setY(correct_q.y());
    q.setZ(correct_q.z());
    transform.setRotation(q);                                                               //设置最新帧坐标系到世界坐标系的旋转量
    br.sendTransform(tf::StampedTransform(transform, header.stamp, "world", "body"));       //广播最新帧坐标系到世界坐标系的转换关系（位姿）

    // camera frame
    transform.setOrigin(tf::Vector3(estimator.tic[0].x(),                                   //重写相机到IMU坐标系之间的位移
                                    estimator.tic[0].y(),
                                    estimator.tic[0].z()));
    q.setW(Quaterniond(estimator.ric[0]).w());                                              //记录相机到IMU坐标系之间的旋转
    q.setX(Quaterniond(estimator.ric[0]).x());
    q.setY(Quaterniond(estimator.ric[0]).y());
    q.setZ(Quaterniond(estimator.ric[0]).z());
    transform.setRotation(q);                                                               //设置相机到IMU坐标系之间的旋转量
    br.sendTransform(tf::StampedTransform(transform, header.stamp, "body", "camera"));      //广播相机到IMU坐标系之间的转换关系

    nav_msgs::Odometry odometry;                                                            //新建导航信息（实际为外参）
    odometry.header = header;                                                               //设置头信息及ID
    odometry.header.frame_id = "world";
    odometry.pose.pose.position.x = estimator.tic[0].x();                                   //记录外参中的位移
    odometry.pose.pose.position.y = estimator.tic[0].y();
    odometry.pose.pose.position.z = estimator.tic[0].z();
    Quaterniond tmp_q{estimator.ric[0]};
    odometry.pose.pose.orientation.x = tmp_q.x();                                           //记录外参中的旋转
    odometry.pose.pose.orientation.y = tmp_q.y();
    odometry.pose.pose.orientation.z = tmp_q.z();
    odometry.pose.pose.orientation.w = tmp_q.w();
    pub_extrinsic.publish(odometry);                                                        //发布相机与IMU之间的外参信息

}

void pubKeyframe(const Estimator &estimator)        //发布优化滑窗后最新帧的前一帧的位姿、发布优化滑窗后最新帧的前一帧包含的点云信息（不含该帧起始的特征点）的函数
{
    // pub camera pose, 2D-3D points of keyframe
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR && estimator.marginalization_flag == 0)          //求解器必须为非线性优化阶段，并且本次优化边缘化最老帧
    {
        int i = WINDOW_SIZE - 2;
        //Vector3d P = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[0];
        Vector3d P = estimator.Ps[i];                                                       //得到优化滑窗后最新帧的前一帧的位姿
        Quaterniond R = Quaterniond(estimator.Rs[i]);

        nav_msgs::Odometry odometry;                                                        //创建里程计信息
        odometry.header = estimator.Headers[WINDOW_SIZE - 2];                               //设置头信息及ID
        odometry.header.frame_id = "world";
        odometry.pose.pose.position.x = P.x();                                              //记录该帧的位姿
        odometry.pose.pose.position.y = P.y();
        odometry.pose.pose.position.z = P.z();
        odometry.pose.pose.orientation.x = R.x();
        odometry.pose.pose.orientation.y = R.y();
        odometry.pose.pose.orientation.z = R.z();
        odometry.pose.pose.orientation.w = R.w();
        //printf("time: %f t: %f %f %f r: %f %f %f %f\n", odometry.header.stamp.toSec(), P.x(), P.y(), P.z(), R.w(), R.x(), R.y(), R.z());

        pub_keyframe_pose.publish(odometry);                                                //发布优化滑窗后最新帧的前一帧的位姿

        sensor_msgs::PointCloud point_cloud;                                                //创建优化滑窗后最新帧的前一帧包含的点云信息（不含该帧起始的特征点）
        point_cloud.header = estimator.Headers[WINDOW_SIZE - 2];                            //设置点云的头信息
        for (auto &it_per_id : estimator.f_manager.feature)                                 //遍历特征点管理器中的特征点
        {
            int frame_size = it_per_id.feature_per_frame.size();                            //得带该特征点的被观测次数
            if(it_per_id.start_frame < WINDOW_SIZE - 2 && it_per_id.start_frame + frame_size - 1 >= WINDOW_SIZE - 2 && it_per_id.solve_flag == 1)       //若该点深度已知，且优化滑窗后最新帧的观测信息，且该信息不是起始帧信息
            {

                int imu_i = it_per_id.start_frame;                                          //得到该特征点的起始帧号
                Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;              //得到其在起始帧的归一相机坐标
                Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0])          //得到该特征点的世界坐标
                                      + estimator.Ps[imu_i];
                geometry_msgs::Point32 p;
                p.x = w_pts_i(0);                                                           //记录该特征点的世界坐标
                p.y = w_pts_i(1);
                p.z = w_pts_i(2);
                point_cloud.points.push_back(p);                                            //在点云信息中插入该点世界坐标

                int imu_j = WINDOW_SIZE - 2 - it_per_id.start_frame;                        //得到优化滑窗后最新帧的前一帧在该特征点的观测信息索引
                sensor_msgs::ChannelFloat32 p_2d;
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.x());        //记录该点的在优化滑窗后最新帧的前一帧中速度、像素坐标、特征点的ID
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.y());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.x());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.y());
                p_2d.values.push_back(it_per_id.feature_id);
                point_cloud.channels.push_back(p_2d);                                       //在点云信息中插入该点在优化滑窗后最新帧前一帧中的速度等信息
            }

        }
        pub_keyframe_point.publish(point_cloud);                                            //发布优化滑窗后最新帧的前一帧包含的点云信息（不含该帧起始的特征点）
    }
}

void pubRelocalization(const Estimator &estimator)                                          //发布估计器回环优化后漂移信息的函数
{
    nav_msgs::Odometry odometry;                                                            //新建导航信息
    odometry.header.stamp = ros::Time(estimator.relo_frame_stamp);                          //以检测到回环帧的新帧的时间戳作为该信息的时间戳
    odometry.header.frame_id = "world";                                                     //设置帧ID
    odometry.pose.pose.position.x = estimator.relo_relative_t.x();                          //记录该窗口对应帧在回环帧坐标系中的坐标
    odometry.pose.pose.position.y = estimator.relo_relative_t.y();
    odometry.pose.pose.position.z = estimator.relo_relative_t.z();
    odometry.pose.pose.orientation.x = estimator.relo_relative_q.x();                       //记录该窗口对应帧在回环帧坐标系中的旋转
    odometry.pose.pose.orientation.y = estimator.relo_relative_q.y();
    odometry.pose.pose.orientation.z = estimator.relo_relative_q.z();
    odometry.pose.pose.orientation.w = estimator.relo_relative_q.w();
    odometry.twist.twist.linear.x = estimator.relo_relative_yaw;                            //该窗口对应帧相对回环帧的偏航角
    odometry.twist.twist.linear.y = estimator.relo_frame_index;                             //记录该有回环帧的窗口帧位姿图ID

    pub_relo_relative_pose.publish(odometry);                                               //发布该估计器回环优化后漂移信息
}