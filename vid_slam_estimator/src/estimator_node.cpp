#include <stdio.h>
#include <queue>
#include <map>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include "estimator.h"
#include "parameters.h"
#include "utility/visualization.h"


Estimator estimator;                                                                        //VID估计器

std::condition_variable con;                                                                //条件变量（接收到IMU数据或图像数据就通知求解线程进数据检测，判断是否有合理的测量数据包）
double current_time = -1;                                                                   //最新一次预积分处理IMU数据的时间戳（预积分末尾部分转为预积分对应的图像帧的时间戳）
double last_image_time = -1;                                                                //估计器最近一次处理的图像时间戳
queue<sensor_msgs::ImuConstPtr> imu_buf;                                                    //IMU测量数据地址的缓存器
queue<sensor_msgs::ImuConstPtr> dvl_buf;                                                    //DVL测量数据地址的缓存器
queue<sensor_msgs::PointCloudConstPtr> feature_buf;                                         //图像特征点消息缓存器
queue<sensor_msgs::PointCloudConstPtr> relo_buf;                                            //回环检测模块发送的回环帧特征点云信息消息地址缓存器
int sum_of_wait_imu = 0;                                                                    //等待打包IMU数据的次数
int sum_of_wait_dvl = 0;                                                                    //dvl数据等待图像数据的次数

int num_of_dvl_msg = 0;                                                                     //接收的合法DVL数据的个数
int num_of_dvl_valid = 0;                                                                   //通过DVL异常检测机制的DVL测量数据的累计个数

std::mutex m_buf;                                                                           //缓存器的互斥量
std::mutex m_state;                                                                         //读估计器状态的互斥量
std::mutex i_buf;                                                                           //未使用的变量，忽略
std::mutex m_estimator;                                                                     //（写）进行估计器状态更新的互斥量

double latest_time;                                                                         //最新存入缓存器的IMU数据的时间戳
Eigen::Vector3d tmp_P;                                                                      //通过估计器的重力加速度估计量及最新IMU数据预测的位移
Eigen::Quaterniond tmp_Q;                                                                   //通过估计器的重力加速度估计量及最新IMU数据预测的旋转
Eigen::Vector3d tmp_V;                                                                      //通过估计器的重力加速度估计量及最新IMU数据预测的速度
Eigen::Vector3d tmp_Ba;                                                                     //通过估计器的重力加速度估计量及最新IMU数据预测的加速度偏移
Eigen::Vector3d tmp_Bg;                                                                     //通过估计器的重力加速度估计量及最新IMU数据预测的角速度偏移
Eigen::Vector3d acc_0;                                                                      //最近一次IMU测量数据的加速度
Eigen::Vector3d gyr_0;                                                                      //最近一次IMU测量数据的角速度
Eigen::Vector3d last_acc(0,0,0);                                                            //估计器最近一次处理的图像对应时间的IMU加速度
Eigen::Vector3d last_gyr(0,0,0);                                                            //估计器最近一次处理的图像对应时间的IMU角速度
Eigen::Vector3d last_dvl(0,0,0);                                                            //最新一个通过DVL异常检测的DVL测量值
bool init_feature = 0;                                                                      //是否已经有第一帧特征点数据的标志位（0表示还没有第一帧图像的特征点数据）
bool init_imu = 1;                                                                          //是否还没有第一个IMU测量数据的标志位（1表示还没有IMU测量数据）
double last_imu_t = 0;                                                                      //最新存入IMU数据缓存器的数据时间戳
double last_dvl_t = 0;                                                                      //最新存入DVL数据缓存器的DVL测量数据时间戳
double last_valid_dvl_t = 0;                                                                //第一个合法的DVL数据的时间戳

void predict(const sensor_msgs::ImuConstPtr &imu_msg)                                       //利用IMU数据进行位姿预测的函数
{   
    double t = imu_msg->header.stamp.toSec();                                               //得到IMU数据的时间戳
    if (init_imu)                                                                           //若为第一个IMU的数据
    {
        latest_time = t;                                                                    //更新最新IMU数据的时间戳并设置相关标志位
        init_imu = 0;
        return;
    }
    double dt = t - latest_time;                                                            //得到与上一个IMU数据之间的时间差
    latest_time = t;                                                                        //更新最新存入IMU数据缓存器的数据时间戳

    double dx = imu_msg->linear_acceleration.x;                                             //得到IMU测量数据的加速度信息
    double dy = imu_msg->linear_acceleration.y;
    double dz = imu_msg->linear_acceleration.z;
    Eigen::Vector3d linear_acceleration{dx, dy, dz};                                        //构造加速度测量数据

    double rx = imu_msg->angular_velocity.x;                                                //得到IMU测量数据的角速度信息
    double ry = imu_msg->angular_velocity.y;
    double rz = imu_msg->angular_velocity.z;
    Eigen::Vector3d angular_velocity{rx, ry, rz};                                           //构造角速度测量数据

    Eigen::Vector3d un_acc_0 = tmp_Q * (acc_0 - tmp_Ba) - estimator.g;                      //计算上一次IMU测得的加速度值

    Eigen::Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - tmp_Bg;
    tmp_Q = tmp_Q * Utility::deltaQ(un_gyr * dt);                                           //更新旋转量的预测值

    Eigen::Vector3d un_acc_1 = tmp_Q * (linear_acceleration - tmp_Ba) - estimator.g;        //计算本次IMU测得的加速度值

    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);                                   //二分计算

    tmp_P = tmp_P + dt * tmp_V + 0.5 * dt * dt * un_acc;                                    //更新位移和速度的预测值
    tmp_V = tmp_V + dt * un_acc;

    acc_0 = linear_acceleration;                                                            //更新最新一次IMU测得的加速度和角速度测量值
    gyr_0 = angular_velocity;
}

void update()                                                                               //里程计求解完成后利用IMU数据进行位姿预测值的函数
{
    TicToc t_predict;
    latest_time = current_time;                                                             
    tmp_P = estimator.Ps[WINDOW_SIZE];                                                      //里程计最新的PVQ和零偏信息
    tmp_Q = estimator.Rs[WINDOW_SIZE];
    tmp_V = estimator.Vs[WINDOW_SIZE];
    tmp_Ba = estimator.Bas[WINDOW_SIZE];
    tmp_Bg = estimator.Bgs[WINDOW_SIZE];
    acc_0 = estimator.acc_0;                                                                //估计器中最新的IMU测量数据
    gyr_0 = estimator.gyr_0;

    queue<sensor_msgs::ImuConstPtr> tmp_imu_buf = imu_buf;                                  //得到IMU缓存器中的数据
    for (sensor_msgs::ImuConstPtr tmp_imu_msg; !tmp_imu_buf.empty(); tmp_imu_buf.pop())     //遍历IMU缓存器中的数据
        predict(tmp_imu_buf.front());                                                       //利用IMU缓存器中的数据重新预测一遍位姿的最新估计值

}

std::vector<std::pair<std::pair<std::vector<sensor_msgs::ImuConstPtr>,std::vector<sensor_msgs::ImuConstPtr>>, sensor_msgs::PointCloudConstPtr>>
getMeasurements()                                                                           //打包数据缓存器中的缓存数据的函数（将IMU数据、DVL数据和图像特征点数据按时间戳进行分段打包）
{
    std::vector<std::pair<std::pair<std::vector<sensor_msgs::ImuConstPtr>,std::vector<sensor_msgs::ImuConstPtr>>, sensor_msgs::PointCloudConstPtr>> measurements;        //构造一个联合测量数据组

    while (true)                                                                            //连续检测是否有合理的数据组
    {
        if (imu_buf.empty() || feature_buf.empty())                                         //若IMU数据或图像数据中有一个为空，则直接返回当前的联合测量数据组
            return measurements;

        if (imu_buf.back()->header.stamp.toSec() < (feature_buf.front()->header.stamp.toSec() + estimator.td))       //若缓存器最新IMU数据的时间戳早于等于最旧的图像的时间戳
        {
            //ROS_WARN("wait for imu, only should happen at the beginning");
            sum_of_wait_imu++;                                                              //等待IMU打包数据的次数加一
            return measurements;                                                            //返回当前的联合测量数据组
        }

        if (imu_buf.front()->header.stamp.toSec() > (feature_buf.front()->header.stamp.toSec() + estimator.td))      //若缓存器最旧IMU数据的时间戳晚于等于最旧的图像的时间戳
        {
            ROS_WARN("throw img, with no imu data");                                        //打印输出丢掉图像信息的警告信息
            feature_buf.pop();                                                              //将最旧的图像信息丢弃（因为没有与之对应的IMU信息构造预积分），并结束本次循环
            continue;
        }

        if (!dvl_buf.empty())                                                               //若有DVL缓存数据
        {
            if (dvl_buf.front()->header.stamp.toSec() > feature_buf.front()->header.stamp.toSec() + DVL_SYN_MARKING_TIME_THRESHOLD)
            {
                ROS_DEBUG("dvl wait for camera data");
                sum_of_wait_dvl++;                                                          //dvl数据等待图像数据的次数加一
                //return measurements;
            }
        }

        sensor_msgs::PointCloudConstPtr img_msg = feature_buf.front();                      //得到最旧的图像信息地址，并在地址缓存器中删除对应地址信息
        feature_buf.pop();

        std::vector<sensor_msgs::ImuConstPtr> IMUs;                                         //IMU测量数据地址容器
        while (imu_buf.front()->header.stamp.toSec() < img_msg->header.stamp.toSec() + estimator.td)        //遍历在最旧图像时间戳之前测得的IMU的测量数据
        {
            IMUs.emplace_back(imu_buf.front());                                             //得到本次IMU测量数据的地址，并在IMU数据缓存器中删除对应IMU测量数据的地址
            imu_buf.pop();
        }
        IMUs.emplace_back(imu_buf.front());                                                 //将第一个时间戳超出图像时间戳的IMU数据也打包进数组信息当中（方便进行线性插值，因为相机与IMU之间是异步的）
        if (IMUs.empty())                                                                   //若得到的IMU数据为空，则打印提示信息
            ROS_WARN("no imu between two image");

        std::vector<sensor_msgs::ImuConstPtr> DVLs;                                         //DVL测量数据地址容器
        while ((!dvl_buf.empty()) && (dvl_buf.front()->header.stamp.toSec() < img_msg->header.stamp.toSec() + DVL_SYN_MARKING_TIME_THRESHOLD))     //将与本图像帧相关的DVL帧打包
        {
            DVLs.emplace_back(dvl_buf.front());                                             //得到DVL数据并在缓存器中删除对应指针
            dvl_buf.pop();
        }

        std::pair<std::vector<sensor_msgs::ImuConstPtr>,std::vector<sensor_msgs::ImuConstPtr>> IMU_DVL;     //IMU和DVL数据联合体
        IMU_DVL.first = IMUs;                                                               //分别记录IMU和DVL数据
        IMU_DVL.second = DVLs;

        measurements.emplace_back(IMU_DVL, img_msg);                                        //将打包好的数据地址加入返回数组当中
    }
    return measurements;
}

void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg)                                  //IMU测量数据的回调函数
{
    if (imu_msg->header.stamp.toSec() <= last_imu_t)                                        //若最新IMU数据的时间戳早于上一个数据的时间戳，则打印输出错误信息并直接返回
    {
        ROS_WARN("imu message in disorder!");
        return;
    }
    last_imu_t = imu_msg->header.stamp.toSec();                                             //更新最新存入IMU数据缓存器的数据时间戳

    m_buf.lock();                                                                           //缓存器加锁
    imu_buf.push(imu_msg);                                                                  //将IMU的测量数据存入IMU数据缓存器中
    m_buf.unlock();                                                                         //缓冲器解锁
    con.notify_one();                                                                       //通知处理函数进行处理

    {
        std::lock_guard<std::mutex> lg(m_state);                                            //估计器读操作的锁定（防止处理函数线程竞争）
        predict(imu_msg);                                                                   //按IMU的测量数据进行位姿的预测
        std_msgs::Header header = imu_msg->header;                                          //得到IMU测量数据的头信息
        header.frame_id = "world";                                                          //参考坐标系置为世界坐标
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)                     //若估计器的状态是非线性优化阶段
            pubLatestOdometry(tmp_P, tmp_Q, tmp_V, header);                                 //则发布最新（预测）的载具位姿
    }
}

void dvl_callback(const sensor_msgs::ImuConstPtr &dvl_msg)                                  //DVL测量数据的回调函数
{
    if (dvl_msg->header.stamp.toSec() <= last_dvl_t)                                        //若最新DVL数据的时间戳早于上一个数据的时间戳，则打印输出错误信息并直接返回
    {
        ROS_WARN("dvl message in disorder!");
        return;
    }
    if (dvl_msg->orientation.x == 0)                                                        //检测该DVL数据是否能够被使用
    {
        ROS_DEBUG("the dvl data can't be used!");
        return;
    }
    if ((dvl_msg->header.stamp.toSec() - last_dvl_t) <= 2*DVL_SYN_MARKING_TIME_THRESHOLD)   //防止同一帧图像与多个DVL数据时间同步，对DVL数据进行过滤
    {
        ROS_WARN("dvl message is too close to last dvl message!");
        return;
    }

    last_dvl_t = dvl_msg->header.stamp.toSec();                                             //更新最新存入DVL数据缓存器的数据时间戳

    if (last_valid_dvl_t == 0)                                                              //若该DVL数据是第一个合法的测量数据，则更新第一个合法DVL数据的时间戳
    {
        last_valid_dvl_t = last_dvl_t;
    }

    m_buf.lock();                                                                           //数据缓存器加锁
    ++num_of_dvl_msg;
    //ROS_INFO("num of dvl msg received:%d", num_of_dvl_msg);
    dvl_buf.push(dvl_msg);                                                                  //将DVL数据缓存进DVL数据缓存器
    m_buf.unlock();
    con.notify_one();                                                                       //通知处理线程进行数据处理
}

void feature_callback(const sensor_msgs::PointCloudConstPtr &feature_msg)                   //图像特征点数据的回调函数（不要第一帧数据）
{
    if (!init_feature)                                                                      //若还没有第一帧数据，则将标志位置为存在第一帧数据后直接返回
    {
        //skip the first detected feature, which doesn't contain optical flow speed
        init_feature = 1;
        return;
    }
    m_buf.lock();                                                                           //数据缓存器加锁
    feature_buf.push(feature_msg);                                                          //将特征点数据缓存进图像特征点数据缓存器
    m_buf.unlock();
    con.notify_one();                                                                       //通知处理线程进行数据处理
}

void restart_callback(const std_msgs::BoolConstPtr &restart_msg)                            //处理视觉追踪丢失信号的回调函数（重置估计器，在VID-SLAM中可以不使用）
{
    if (restart_msg->data == true)                                                          //若需要进行重置
    {
        ROS_WARN("restart the estimator!");                                                 //打印输出错误信息
        m_buf.lock();                                                                       //锁住缓存器
        while(!feature_buf.empty())                                                         //清空特征点数据、IMU数据和DVL数据缓存器
            feature_buf.pop();
        while(!imu_buf.empty())
            imu_buf.pop();
        while(!dvl_buf.empty())
            dvl_buf.pop();
        m_buf.unlock();                                                                     //数据缓存器解锁
        m_estimator.lock();                                                                 //锁住估计器
        estimator.clearState();                                                             //将估计器进行复位
        estimator.setParameter();                                                           //初始化估计器
        m_estimator.unlock();                                                               //解锁估计器
        current_time = -1;                                                                  //将当前图像时间戳和IMU数据时间戳进行复位
        last_imu_t = 0;
    }
    return;
}

void relocalization_callback(const sensor_msgs::PointCloudConstPtr &points_msg)             //重定位信息的回调函数
{
    //printf("relocalization callback! \n");
    m_buf.lock();                                                                           //数据缓存器加锁
    relo_buf.push(points_msg);                                                              //将重定位信息缓存进重定位数据缓存器
    m_buf.unlock();                                                                         //解锁数据缓存器
}

// thread: visual-inertial-DVL odometry
void process()                                                                              //里程计处理函数
{
    while (true)                                                                            //循环执行处理函数
    {
        std::vector<std::pair<std::pair<std::vector<sensor_msgs::ImuConstPtr>,std::vector<sensor_msgs::ImuConstPtr>>, sensor_msgs::PointCloudConstPtr>> measurements;        //各传感器测量数据
        std::unique_lock<std::mutex> lk(m_buf);                                             //锁住数据缓冲器
        con.wait(lk, [&]
                 {
                    return (measurements = getMeasurements()).size() != 0;
                 });                                                                        //利用lambda表达式及引用的操作方式得到缓存器数据，并判断缓存器数据中的个数，若数据为空，则继续阻塞
        lk.unlock();                                                                        //若有打包好的数据，则开始进行处理，并解锁数据缓存器
        m_estimator.lock();                                                                 //锁住估计器（不允许其他线程修改估计器的状态，系统中重置信号可能将估计器进行置位）
        for (auto &measurement : measurements)                                              //遍历打包好的数据包
        {
            auto img_msg = measurement.second;                                              //得到图像特征点数据
            double dx = 0, dy = 0, dz = 0, rx = 0, ry = 0, rz = 0;
            double img_t = img_msg->header.stamp.toSec() + estimator.td;                    //得到图像数据的时间戳
            TicToc t_all;
            for (auto &imu_msg : measurement.first.first)                                   //遍历该图像对应的IMU测量数据
            {
                double t = imu_msg->header.stamp.toSec();                                   //得到IMU测量数据的时间戳
                if (t <= img_t)                                                             //若IMU的时间戳小于等于图像的时间戳，即在图像时间戳之前的IMU数据
                { 
                    if (current_time < 0)                                                   //若为第一帧图像的数据，则将持续时间置为0（第一帧图像的预积分对象不会参与优化和约束，因此不会影响系统）
                        current_time = t;
                    double dt = t - current_time;                                           //得到与上次IMU测量数据的时间差
                    ROS_ASSERT(dt >= 0);                                                    //时间差必须大于等于0
                    current_time = t;                                                       //更新最新一次预积分处理的IMU数据的时间戳
                    if (dt == 0)
                        continue;
                    dx = imu_msg->linear_acceleration.x;                                    //得到IMU测量数据的加速度和角速度的值
                    dy = imu_msg->linear_acceleration.y;
                    dz = imu_msg->linear_acceleration.z;
                    rx = imu_msg->angular_velocity.x;
                    ry = imu_msg->angular_velocity.y;
                    rz = imu_msg->angular_velocity.z;

                    estimator.processIMU(dt, Vector3d(dx, dy, dz), Vector3d(rx, ry, rz));   //估计器处理IMU测量数据（进行预积分）
                    //printf("imu: dt:%f a: %f %f %f w: %f %f %f\n",dt, dx, dy, dz, rx, ry, rz);
                }
                else                                                                        //若IMU数据的时间戳大于图像时间戳（即数据包IMU数据的最后一个IMU数据，用于线性插值来进行IMU和图像的时间对齐）
                {
                    double dt_1 = img_t - current_time;                                     //得到图像数据与上一个IMU测量数据的时间差
                    double dt_2 = t - img_t;                                                //得到该IMU数据与图像数据之间的时间差
                    current_time = img_t;                                                   //更新上一个IMU数据的时间戳（这里是线性插值出来的IMU数据，为虚拟IMU数据时间戳，实际上为图像的时间戳）
                    ROS_ASSERT(dt_1 >= 0);                                                  //两个时间段必须不为负
                    ROS_ASSERT(dt_2 >= 0);
                    ROS_ASSERT(dt_1 + dt_2 > 0);                                            //两个时间段之和为正
                    double w1 = dt_2 / (dt_1 + dt_2);                                       //得到插值需要的权重
                    double w2 = dt_1 / (dt_1 + dt_2);
                    dx = w1 * dx + w2 * imu_msg->linear_acceleration.x;                     //进行IMU数据的线性插值，得到虚拟的加速度和角速度的值
                    dy = w1 * dy + w2 * imu_msg->linear_acceleration.y;
                    dz = w1 * dz + w2 * imu_msg->linear_acceleration.z;
                    rx = w1 * rx + w2 * imu_msg->angular_velocity.x;
                    ry = w1 * ry + w2 * imu_msg->angular_velocity.y;
                    rz = w1 * rz + w2 * imu_msg->angular_velocity.z;

                    estimator.processIMU(dt_1, Vector3d(dx, dy, dz), Vector3d(rx, ry, rz)); //估计器处理IMU数据（进行预积分）
                    //printf("dimu: dt:%f a: %f %f %f w: %f %f %f\n",dt_1, dx, dy, dz, rx, ry, rz);
                }
            }

            std::vector<sensor_msgs::ImuConstPtr> dvl_valid_msgs;                           //通过异常检测后的DVL测量数据
            if (measurement.first.second.empty())                                           //若该数据包没有DVL测量数据，则直接清空有效DVL测量数据
            {
                dvl_valid_msgs.clear();
            }
            else
            {
                dvl_valid_msgs.clear();                                                     //初始化容纳有效DVL测量数据的容器
                for (int i = 0; i < measurement.first.second.size(); i++)                   //遍历DVL测量数据
                {
                    double dvl_t = measurement.first.second[i]->header.stamp.toSec();       //得到该DVL测量数据的时间戳

                    if (((last_image_time + MIN_PRE_INTEGRATION_TIME) < dvl_t && dvl_t < (img_t - MIN_PRE_INTEGRATION_TIME)) || ((img_t - DVL_SYN_MARKING_TIME_THRESHOLD) < dvl_t && dvl_t < (img_t + DVL_SYN_MARKING_TIME_THRESHOLD)))
                    {                                                                       //若该DVL数据与前后两帧图像的时间间隔均大于最小预积分时间（DV-asyn帧），或者DVL时间戳位于图像同步标记的时间区间（DV-syn帧）
                        
                        if (dvl_t == last_valid_dvl_t)                                      //若该DVL数据是估计器接收到的第一个测量数据，则直接存入到有效DVL测量数据容器中
                        {
                            dvl_valid_msgs.emplace_back(measurement.first.second[i]);
                            last_dvl.x() = measurement.first.second[i]->linear_acceleration.x;
                            last_dvl.y() = measurement.first.second[i]->linear_acceleration.y;
                            last_dvl.z() = measurement.first.second[i]->linear_acceleration.z;
                        } 
                        else
                        {
                            double dt = dvl_t - last_valid_dvl_t;                           //计算该DVL数据与上一个有效DVL数据之间的时间间隔
                            assert(dt > 0);                                                 //时间间隔必须大于0
                            Vector3d dvl_m, dvl_vi, last_dvl_vi;                            //该DVL测量数据的测量值；在IMU坐标系中该DVL测量数据的测量值；上一个通过异常检测的DVL测量数据在IMU坐标系中的测量值
                            dvl_m.x() = measurement.first.second[i]->linear_acceleration.x; //得到该DVL测量数据的测量值
                            dvl_m.y() = measurement.first.second[i]->linear_acceleration.y;
                            dvl_m.z() = measurement.first.second[i]->linear_acceleration.z;

                            dvl_vi = estimator.rid * dvl_m;                                 //计算得到该DVL测量数据在IMU坐标系中的速度测量值
                            last_dvl_vi = estimator.rid * last_dvl;                         //计算上一个通过异常检测的DVL测量数据在IMU坐标系中的测量值

                            double acc_x_dvl = (dvl_vi.x() - last_dvl_vi.x())/dt;           //计算各坐标轴的上的加速度
                            double acc_y_dvl = (dvl_vi.y() - last_dvl_vi.y())/dt;
                            double acc_z_dvl = (dvl_vi.z() - last_dvl_vi.z())/dt;

                            //ROS_INFO("DVL_ax: %f, DVL_ay: %f, DVL_az: %f", acc_x_dvl, acc_y_dvl, acc_z_dvl);
                            //ROS_INFO("IMU_ax: %f, IMU_ay: %f, IMU_az: %f", estimator.acc_for_dvl.x(), estimator.acc_for_dvl.y(), estimator.acc_for_dvl.z());

                            if ((DVL_ABNORMAL_DETECTION_FLAG == 0) || (abs(estimator.acc_for_dvl.x() - acc_x_dvl) < DVL_AB_DE_THRESHOLD_X && abs(estimator.acc_for_dvl.y() - acc_y_dvl) < DVL_AB_DE_THRESHOLD_Y && abs(estimator.acc_for_dvl.z() - acc_z_dvl) < DVL_AB_DE_THRESHOLD_Z))
                            {                                                               //对DVL数据进行异常检测判断
                                dvl_valid_msgs.emplace_back(measurement.first.second[i]);   //若DVL数据是有效的，则记录对应测量数据
                                last_dvl = dvl_m;
                                last_valid_dvl_t = dvl_t;
                            }
                        }
                    }      
                }
            }

            int dvl_num = dvl_valid_msgs.size();                                            //得到异常检测后的dvl消息数量
            num_of_dvl_valid = num_of_dvl_valid + dvl_num;                                  
            //std::cout << "valid dvl num:    " << num_of_dvl_valid << std:: endl;

            if (dvl_num == 0)                                                               //若异常检测后的DVL的数据为空
                estimator.processEmptyDvl();                                                //估计器执行空DVL数据的对应操作
            else                                                                            //若异常检测后的DVL数据不为空
            {
                if (estimator.solver_flag == Estimator::SolverFlag::INITIAL)                //若估计器处于初始化阶段，则不对DVL数据进行处理，估计器执行空DVL数据的对应操作
                {
                    estimator.processEmptyDvl();
                }
                else                                                                        //若估计器初始化完成
                {
                    Vector3d lin_acc[dvl_num];                                              //DVL数据对应时刻的IMU线性加速度
                    Vector3d lin_gyr[dvl_num];                                              //DVL数据对应时刻的IMU角速度
                    bool is_syn_to_image[dvl_num];                                          //DVL数据是否是DV-syn帧的标志位（true是，false不是）
                    bool image_has_syn_dvl = false;                                         //本图像帧是有同步的DV-syn帧的标志位（true有，false没有）

                    vector<double> dvl_dt_buf[dvl_num];                                     //DVL帧对应预积分的时间间隔缓存器
                    vector<Vector3d> dvl_acc_buf[dvl_num];                                  //DVL帧对应预积分的线性加速度缓存器
                    vector<Vector3d> dvl_gyr_buf[dvl_num];                                  //DVL帧对应预积分的角速度缓存器

                    Vector3d dvl_measurement_buf[dvl_num];                                  //DVL速度测量值缓存器
                    Vector3d dvl_angular_velocity_buf[dvl_num];                             //DVL帧对应时刻的IMU测量角速度
                    Vector3d dvl_time_acc_buf[dvl_num];                                     //DVL帧对应时刻的IMU测量加速度

                    double ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
                    double processed_imu_time = last_image_time;                            //构造DVL帧对应预积分时已经处理到的IMU数据时间戳
                    Vector3d acc_begin = last_acc;                                          //利用上一帧图像对应的IMU测量加速度和角速度初始化相关参数（DVL帧对应预积分的头加速度和角速度）
                    Vector3d gyr_begin = last_gyr;  

                    for (int i = 0; i < dvl_num; i++)                                       //遍历合法的DVL帧数据
                    {
                        double dvl_time = dvl_valid_msgs[i]->header.stamp.toSec();          //得到DVL数据的时间戳

                        dvl_measurement_buf[i].x()= dvl_valid_msgs[i]->linear_acceleration.x;                   //缓存该DVL数据的速度测量值
                        dvl_measurement_buf[i].y()= dvl_valid_msgs[i]->linear_acceleration.y;
                        dvl_measurement_buf[i].z()= dvl_valid_msgs[i]->linear_acceleration.z;
                        
                        if ((dvl_time > img_t - DVL_SYN_MARKING_TIME_THRESHOLD)&&(dvl_time < img_t + DVL_SYN_MARKING_TIME_THRESHOLD))         //若该DVL帧位于本图像帧的同步标记的时间区间中（DV-syn帧）
                        {
                            if (i == 0)                                                     //若该DVL帧是DVL合法数据的第一帧
                            {
                                lin_acc[i] = acc_begin;                                     //得到该DVL对应IMU预积分的初始线性加速度和角速度测量值
                                lin_gyr[i] = gyr_begin;
                                is_syn_to_image[i] = true;                                  //将该DVL帧与图像同步标志置为真

                                dvl_dt_buf[i] = estimator.dt_buf[estimator.frame_count];                        //构建该DVL对应的IMU预积分的时间间隔缓存数据（由于是第一帧，因此该IMU与图像对应的IMU预积分相同）
                                dvl_acc_buf[i] = estimator.linear_acceleration_buf[estimator.frame_count];      //构建该DVL对应的IMU预积分的线性加速度缓存数据
                                dvl_gyr_buf[i] = estimator.angular_velocity_buf[estimator.frame_count];         //构建该DVL对应的IMU预积分的角速度缓存数据

                                dvl_angular_velocity_buf[i] = estimator.gyr_0;              //得到DVL帧对应时刻的IMU的测量角速度和线性加速度
                                dvl_time_acc_buf[i] = estimator.acc_0;
                            }
                            else
                            {
                                lin_acc[i] = acc_begin;                                     //得到该DVL对应IMU预积分的初始线性加速度和角速度测量值
                                lin_gyr[i] = gyr_begin;
                                is_syn_to_image[i] = true;                                  //将该帧的同步标志置为真

                                for (auto &imu_msg : measurement.first.first)               //遍历该图像对应的IMU测量数据
                                {
                                    double t = imu_msg->header.stamp.toSec();               //得到IMU数据的时间戳
                                    if (t <= processed_imu_time)                            //若该IMU数据已经被处理过则跳过
                                        continue;
                                
                                    if (t <= img_t)                                         //若IMU的时间戳在图像时间戳之前（即不需要线性插值来生成IMU数据）
                                    { 
                                        double dt = t - processed_imu_time;                 //得到该IMU测量数据与上个IMU测量数据的时间差
                                        ROS_ASSERT(dt >= 0);                                //时间差必须大于等于0
                                        processed_imu_time = t;                             //更新构造DVL帧对应预积分时已经处理到的IMU数据时间戳
                                        if (dt == 0)                                        //若时间差为0，则跳过
                                            continue;

                                        ax = imu_msg->linear_acceleration.x;                //得到该IMU测量数据的具体加速度和角速度的值
                                        ay = imu_msg->linear_acceleration.y;
                                        az = imu_msg->linear_acceleration.z;
                                        gx = imu_msg->angular_velocity.x;
                                        gy = imu_msg->angular_velocity.y;
                                        gz = imu_msg->angular_velocity.z;

                                        dvl_dt_buf[i].push_back(dt);                        //在DVL对应的IMU预积分的时间间隔缓存数据中记录该IMU测量时间间隔
                                        dvl_acc_buf[i].push_back(Vector3d(ax, ay, az));     //在DVL对应的IMU预积分的加速度缓存数据中记录该IMU加速度测量
                                        dvl_gyr_buf[i].push_back(Vector3d(gx, gy, gz));     //在DVL对应的IMU预积分的角速度缓存数据中记录该IMU角速度测量
                                        acc_begin = Vector3d(ax, ay, az);                   //更新DVL对应IMU预积分的初始线性加速度和角速度测量值
                                        gyr_begin = Vector3d(gx, gy, gz);

                                        if (t == img_t)                                     //若该IMU测量数据时间戳与图像时间戳相同
                                        {
                                            dvl_angular_velocity_buf[i] = Vector3d(gx, gy, gz);                 //缓存该DVL帧对应时刻的IMU测量角速度和加速度后，停止继续处理DVL数据（一个图像帧只能有一个同步的DVL帧）
                                            dvl_time_acc_buf[i] = Vector3d(ax, ay, az);
                                            break;
                                        }
                                    }
                                    else                                                    //若IMU数据的时间戳大于图像时间戳（即数据包IMU数据的最后一个IMU数据，用于线性插值来进行IMU和图像的时间对齐）
                                    {
                                        double dt_1 = img_t - processed_imu_time;           //得到同步的图像数据与上个IMU测量数据的时间差
                                        double dt_2 = t - img_t;                            //得到该IMU数据与图像数据之间的时间差
                                        processed_imu_time = img_t;                         //更新构造DVL帧对应预积分时已经处理到的IMU数据时间戳（这里是线性插值出来的IMU数据，为虚拟IMU数据时间戳，实际上为图像的时间戳）
                                        ROS_ASSERT(dt_1 >= 0);                              //两个时间段必须不为负
                                        ROS_ASSERT(dt_2 >= 0);
                                        ROS_ASSERT(dt_1 + dt_2 > 0);                        //两个时间段之和为正
                                        double w1 = dt_2 / (dt_1 + dt_2);                   //计算得到插值需要的权重
                                        double w2 = dt_1 / (dt_1 + dt_2);

                                        ax = w1 * ax + w2 * imu_msg->linear_acceleration.x; //进行IMU数据的插值，计算得到虚拟的加速度和角速度的值
                                        ay = w1 * ay + w2 * imu_msg->linear_acceleration.y;
                                        az = w1 * az + w2 * imu_msg->linear_acceleration.z;
                                        gx = w1 * gx + w2 * imu_msg->angular_velocity.x;
                                        gy = w1 * gy + w2 * imu_msg->angular_velocity.y;
                                        gz = w1 * gz + w2 * imu_msg->angular_velocity.z;

                                        dvl_dt_buf[i].push_back(dt_1);                      //在DVL对应的IMU预积分的时间间隔缓存数据中记录该IMU测量时间间隔
                                        dvl_acc_buf[i].push_back(Vector3d(ax, ay, az));     //在DVL对应的IMU预积分的加速度缓存数据中记录该IMU加速度测量
                                        dvl_gyr_buf[i].push_back(Vector3d(gx, gy, gz));     //在DVL对应的IMU预积分的角速度缓存数据中记录该IMU角速度测量
                                        acc_begin = Vector3d(ax, ay, az);                   //更新DVL对应IMU预积分的初始线性加速度和角速度测量值
                                        gyr_begin = Vector3d(gx, gy, gz);  

                                        dvl_angular_velocity_buf[i] = Vector3d(gx, gy, gz); //缓存该DVL帧对应时刻的IMU测量角速度和加速度后，结束该IMU预积分数据的缓存构造
                                        dvl_time_acc_buf[i] = Vector3d(ax, ay, az);
                                        break;
                                    }
                                }
                            }
                            image_has_syn_dvl = true;                                       //本图像帧是有同步的DV-syn帧的标志位置为真
                        }
                        else                                                                //若DVL帧是DV-asyn帧
                        {
                            lin_acc[i] = acc_begin;                                         //得到该DVL对应IMU预积分的初始线性加速度和角速度测量值
                            lin_gyr[i] = gyr_begin;
                            is_syn_to_image[i] = false;                                     //将该DVL帧与图像同步标志置为假

                            for (auto &imu_msg : measurement.first.first)                   //遍历该图像对应的IMU测量数据
                            {
                                double t = imu_msg->header.stamp.toSec();                   //得到IMU数据的时间戳
                                if (t <= processed_imu_time)                                //若该IMU数据已经被处理过则跳过
                                    continue;
                            
                                if (t <= dvl_time)                                          //若IMU的时间戳小于等于DVL帧的时间戳，即是DVL帧之前需要进行预积分的IMU数据
                                { 
                                    double dt = t - processed_imu_time;                     //得到该IMU测量数据与上个IMU测量数据的时间差
                                    ROS_ASSERT(dt >= 0);                                    //时间差必须大于等于0
                                    processed_imu_time = t;                                 //更新构造DVL帧对应预积分时已经处理到的IMU数据时间戳
                                    if (dt == 0)                                            //若时间间隔为0，则跳过
                                        continue;

                                    ax = imu_msg->linear_acceleration.x;                    //得到该IMU测量数据的具体加速度和角速度的值
                                    ay = imu_msg->linear_acceleration.y;
                                    az = imu_msg->linear_acceleration.z;
                                    gx = imu_msg->angular_velocity.x;
                                    gy = imu_msg->angular_velocity.y;
                                    gz = imu_msg->angular_velocity.z;

                                    dvl_dt_buf[i].push_back(dt);                            //在DVL对应的IMU预积分的时间间隔缓存数据中记录该IMU测量时间间隔
                                    dvl_acc_buf[i].push_back(Vector3d(ax, ay, az));         //在DVL对应的IMU预积分的加速度缓存数据中记录该IMU加速度测量
                                    dvl_gyr_buf[i].push_back(Vector3d(gx, gy, gz));         //在DVL对应的IMU预积分的角速度缓存数据中记录该IMU角速度测量
                                    acc_begin = Vector3d(ax, ay, az);                       //更新DVL对应IMU预积分的初始线性加速度和角速度测量值
                                    gyr_begin = Vector3d(gx, gy, gz);

                                    if (t == dvl_time)                                      //若该IMU测量数据时间戳与DVL帧时间戳相同
                                    {
                                        dvl_angular_velocity_buf[i] = Vector3d(gx, gy, gz); //缓存该DVL帧对应时刻的IMU测量角速度和加速度后，结束该IMU预积分数据的缓存构造
                                        dvl_time_acc_buf[i] = Vector3d(ax, ay, az);
                                        break;
                                    }
                                }
                                else                                                        //若IMU数据的时间戳大于DVL帧时间戳（即数据包IMU数据的最后一个IMU数据，用于线性插值来进行时间对齐）
                                {
                                    double dt_1 = dvl_time - processed_imu_time;            //得到DVL帧数据与上一个IMU测量数据的时间差
                                    double dt_2 = t - dvl_time;                             //得到该IMU数据与DVL帧数据之间的时间差
                                    processed_imu_time = dvl_time;                          //更新构造DVL帧对应预积分时已经处理到的IMU数据时间戳
                                    ROS_ASSERT(dt_1 >= 0);                                  //两个时间段必须不为负
                                    ROS_ASSERT(dt_2 >= 0);
                                    ROS_ASSERT(dt_1 + dt_2 > 0);                            //两个时间段之和为正
                                    double w1 = dt_2 / (dt_1 + dt_2);                       //得到插值需要的权重
                                    double w2 = dt_1 / (dt_1 + dt_2);

                                    ax = w1 * ax + w2 * imu_msg->linear_acceleration.x;     //进行IMU数据的插值，计算得到虚拟的加速度和角速度的值
                                    ay = w1 * ay + w2 * imu_msg->linear_acceleration.y;
                                    az = w1 * az + w2 * imu_msg->linear_acceleration.z;
                                    gx = w1 * gx + w2 * imu_msg->angular_velocity.x;
                                    gy = w1 * gy + w2 * imu_msg->angular_velocity.y;
                                    gz = w1 * gz + w2 * imu_msg->angular_velocity.z;

                                    dvl_dt_buf[i].push_back(dt_1);                          //在DVL对应的IMU预积分的时间间隔缓存数据中记录该IMU测量时间间隔
                                    dvl_acc_buf[i].push_back(Vector3d(ax, ay, az));         //在DVL对应的IMU预积分的加速度缓存数据中记录该IMU加速度测量
                                    dvl_gyr_buf[i].push_back(Vector3d(gx, gy, gz));         //在DVL对应的IMU预积分的角速度缓存数据中记录该IMU角速度测量
                                    acc_begin = Vector3d(ax, ay, az);                       //更新DVL对应IMU预积分的初始线性加速度和角速度测量值
                                    gyr_begin = Vector3d(gx, gy, gz);  

                                    dvl_angular_velocity_buf[i] = Vector3d(gx, gy, gz);     //缓存该DVL帧对应时刻的IMU测量角速度和加速度后，结束该IMU预积分构造
                                    dvl_time_acc_buf[i] = Vector3d(ax, ay, az);
                                    break;
                                }
                            }    
                        }
                    }

                    Vector3d image_vid_acc_begin = last_acc;                                //该图像预积分初始加、角速度初始化
                    Vector3d image_vid_gyr_begin = last_gyr;

                    vector<double> image_vid_integration_dt_buf;                            //该图像帧对应IMU预积分的时间间隔缓存数据
                    vector<Vector3d> image_vid_integration_acc_buf;                         //该图像帧对应的IMU预积分的加速度缓存数据
                    vector<Vector3d> image_vid_integration_gyr_buf;                         //该图像帧对应的IMU预积分的角速度缓存数据

                    if (is_syn_to_image[0] == true)                                         //若DVL帧只有一帧，且与该图像帧同步（则图像预积分与该DVL帧的预积分相同）
                    {
                        image_vid_integration_dt_buf = dvl_dt_buf[0];                       //在该图像帧对应IMU预积分的相关缓存数据直接复制同步的DVL帧的缓存数据
                        image_vid_integration_acc_buf = dvl_acc_buf[0];
                        image_vid_integration_gyr_buf = dvl_gyr_buf[0];
                    }
                    else                                                                    //若该区间的第一个DVL帧不是同步帧
                    {
                        if (is_syn_to_image[dvl_num - 1] == true)                           //若该区间的最后一个DVL帧是同步帧
                        {
                            image_vid_integration_dt_buf = dvl_dt_buf[dvl_num - 1];         //在该图像帧对应IMU预积分的相关缓存数据直接复制同步的DVL帧的缓存数据
                            image_vid_integration_acc_buf = dvl_acc_buf[dvl_num -1];
                            image_vid_integration_gyr_buf = dvl_gyr_buf[dvl_num - 1];

                            image_vid_acc_begin = lin_acc[dvl_num - 1];                     //记录该图像预积分的初始IMU加速度和角速度测量值
                            image_vid_gyr_begin = lin_gyr[dvl_num - 1];
                        }
                        else                                                                //若该区间的最后一个DVL帧不是同步帧
                        {
                            double dvl_time = dvl_valid_msgs[dvl_num - 1]->header.stamp.toSec();                //得到最后一个DVL帧对应的时间戳

                            image_vid_acc_begin = dvl_time_acc_buf[dvl_num - 1];            //将最后一个DVL帧对应时间的IMU加速度和角速度作为图像预积分的初始加速度和角速度
                            image_vid_gyr_begin = dvl_angular_velocity_buf[dvl_num - 1];

                            double time_pass = dvl_time;                                    //图像预积分已经处理完成的IMU测量时刻

                            for (auto &imu_msg : measurement.first.first)                   //遍历该图像对应的IMU测量数据
                            {
                                double t = imu_msg->header.stamp.toSec();                   //得到IMU数据的时间戳
                                if (t <= dvl_time)                                          //若该IMU数据在最后一个DVL帧之前，则跳过
                                    continue;
                            
                                if (t <= img_t)                                             //若IMU的时间戳小于等于图像的时间戳，即在图像时间戳之前的IMU数据
                                { 
                                    double dt = t - time_pass;                              //得到与上次IMU测量数据的时间差
                                    ROS_ASSERT(dt >= 0);                                    //时间差必须大于等于0
                                    time_pass = t;                                          //更新图像预积分已经处理完成的IMU测量时刻
                                    if (dt == 0)                                            //若时间间隔等于0，则跳过
                                        continue;

                                    ax = imu_msg->linear_acceleration.x;                    //得到IMU测量数据的具体加速度和角速度的值
                                    ay = imu_msg->linear_acceleration.y;
                                    az = imu_msg->linear_acceleration.z;
                                    gx = imu_msg->angular_velocity.x;
                                    gy = imu_msg->angular_velocity.y;
                                    gz = imu_msg->angular_velocity.z;

                                    image_vid_integration_dt_buf.push_back(dt);                                 //该图像帧对应IMU预积分的时间间隔缓存数据中缓存该数据
                                    image_vid_integration_acc_buf.push_back(Vector3d(ax, ay, az));              //该图像帧对应IMU预积分的加速度缓存数据中缓存该数据
                                    image_vid_integration_gyr_buf.push_back(Vector3d(gx, gy, gz));              //该图像帧对应IMU预积分的角速度缓存数据中缓存该数据
                                    
                                    if (t == img_t)                                         //若该IMU测量时间戳与图像时间戳相同，则停止该预积分的缓存数据构造
                                    {
                                        break;
                                    }
                                }
                                else                                                        //若IMU数据的时间戳大于图像时间戳（即数据包IMU数据的最后一个IMU数据，用于线性插值来进行IMU和图像的时间对齐）
                                {
                                    double dt_1 = img_t - time_pass;                        //得到图像数据与已经处理完成的IMU测量数据的时间差
                                    double dt_2 = t - img_t;                                //得到该IMU数据与图像数据之间的时间差
                                    time_pass = img_t;                                      //更新图像预积分已经处理完成的IMU测量时刻
                                    ROS_ASSERT(dt_1 >= 0);                                  //两个时间段必须不为负
                                    ROS_ASSERT(dt_2 >= 0);
                                    ROS_ASSERT(dt_1 + dt_2 > 0);                            //两个时间段之和为正
                                    double w1 = dt_2 / (dt_1 + dt_2);                       //得到插值需要的权重
                                    double w2 = dt_1 / (dt_1 + dt_2);

                                    ax = w1 * ax + w2 * imu_msg->linear_acceleration.x;     //进行IMU数据的插值，得到虚拟的加速度和角速度的值
                                    ay = w1 * ay + w2 * imu_msg->linear_acceleration.y;
                                    az = w1 * az + w2 * imu_msg->linear_acceleration.z;
                                    gx = w1 * gx + w2 * imu_msg->angular_velocity.x;
                                    gy = w1 * gy + w2 * imu_msg->angular_velocity.y;
                                    gz = w1 * gz + w2 * imu_msg->angular_velocity.z;

                                    image_vid_integration_dt_buf.push_back(dt_1);                               //该图像帧对应IMU预积分的时间间隔缓存数据中缓存该数据
                                    image_vid_integration_acc_buf.push_back(Vector3d(ax, ay, az));              //该图像帧对应IMU预积分的加速度缓存数据中缓存该数据
                                    image_vid_integration_gyr_buf.push_back(Vector3d(gx, gy, gz));              //该图像帧对应IMU预积分的角速度缓存数据中缓存该数据

                                    break;                                                  //停止该预积分的缓存数据构造
                                }
                            }
                        }
                    }

                    for (int i = 0; i < dvl_num; i++)                                       //遍历DVL帧
                    {                                                                       //处理每一帧DVL帧数据（构造IMU积分，DVL帧管理器构建该DVL帧的相关属性等）
                        estimator.processDVL(lin_acc[i], lin_gyr[i], is_syn_to_image[i], 
                                                dvl_dt_buf[i], dvl_acc_buf[i], dvl_gyr_buf[i], 
                                                dvl_measurement_buf[i], dvl_angular_velocity_buf[i], dvl_valid_msgs[i]->header);                           
                    }
                                                                                            //构建该图像帧对应的IMU预积分
                    estimator.processImgVidPreIntegration(image_vid_acc_begin, image_vid_gyr_begin, image_has_syn_dvl, dvl_num, 
                                                                image_vid_integration_dt_buf, image_vid_integration_acc_buf, image_vid_integration_gyr_buf);

                    //int syn = image_has_syn_dvl?1:0;
                    //ROS_INFO("dvl is syn: %d", syn);
                }
            }

            // set relocalization frame
            sensor_msgs::PointCloudConstPtr relo_msg = NULL;                                
            while (!relo_buf.empty())                                                       //若回环帧特征点云信息缓存器不为空
            {
                relo_msg = relo_buf.front();                                                //得到回环帧特征点云信息，并在缓存器中删除该回环帧特征点云信息
                relo_buf.pop();
            }
            if (relo_msg != NULL)                                                           //若有回环帧特征点云信息
            {
                vector<Vector3d> match_points;                                              //回环帧特征点世界坐标容器
                double frame_stamp = relo_msg->header.stamp.toSec();                        //得到检测到回环帧的时间戳
                for (unsigned int i = 0; i < relo_msg->points.size(); i++)                  //遍历回环帧的特征点
                {
                    Vector3d u_v_id;
                    u_v_id.x() = relo_msg->points[i].x;                                     //得到该特征点的在回环帧中的归一相机XY值
                    u_v_id.y() = relo_msg->points[i].y;
                    u_v_id.z() = relo_msg->points[i].z;                                     //得到该特征点的ID
                    match_points.push_back(u_v_id);                                         //在回环帧特征点世界坐标容器中插入该特征点在回环帧中的归一相机XY值、ID
                }
                Vector3d relo_t(relo_msg->channels[0].values[0], relo_msg->channels[0].values[1], relo_msg->channels[0].values[2]);             //得到回环帧的位姿信息
                Quaterniond relo_q(relo_msg->channels[0].values[3], relo_msg->channels[0].values[4], relo_msg->channels[0].values[5], relo_msg->channels[0].values[6]);
                Matrix3d relo_r = relo_q.toRotationMatrix();
                int frame_index;
                frame_index = relo_msg->channels[0].values[7];                                                  //得到有回环帧的窗口帧ID
                estimator.setReloFrame(frame_stamp, frame_index, match_points, relo_t, relo_r);                 //将回环帧设置为估计器的回环帧
            }

            TicToc t_s;                                                                     //开始计时（进行估计器的求解）
            map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> image;                 //本征图像特征信息<特征点ID，<相机ID（本系统只有相机ID0）,特征点的观测信息（归一相机坐标，像素坐标，速度）>>
            for (unsigned int i = 0; i < img_msg->points.size(); i++)                       //遍历本帧追踪到的特征点
            {
                int v = img_msg->channels[0].values[i] + 0.5;                               //C++系统强制转为int是直接舍弃小数，这里加0.5是四舍五入，但ID是整数，所以没有实际意义
                int feature_id = v / NUM_OF_CAM;                                            //得到特征点的ID
                int camera_id = v % NUM_OF_CAM;                                             //得到相机的ID（本系统只有一个ID-0）
                double x = img_msg->points[i].x;                                            //得到特征点的归一相机坐标
                double y = img_msg->points[i].y;
                double z = img_msg->points[i].z;
                double p_u = img_msg->channels[1].values[i];                                //得到特征点的像素坐标
                double p_v = img_msg->channels[2].values[i];
                double velocity_x = img_msg->channels[3].values[i];                         //得到特征点的像素速度
                double velocity_y = img_msg->channels[4].values[i];
                ROS_ASSERT(z == 1);
                Eigen::Matrix<double, 7, 1> xyz_uv_velocity;                                //该点观测信息进行打包
                xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
                image[feature_id].emplace_back(camera_id,xyz_uv_velocity);                  //在该图像帧的特征点观测信息中插入本特征点信息
            }
            int feature_num = img_msg->points.size();
            estimator.processImage(image, feature_num, dvl_num, img_msg->header);           //估计器处理图像数据
            last_image_time = img_t;                                                        //更新估计器最近一次处理的图像时间戳
            last_acc = Vector3d(dx, dy, dz);                                                //更新估计器最近一次处理的图像对应时间的IMU加速度和角速度
            last_gyr = Vector3d(rx, ry, rz);

            double whole_t = t_s.toc();                
            double t_all_cost = t_all.toc();            
            
            //ROS_INFO("image process time: %f, whole_t);
            //ROS_INFO("all process time: %f", t_all_cost);

            int track_num = estimator.f_manager.last_track_num;                             //计算该图像帧追踪到的图像特征点个数
            estimator.recordTrackFeatureNum(feature_num,track_num,img_msg->header);         //记录追踪到的特征点的情况

            printStatistics(estimator, whole_t);                                            //终端打印估计器融合优化后的相关信息
            std_msgs::Header header = img_msg->header;                                      //得到图像的头信息
            header.frame_id = "world";

            pubOdometry(estimator, header);                                                 //发布并文本记录里程计中最新帧的位姿信息，发布路径位姿、重定位路径位姿信息
            pubKeyPoses(estimator, header);                                                 //发布本次优化滑窗完成后窗口中关键帧世界坐标位置
            pubCameraPose(estimator, header);                                               //发布每次优化滑窗最新帧的相机位位姿信息及其可视化信息
            pubPointCloud(estimator, header);                                               //发布窗口中特征点世界坐标位置信息及边缘化特征点世界坐标位置信息
            pubTF(estimator, header);                                                       //广播最新帧坐标系到世界坐标系的转换关系（位姿）、相机到IMU坐标系之间的转换关系、发布相机与IMU之间的外参信息
            pubKeyframe(estimator);                                                         //发布滑窗中最后一个关键帧的位姿、发布滑窗中最后一个关键帧包含的点云信息（不含该帧起始的特征点）
            if (relo_msg != NULL)                                                           //若有回环消息
                pubRelocalization(estimator);                                               //发布回环优化后漂移信息
            //ROS_ERROR("end: %f, at %f", img_msg->header.stamp.toSec(), ros::Time::now().toSec());
        }
        m_estimator.unlock();                                                               //估计器状态更新完毕，释放写估计器互斥量
        m_buf.lock();                                                                       //锁住数据缓存器的互斥量
        m_state.lock();                                                                     //锁住读估计器的互斥量
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)                     //若估计器处于非线性优化阶段
            update();                                                                       //更新最新里程计利用IMU数据进行位姿预测值
        m_state.unlock();                                                                   //释放数据缓存器的互斥量
        m_buf.unlock();                                                                     //释放读估计器的互斥量
        
    }
}

int main(int argc, char **argv)                                                                                     //估计器主节点函数
{
    ros::init(argc, argv, "vid_slam_estimator");                                                                    //初始化节点
    ros::NodeHandle n("~");                                                                                         //设置节点句柄
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);                            //设置日志输出级别
    readParameters(n);                                                                                              //读取节点参数
    estimator.setParameter();                                                                                       //按读取的参数设置估计器的相关参数
#ifdef EIGEN_DONT_PARALLELIZE
    ROS_DEBUG("EIGEN_DONT_PARALLELIZE");
#endif
    ROS_WARN("waiting for image imu and dvl ...");                                                                  //打印输出提示信息

    registerPub(n);                                                                                                 //设置节点的各种发布器

    ros::Subscriber sub_imu = n.subscribe(IMU_TOPIC, 2000, imu_callback, ros::TransportHints().tcpNoDelay());       //订阅IMU消息，并设置IMU测量值的回调函数，设置短时间TCP减少时延
    ros::Subscriber sub_dvl = n.subscribe(DVL_TOPIC, 2000, dvl_callback, ros::TransportHints().tcpNoDelay());       //订阅DVL消息，并设置DVL测量值的回调函数，设置短时间TCP减少时延
    ros::Subscriber sub_image = n.subscribe("/feature_tracker/feature", 2000, feature_callback);                    //订阅光流追踪器，并设置特征点回调函数
    //ros::Subscriber sub_restart = n.subscribe("/feature_tracker/restart", 2000, restart_callback);                //在VID_SLAM中，可以选择在视觉追踪丢失时不重启估计器
    ros::Subscriber sub_relo_points = n.subscribe("/pose_graph/match_points", 2000, relocalization_callback);       //订阅回环模块回环帧特征点云信息，并设置重定位回调函数

    std::thread measurement_process{process};                                                                       //启动里程计求解线程
    ros::spin();                                                                                                    //循环执行回调函数

    return 0;
}
