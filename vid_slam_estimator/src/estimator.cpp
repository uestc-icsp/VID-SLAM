#include "estimator.h"

#define PIC_NOISE 3.0                                                                       //图像噪声的像素点宽度
#define CORRES_THRESHOLD 20                                                                 //初始化找与最新帧最大视差的特征点对数目门限
#define PARALLAX_THRESHOLD 10                                                               //初始化平均像素视差门限
#define MAX_PRE_INTEGRATION_TIME 10.0                                                       //预积分因子最大积分时间

#define MIN_FEATRUE_TRACK_NUM 2                                                             //异常检测时追踪的最少特征点数目
#define MAX_BIAS_ACC 2.5                                                                    //异常检测时加速度零偏最大值
#define MAX_BIAS_GYR 1.0                                                                    //异常检测时角速度零偏最大值
#define MAX_TRANS 15                                                                        //异常检测时最新帧与次新帧的距离最大值
#define MAX_Z_TRANS 10                                                                      //异常检测时最新帧与次新帧的垂直距离（Z轴）最大值
#define MAX_DELTA_ANGEL 50                                                                  //异常检测时最新帧与次新帧的角度偏移最大值

Estimator::Estimator(): f_manager{Rs}                                                       //估计器构造函数：将关键帧IMU旋转矩阵向量地址传给特征管理器
{
    ROS_INFO("init begins");                                                                //打印提升信息并初始化管理器中属性
    clearState();
}

void Estimator::setParameter()                                                              //设置估计器参数的函数
{
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = TIC[i];                                                                    //设置相机与IMU之间的外参
        ric[i] = RIC[i];
    }
    tid = TID[0];                                                                           //设置DVL与IMU之间的外参
    rid = RID[0];
    Sid = S;
    ROS_INFO("matrix K:%f,%f,%f;  %f,%f,%f;  %f,%f,%f",Sid(0,0),Sid(0,1),Sid(0,2),Sid(1,0),Sid(1,1),Sid(1,2),Sid(2,0),Sid(2,1),Sid(2,2));

    f_manager.setRic(ric);                                                                  //管理器设置相机与IMU之间的旋转外参

    Matrix3d P_gyr_n;
    Matrix3d P_dvl_n;
    Matrix3d P_dvl_factor;
    P_gyr_n << GYR_N*GYR_N,0,0,                                                             //得到角速度的协方差矩阵
                0,GYR_N*GYR_N,0,
                0,0,GYR_N*GYR_N;
    
    P_dvl_n << DVL_N_X*DVL_N_X,0,0,                                                         //得到dvl测量值的协方差矩阵
                0,DVL_N_Y*DVL_N_Y,0,
                0,0,DVL_N_Z*DVL_N_Z;

    P_dvl_factor = Sid*P_gyr_n*Sid.transpose()+rid*P_dvl_n*rid.transpose();                 //计算dvl因子的信息矩阵

    Eigen::Matrix<double, 3, 3> dvl_sqrt_info = Eigen::LLT<Eigen::Matrix<double, 3, 3>>(P_dvl_factor.inverse()).matrixL().transpose();
    DVLfactor::sqrt_info =  dvl_sqrt_info;                                                  //设置dvl因子的信息矩阵

    ProjectionFactor::sqrt_info = AVERAGE_FOCAL_LENGTH / PIC_NOISE * Matrix2d::Identity();  //初始化重投影的静态变量的信息矩阵
    ProjectionTdFactor::sqrt_info = AVERAGE_FOCAL_LENGTH / PIC_NOISE * Matrix2d::Identity();
    td = TD;                                                                                //设置IMU与相机之间的时延
}

void Estimator::clearState()                                                                //初始化估计器属性的函数
{
    for (int i = 0; i < WINDOW_SIZE + 1; i++)                                               //遍历窗口图像帧
    {
        Rs[i].setIdentity();                                                                //将窗口图像帧的旋转矩阵置为单位矩阵
        Ps[i].setZero();                                                                    //将窗口图像帧的位移置为零向量
        Vs[i].setZero();                                                                    //将窗口图像帧的速度置为零向量
        Bas[i].setZero();                                                                   //将窗口图像帧的加速度零偏置为零向量
        Bgs[i].setZero();                                                                   //将窗口图像帧的角速度零偏置为零向量

        image_last_is_dvl[i] = false;                                                       //将相关标志位进行初始化置位
        image_has_syn_dvl[i] = false;
        image_last_dvl_index[i] = -1;
        
        trackedNum[i] = 0;                                                                  //将窗口中图像帧对应的与前帧共视特征点数目属性置为0

        dt_buf[i].clear();                                                                  //窗口中图像帧与图像帧之间的IMU测量数据对应的持续时间dt,加速度，角速度缓存器初始化
        linear_acceleration_buf[i].clear();
        angular_velocity_buf[i].clear();

        dt_buf_vid[i].clear();                                                              //窗口中图像帧对应IMU测量数据对应的持续时间dt,加速度，角速度缓存器初始化
        linear_acceleration_buf_vid[i].clear();
        angular_velocity_buf_vid[i].clear();

        if (pre_integrations[i] != nullptr)                                                 //若预积分对象的地址不为空，则先释放预积分对象，后将地址置为空指针
            delete pre_integrations[i];
        pre_integrations[i] = nullptr;

        if (pre_integrations_vid[i] != nullptr)
            delete pre_integrations_vid[i];
        pre_integrations_vid[i] = nullptr;
    }

    int dvl_num = dvl_database.size();
    if (dvl_num > 0)                                                                        //删除dvl数据库中dvl对应的预积分
    {
        for (int i = 0; i < dvl_num; i++)
        {
            if (dvl_database[i].pre_integration != nullptr)
            {
                delete dvl_database[i].pre_integration;
                dvl_database[i].pre_integration = nullptr;
            }
        }
    }
    dvl_database.clear();                                                                   //清空dvl数据库

    dvl_R.setIdentity();                                                                    //将相关变量进行置位
    dvl_V.setZero();
    dvl_P.setZero();
    acc_for_dvl.setZero();

    for (int i = 0; i < NUM_OF_CAM; i++)                                                    //遍历相机外参
    {                   
        tic[i] = Vector3d::Zero();                                                          //初始化相机与IMU之间的外参
        ric[i] = Matrix3d::Identity();
    }
    rid = Matrix3d::Identity();                                                             //初始化IMU与DVL之间的外参
    tid = Vector3d::Zero();
    Sid = Matrix3d::Identity();

    for (auto &it : all_image_frame)                                                        //遍历图像帧数据库
    {
        if (it.second.pre_integration != nullptr)                                           //若图像对应的预积分对象不为空，则先释放预积分对象，后将地址置为空指针
        {
            delete it.second.pre_integration;
            it.second.pre_integration = nullptr;
        }
    }

    solver_flag = INITIAL;                                                                  //求解器的状态置为初始化
    first_imu = false,                                                                      //将IMU数据设置为空
    sum_of_back = 0;                                                                        //滑窗删除最老帧的数量设置为0
    sum_of_front = 0;                                                                       //滑窗删除次新帧的数量设置为0
    frame_count = 0;                                                                        //窗口中的图像帧的数量设置为0
    latest_image_has_dvl_num = 0;                                                           //最新一帧包含的dvl个数
    initial_timestamp = 0;                                                                  //最新一次初始化的时间戳设置为0
    all_image_frame.clear();                                                                //清除图像帧数据库，设置相机与IMU之间的时延
    td = TD;
    t_opmi = 0;


    if (tmp_pre_integration != nullptr)                                                     //若暂时预积分对象不为空，则删除对应对象
        delete tmp_pre_integration;
    if (last_marginalization_info != nullptr)                                               //若上一次优化完成时构造的边缘化信息对象不为空，则删除对应对象
        delete last_marginalization_info;

    tmp_pre_integration = nullptr;                                                          //将暂时预积分对象和上一次优化完成时构造的边缘化信息对象地址置为空
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();                                          //清除上一次优化完成时构造的边缘化信息对象包含的优化变量参数块地址

    f_manager.clearState();                                                                 //特征点管理器的状态进行置位

    failure_occur = 0;                                                                      //追踪失败的标志位置为0
    relocalization_info = 0;                                                                //是否有可用回环信息标志位置为0

    drift_correct_r = Matrix3d::Identity();                                                 //重定位帧前后的旋转矩阵和位移偏移均置为初始状态
    drift_correct_t = Vector3d::Zero();
}


void Estimator::processIMU(double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)        //处理IMU测量数据的函数
{
    if (!first_imu)                                                                         //若是第一个IMU数据
    {
        first_imu = true;                                                                   //更新相关标志位、估计器最近一次处理的IMU测量数据的加速度和角速度
        acc_0 = linear_acceleration;
        gyr_0 = angular_velocity;
    }

    if (!pre_integrations[frame_count])                                                     //若对应帧号位置的预积分对象地址为空，则创建新的预积分对象
    {
        pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
    }
    
    if (frame_count != 0)                                                                   //若窗口中帧的个数不为0
    {
        pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);//在对应帧号的预积分对象和暂时预积分中插入测量数据
        //if(solver_flag != NON_LINEAR)
            tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

        dt_buf[frame_count].push_back(dt);                                                  //缓存对应帧号的IMU测量数据
        linear_acceleration_buf[frame_count].push_back(linear_acceleration);
        angular_velocity_buf[frame_count].push_back(angular_velocity);

                                                                                            //通过IMU测量数据给下一帧的位姿赋初始值
        int j = frame_count;                                                                //此时的帧的数量
        Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;                                   //计算上一次IMU加速度测量值在世界坐标系中的加速度
        Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];                        //计算角速度（中值积分法）
        Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();                           //计算最新帧在世界坐标系中的旋转矩阵初始估计值
        Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;                     //计算本次测量世界坐标下真实的加速度（除噪声外）
        Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);                                      //计算加速度（中值积分）
        Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;                                       //更新最新帧在世界坐标系中的位置初始估计值
        Vs[j] += dt * un_acc;                                                               //更新最新帧在世界坐标系中的速度初始估计值
        acc_for_dvl = Rs[j].transpose() * un_acc;                                           //计算imu本体加速度
    }
    acc_0 = linear_acceleration;                                                            //更新估计器最近一次处理的IMU数据的加速度和角速度
    gyr_0 = angular_velocity;
}

void Estimator::processEmptyDvl()                                                           //估计器在没有DVL测量数据时的处理函数
{
    Eigen::Vector3d acc_begin = pre_integrations[frame_count]->linearized_acc;              //得到图像帧对应预积分的初始IMU加速度和角速度测量值
    Eigen::Vector3d gyr_begin = pre_integrations[frame_count]->linearized_gyr;

    if (!pre_integrations_vid[frame_count])                                                 //若最新图像帧没有预积分对象，则构造一个预积分
    {
        pre_integrations_vid[frame_count] = new IntegrationBase{acc_begin, gyr_begin, Bas[frame_count], Bgs[frame_count]};
    }

    if (frame_count == 0)                                                                   //若滑动窗口中还没有图像帧
    {
        image_has_syn_dvl[frame_count] = false;                                             //将（未来）第一个图像帧关于DVL测量数据的相关属性初始化
        image_last_is_dvl[frame_count] = false;
        image_last_dvl_index[frame_count] = -1;
    }
    else                                                                                    //若滑动窗口中已经存在图像帧
    {
        dt_buf_vid[frame_count].clear();                                                    //将VID-SLAM系统中该图像帧预积分的缓存数据清空
        linear_acceleration_buf_vid[frame_count].clear();
        angular_velocity_buf_vid[frame_count].clear();

        for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)                       //遍历该图像帧与上一个图像帧之间IMU测量数据
        {
            double dt_tmp = dt_buf[frame_count][i];                                         //得到IMU测量数据的时间长度，加速度和角速度
            Vector3d acc_tmp = linear_acceleration_buf[frame_count][i];
            Vector3d gyr_tmp = angular_velocity_buf[frame_count][i];

            pre_integrations_vid[frame_count]->push_back(dt_tmp, acc_tmp, gyr_tmp);         //构造该图像帧的预积分

            dt_buf_vid[frame_count].push_back(dt_tmp);                                      //缓存该预积分的IMU的测量数据
            linear_acceleration_buf_vid[frame_count].push_back(acc_tmp);
            angular_velocity_buf_vid[frame_count].push_back(gyr_tmp);
        }

        image_has_syn_dvl[frame_count] = false;                                             //将本图像帧有同步的DVL帧的标志位置为false
        image_last_is_dvl[frame_count] = image_has_syn_dvl[frame_count - 1];                //设置该图像帧前面一帧是否是DVL帧的标志位
        image_last_dvl_index[frame_count] = dvl_database.size() - 1;                        //设置该图像帧前面第一个DVL帧在DVL帧管理器中的位置索引
    }
}

void Estimator::processDVL(const Vector3d lin_acc, const Vector3d lin_gyr, const bool is_syn_to_image,          //估计器处理DVL帧的函数
                        const vector<double> &dvl_dt_buf, const vector<Vector3d> &dvl_acc_buf, 
                          const vector<Vector3d> &dvl_gyr_buf, const  Vector3d dvl_measurement, 
                           const Vector3d dvl_angular_velocity, std_msgs::Header header)
{
    if (dvl_database.size() >= DVL_MAX_NUM)                                                 //若DVL帧的个数超过了DVL帧管理器的容量，则直接丢弃本DVL帧
    {
        return;
    }
    assert(frame_count > 0);                                                                //必须包含图像帧才能够使用本函数
    int k = frame_count - 1;

    IntegrationBase *dvl_pre_integration = new IntegrationBase{lin_acc, lin_gyr, Bas[k], Bgs[k]};               //构建该DVL帧的IMU预积分对象

    Vector3d acc1 = lin_acc;
    Vector3d gyr1 = lin_gyr;

    for (unsigned int i = 0; i < dvl_dt_buf.size(); i++)                                    //遍历与该DVL帧相关的IMU测量数据
    {
        double dt = dvl_dt_buf[i];                                                          //得到IMU测量数据的时间间隔、加速度和角速度
        Vector3d acc = dvl_acc_buf[i];
        Vector3d gyr = dvl_gyr_buf[i];

        dvl_pre_integration->push_back(dt, acc, gyr);                                       //进行预积分

        Vector3d un_acc_1 = dvl_R * (acc1 - Bas[k]) - g;                                    //计算二分加速度的第一个实际加速度
        Vector3d un_gyr = 0.5 * (gyr1 + gyr) - Bgs[k];                                      //计算二分角速度的第一个角速度
        dvl_R *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();                           //计算旋转矩阵
        Vector3d un_acc_2 = dvl_R * (acc - Bas[k]) - g;                                     //计算二分加速度的第二个实际加速度
        Vector3d un_acc = 0.5 * (un_acc_1 + un_acc_2);                                      //计算加速度
        dvl_P += dt * dvl_V + 0.5 * dt * dt * un_acc;                                       //计算位移
        dvl_V += dt * un_acc;                                                               //计算速度

        acc1 = acc;
        gyr1 = gyr;
    }

    bool last_is_dvl;                                                                       //该DVL帧前面一帧是DVL帧的标志位
    if (dvl_database.empty())                                                               //若DVL帧管理器中没有DVL帧，则该DVL帧前面不是DVL帧
    {
        last_is_dvl = false;
    }
    else                                                                                    //若DVL帧管理器中有DVL帧
    {
        if (dvl_database.back().last_image_index == (frame_count - 1))                      //若管理器中最后一个DVL帧的前一帧是次新图像帧，则说明此DVL帧前面一帧是DVL帧
            last_is_dvl = true;
        else                                                                                //否则，此DVL帧前面一帧是图像帧
            last_is_dvl = false;
    }

    Vector3d velocity_id = rid * dvl_measurement;                                           //将DVL帧的速度测量转换到IMU坐标系中
    /*
    dvl_frame dvl_data = dvl_frame(dvl_R, dvl_P, dvl_V, Bgs[k], Bas[k], 
                                        is_syn_to_image, frame_count, last_is_dvl,
                                            dvl_database.size() - 1, frame_count - 1,
                                                velocity_id, dvl_angular_velocity, header,
                                                    dvl_pre_integration);
                                                    */

    dvl_frame dvl_data = dvl_frame(Rs[frame_count], Ps[frame_count], Vs[frame_count], Bgs[k], Bas[k],           //依据该DVL帧的相关信息构建估计器中DVL帧的相关属性
                                        is_syn_to_image, frame_count, last_is_dvl,
                                            dvl_database.size() - 1, frame_count - 1,
                                                velocity_id, dvl_angular_velocity, header,
                                                    dvl_pre_integration);


    dvl_database.emplace_back(dvl_data);                                                    //在估计器的DVL帧属性数据库中插入该DVL帧的属性信息

    dvl_pre_integration = nullptr;
}


void Estimator::processImgVidPreIntegration(const Vector3d acc_begin, const Vector3d gyr_begin, const bool has_syn_dvl, const int dvl_num,          //估计器构建图像帧对应预积分的函数
                                                const vector<double> &dt_buf, const vector<Vector3d> &acc_buf, const vector<Vector3d> &gyr_buf)                                               
{
    if (!pre_integrations_vid[frame_count])                                                 //若该图像帧对应的预积分对象为空，则构造一个预积分
    {
        pre_integrations_vid[frame_count] = new IntegrationBase{acc_begin, gyr_begin, Bas[frame_count], Bgs[frame_count]};
    }

    if (frame_count == 0)                                                                   //若滑动窗口中还没有图像帧
    {
        image_has_syn_dvl[frame_count] = false;                                             //将本图像帧有同步的DVL帧的标志位置为false（系统初始化后才能使用DVL帧）
        image_last_is_dvl[frame_count] = false;                                             //将本图像帧前一帧是DVL帧的标志位置为false
        image_last_dvl_index[frame_count] = -1;                                             //将本图像帧前一帧是DVL帧的位置索引置为无效状态
    }
    else                                                                                    //若滑动窗口中包含了图像帧
    {
        for (unsigned int i = 0; i < dt_buf.size(); i++)                                    //遍历传入的IMU测量数据
        {
            double dt_tmp = dt_buf[i];                                                      //得到IMU测量数据的时间间隔、测量加速度和测量角速度
            Vector3d acc_tmp = acc_buf[i];
            Vector3d gyr_tmp = gyr_buf[i];

            pre_integrations_vid[frame_count]->push_back(dt_tmp, acc_tmp, gyr_tmp);         //进行预积分

            dt_buf_vid[frame_count].push_back(dt_tmp);                                      //在相关缓存容器中记录该IMU测量信息
            linear_acceleration_buf_vid[frame_count].push_back(acc_tmp);
            angular_velocity_buf_vid[frame_count].push_back(gyr_tmp);
        }

        if (has_syn_dvl)                                                                    //若该图像帧有同步的DVL帧
        {
            image_has_syn_dvl[frame_count] = true;                                          //将该图像帧有同步的DVL帧的标志位置为true

            if (dvl_num == 1)                                                               //若该图像帧与上一图像帧之间只有同步的一个DVL帧
                image_last_is_dvl[frame_count] = false;                                     //则将该图像帧上一帧是DVL帧的标志位置为false
            else                                                                            //若该图像帧与上一图像帧之间还有其他DVL帧
                image_last_is_dvl[frame_count] = true;                                      //则将该图像帧上一帧是DVL帧的标志位置为true
            image_last_dvl_index[frame_count] = dvl_database.size() - 2;                    //计算并记录该图像帧上一DVL帧在滑动窗口中的位置索引
        }
        else                                                                                //若该图像帧没有同步的DVL帧
        {
            image_has_syn_dvl[frame_count] = false;                                         //将该图像帧有同步的DVL帧的标志位置为false
            image_last_is_dvl[frame_count] = true;                                          //则将该图像帧上一帧是DVL帧的标志位置为true
            image_last_dvl_index[frame_count] = dvl_database.size() - 1;                    //计算并记录该图像帧上一DVL帧在滑动窗口中的位置索引
        }
    }
}

void Estimator::processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const int feature_Num, const int dvl_number, const std_msgs::Header &header)
{       
    ROS_DEBUG("new image coming ------------------------------------------");       
    ROS_DEBUG("Adding feature points %lu", image.size());

    if (f_manager.addFeatureCheckParallax(frame_count, image, td))                          //检测本图像帧是否是关键帧，若是关键帧
        marginalization_flag = MARGIN_OLD;                                                  //则准备滑出最老图像帧
    else                                                                                    //若不是关键帧则准备滑出次新图像帧
        marginalization_flag = MARGIN_SECOND_NEW;
    
    ROS_DEBUG("this frame is--------------------%s", marginalization_flag ? "reject" : "accept");          
    //ROS_INFO("%s", marginalization_flag ? "Non-keyframe" : "Keyframe");
    ROS_DEBUG("Solving %d", frame_count);
    ROS_DEBUG("number of feature: %d", f_manager.getFeatureCount());

    Headers[frame_count] = header;                                                          //记录该图像帧的标准头信息

    int tracked_Num = f_manager.last_track_num;                                             //计算最新图像帧包含的共视路标点个数
    trackedNum[frame_count] = tracked_Num;                                                  //更新估计器中最新图像帧包含的共视路标点个数
    latest_image_has_dvl_num = dvl_number;                                                  //更新最新图像帧与次新图像帧之间的包含的DVL帧个数

    ImageFrame imageframe(image, header.stamp.toSec());                                     //依据图像观测到的特征点属性及时间戳创建图像帧信息
    imageframe.pre_integration = tmp_pre_integration;                                       //图像帧的预积分地址为估计器中暂时的预积分地址
    all_image_frame.insert(make_pair(header.stamp.toSec(), imageframe));                    //在图像数据库中插入本帧
    tmp_pre_integration = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};                //创建新的预积分给暂时预积分

    if(ESTIMATE_EXTRINSIC == 2)                                                             //如果没有相机与IMU之间的外参（本系统有外参，忽略）
    {
        ROS_INFO("calibrating extrinsic param, rotation movement is needed");       
        if (frame_count != 0)       
        {
            vector<pair<Vector3d, Vector3d>> corres = f_manager.getCorresponding(frame_count - 1, frame_count);     
            Matrix3d calib_ric;
            if (initial_ex_rotation.CalibrationExRotation(corres, pre_integrations[frame_count]->delta_q, calib_ric))     
            {
                ROS_WARN("initial extrinsic rotation calib success");
                ROS_WARN_STREAM("initial extrinsic rotation: " << endl << calib_ric);
                ric[0] = calib_ric;
                RIC[0] = calib_ric;
                ESTIMATE_EXTRINSIC = 1;
            }
        }
    }

    if (solver_flag == INITIAL)                                                             //若估计器处于还未初始化的时期
    {
        if (frame_count == WINDOW_SIZE)                                                     //若滑动窗口已经填满了图像帧（窗口满了才开始初始化）
        {
            bool result = false;                                                            //初始化结果预设为false
            if( ESTIMATE_EXTRINSIC != 2 && (header.stamp.toSec() - initial_timestamp) > 0.1)//若有IMU与相机之间的外参，且与上次初始化时间过了0.1秒以上
            {
                      
                TicToc t_initial;     
                result = initialStructure();                                                //初始化估计窗口内帧的位姿和路标点坐标并返回成功与否
                double time = t_initial.toc();          
                ROS_WARN("initialStructure costs: %fms", time);                             //打印输出初始化耗时
                initial_timestamp = header.stamp.toSec();                                   //更新估计器最近一次初始化时的时间戳          
            }
            
            if(result)                                                                      //若初始化成功
            {
                solver_flag = NON_LINEAR;                                                   //将估计器的状态置为非线性优化状态
                solveOdometry();                                                            //进行位姿后端优化求解
                slideWindow();                                                              //进行滑窗操作
                f_manager.removeFailures();                                                 //图像特征点管理器移除深度求解失败的特征点         
                ROS_INFO("Initialization finish!");     
                last_R = Rs[WINDOW_SIZE];                                                   //更新优化滑窗完成后的第一帧和最后一帧的位姿
                last_P = Ps[WINDOW_SIZE];
                last_R0 = Rs[0];
                last_P0 = Ps[0];
                acc_for_dvl = Rs[WINDOW_SIZE].transpose()*(Rs[WINDOW_SIZE] * (acc_0 - Bas[WINDOW_SIZE]) - g); 
            }
            else                                                                            //若初始化失败则滑动窗口
            {
                for (int i = 0; i < WINDOW_SIZE + 1; i++)
                {
                    Ps[i].setZero();                                                        //若初始化失败，为了防止发布错误信息，将最新帧的相关信息进行初始化
                    Rs[i].setIdentity();
                    Vs[i].setZero();
                    Bas[i].setZero();
                    Bgs[i].setZero();
                }
                
                slideWindow();
                
            }        
        }
        else                                                                                //若窗口未填满，则继续等待图像帧
            frame_count++;
    }
    else                                                                                    //若估计器为非线性优化时期
    {
        TicToc t_solve;                                                                     //开始计时
        solveOdometry();                                                                    //进行里程计求解
        ROS_DEBUG("solver costs: %fms", t_solve.toc());                                     //打印输出后端优化耗时

        if (failureDetection())                                                             //如果求解失败
        {
            ROS_WARN("failure detection!");                                                 //打印警告信息
            failure_occur = 1;                                                              //里程计跟踪失败的标志位置为true
            clearState();                                                                   //清空估计器并重新设置参数
            setParameter();                                                                 //重新设置估计器的相关参数
            ROS_WARN("system reboot!");                                                     //打印重启信息并直接返回
            return;
        }

        TicToc t_margin;            
        slideWindow();                                                                      //求解成功则滑动窗口
        f_manager.removeFailures();                                                         //特征管理器移除深度求解失败的特征点 
        ROS_DEBUG("marginalization costs: %fms", t_margin.toc());                           //打印边缘化耗时
        // prepare output of VINS
        key_poses.clear();                                                                  //清空关键帧位置信息容器
        for (int i = 0; i <= WINDOW_SIZE; i++)                                              //记录此时窗口内关键帧的世界坐标位置
            key_poses.push_back(Ps[i]);

        last_R = Rs[WINDOW_SIZE];                                                           //更新优化滑窗完成后滑动窗口中的第一帧和最后一帧的位姿
        last_P = Ps[WINDOW_SIZE];
        last_R0 = Rs[0];
        last_P0 = Ps[0];
    }
}


bool Estimator::initialStructure()                                                          //初始化估计窗口内图像帧的位姿和路标点坐标的函数 
{
    TicToc t_sfm;
    //check imu observibility
    {
        map<double, ImageFrame>::iterator frame_it;                                         //图像数据库的指针
        Vector3d sum_g;                                                                     //总的加速度（用于检测运动是否是显著的）
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {                                                                                   //遍历图像数据库中的数据（从第二帧开始）
            double dt = frame_it->second.pre_integration->sum_dt;                           //得到该图像帧预积分的时间长度
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;                //计算该帧预积分对应的加速度值
            sum_g += tmp_g;                                                                 //更新总的加速度
        }
        Vector3d aver_g;
        aver_g = sum_g * 1.0 / ((int)all_image_frame.size() - 1);                           //计算平均加速度值
        double var = 0;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {                                                                                   //遍历图像数据库中的数据（从第二帧开始）
            double dt = frame_it->second.pre_integration->sum_dt;                           //得到该帧预积分的时间长度
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;                //计算该帧预积分对应的加速度值
            var += (tmp_g - aver_g).transpose() * (tmp_g - aver_g);                         //更新总的均方误差
            //cout << "frame g " << tmp_g.transpose() << endl;
        }
        var = sqrt(var / ((int)all_image_frame.size() - 1));                                //计算加速度的标准差
        //ROS_WARN("IMU variation %f!", var);
        if(var < 0.25)                                                                      //若加速度的标准差小于0.25，则打印输出IMU运动不充足
        {
            ROS_INFO("IMU excitation not enough!");
            //return false;
        }
    }

    // global sfm
    Quaterniond Q[frame_count + 1];                                                         //滑动窗口中图像帧的四元数和位移
    Vector3d T[frame_count + 1];
    map<int, Vector3d> sfm_tracked_points;                                                  //SFM重建后特征点ID及其在帧left坐标系中的世界坐标
    vector<SFMFeature> sfm_f;                                                               //记录特征点管理器中特征点对应的SFM特征的向量
    for (auto &it_per_id : f_manager.feature)
    {                                                                                       //遍历特征管理器中的特征点
        int imu_j = it_per_id.start_frame - 1;                                              //得到特征点出现的前一帧的帧号
        SFMFeature tmp_feature;
        tmp_feature.state = false;                                                          //该特征点对应的SFM特征状态置为false
        tmp_feature.id = it_per_id.feature_id;                                              //记录该SFM特征的ID
        for (auto &it_per_frame : it_per_id.feature_per_frame)                              //遍历该特征点的每帧观测信息属性
        {
            imu_j++;
            Vector3d pts_j = it_per_frame.point;                                            //得到特征点在该帧中的归一化相机坐标
            tmp_feature.observation.push_back(make_pair(imu_j, Eigen::Vector2d{pts_j.x(), pts_j.y()}));         //记录其SFM特征该帧的观测信息<帧ID，对应归一化相机坐标的XY值>
        }
        sfm_f.push_back(tmp_feature);                                                       //将该特征点的SFM特征记录进SFM特征的向量
    } 
    Matrix3d relative_R;
    Vector3d relative_T;
    int l;
    if (!relativePose(relative_R, relative_T, l))                                           //若新帧与老帧之间的相对位置计算均失败则打印相关信息，并返回false表示初始化失败
    {
        ROS_INFO("Not enough features or parallax; Move device around");
        return false;
    }
    GlobalSFM sfm;                                                                          //全局sfm计算在帧l坐标系下其他帧的四元数旋转Q，位移T，三角化sfm特征点的观测信息，sfm特征点ID及其在帧l坐标系下路标点的三维坐标
    if(!sfm.construct(frame_count + 1, Q, T, l,                                             //若SFM重建失败
              relative_R, relative_T,
              sfm_f, sfm_tracked_points))
    {
        ROS_DEBUG("global SFM failed!");                                                    //打印SFM重建失败，边缘化的标志位置为边缘化最老图像帧，返回false表示初始化失败
        marginalization_flag = MARGIN_OLD;
        return false;
    }

    //solve pnp for all frame
    map<double, ImageFrame>::iterator frame_it;     
    map<int, Vector3d>::iterator it;                                                        //路标点数据库地址
    frame_it = all_image_frame.begin( );
    for (int i = 0; frame_it != all_image_frame.end( ); frame_it++)                         //遍历图像数据库
    {
        // provide initial guess
        cv::Mat r, rvec, t, D, tmp_r;
        if((frame_it->first) == Headers[i].stamp.toSec())                                   //若图像的时间戳与窗口中的图像帧时间戳相同
        {
            frame_it->second.is_key_frame = true;                                           //将该帧置为关键帧
            frame_it->second.R = Q[i].toRotationMatrix() * RIC[0].transpose();              //计算该帧此时IMU的相对帧l相机坐标系的旋转
            frame_it->second.T = T[i];                                                      //记录该相机帧相对帧l相机坐标系的位移
            i++;
            continue;       
        }
        if((frame_it->first) > Headers[i].stamp.toSec())                                    //若该帧的时间戳大于查找图像帧的时间戳，则寻找下一个图像帧
        {
            i++;
        }
                                                                                            //若该帧不是窗口中的图像帧
        Matrix3d R_inital = (Q[i].inverse()).toRotationMatrix();                            //得到紧随该帧后的第一个图像帧的逆位姿（匹配帧相对图像帧的位姿）
        Vector3d P_inital = - R_inital * T[i];
        cv::eigen2cv(R_inital, tmp_r);                                                      //旋转矩阵转为cv格式旋转矩阵
        cv::Rodrigues(tmp_r, rvec);                                                         //旋转矩阵转为旋转向量
        cv::eigen2cv(P_inital, t);                                                          //位移量转为cv格式的位移

        frame_it->second.is_key_frame = false;                                              //该帧为关键帧的标志位置为false
        vector<cv::Point3f> pts_3_vector;                                                   //该帧中包含已三角化特征点在参考坐标系（帧l坐标系）中的路标点坐标
        vector<cv::Point2f> pts_2_vector;                                                   //该帧中包含已三角化特征点在本帧中的归一相机XY坐标
        for (auto &id_pts : frame_it->second.points)                                        //遍历该帧的特征点的观测信息
        {
            int feature_id = id_pts.first;                                                  //该特征点的ID
            for (auto &i_p : id_pts.second)                                                 //遍历该特征点的观测信息
            {       
                it = sfm_tracked_points.find(feature_id);                                   //在sfm已三角化的点中查找该点是否被三角化
                if(it != sfm_tracked_points.end())                                          //若找到了
                {
                    Vector3d world_pts = it->second;                                        //得到该特征点在参考坐标系（帧l坐标系）中的路标点坐标
                    cv::Point3f pts_3(world_pts(0), world_pts(1), world_pts(2));        
                    pts_3_vector.push_back(pts_3);
                    Vector2d img_pts = i_p.second.head<2>();
                    cv::Point2f pts_2(img_pts(0), img_pts(1));                              //记录该特征点在该帧中的归一XY坐标
                    pts_2_vector.push_back(pts_2);
                }
            }
        }
        cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);                  //相机矩阵设置为单位阵
        if(pts_3_vector.size() < 6)                                                         //若找到的三角化特征点小于6个，则打印提示信息并返回false表示初始化失败
        {
            cout << "pts_3_vector size " << pts_3_vector.size() << endl;
            ROS_DEBUG("Not enough points for solve pnp !");
            return false;
        }
        if (! cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1))                   //若求解pnp失败，则打印提示信息并返回false表示初始化失败
        {
            ROS_DEBUG("solve pnp fail!");
            return false;
        }
        cv::Rodrigues(rvec, r);                                                             //转换格式
        MatrixXd R_pnp,tmp_R_pnp;
        cv::cv2eigen(r, tmp_R_pnp);
        R_pnp = tmp_R_pnp.transpose();                                                      //得到该帧相对匹配帧坐标系的旋转矩阵
        MatrixXd T_pnp;
        cv::cv2eigen(t, T_pnp);
        T_pnp = R_pnp * (-T_pnp);                                                           //得到该帧相对匹配帧坐标系的位移量
        frame_it->second.R = R_pnp * RIC[0].transpose();                                    //得到该帧IMU相对于匹配帧l相机坐标系的旋转矩阵
        frame_it->second.T = T_pnp;                                                         //记录该相机帧相对帧l相机坐标系的位移
    }
    if (visualInitialAlign())                                                               //若视觉IMU对齐成功，返回true表示初始化成功，否则打印提示信息并返回false表示初始化失败
        return true;
    else
    {
        ROS_INFO("Estimator:misalign visual structure with IMU");
        return false;
    }
}

bool Estimator::visualInitialAlign()                                                        //视觉与IMU预积分对齐函数
{
    TicToc t_g;
    VectorXd x;                                                                             //速度、重力向量扰动（开始是重力向量，后变为扰动）、尺度因子的状态向量
    //solve scale
                                                                                            //视觉IMU对齐时all_image_frame包含的帧就只是窗口中的图像帧
    TicToc t_initialAlign;                                                                  //开始计时
    bool result = VisualIMUAlignment(all_image_frame, Bgs, g, x);                           //计算角速度零偏，帧l坐标系下的重力向量，状态向量（帧的速度、扰动、尺度因子）
    double time = t_initialAlign.toc();
    ROS_WARN("VisualIMUAlignment costs: %fms", time);                                       //打印输出初始化耗时

    if(!result)                                                                             //若求解失败，打印错误信息并返回false表示视觉IMU对齐失败
    {
        ROS_DEBUG("solve g failed!");
        return false;
    }

    // change state
    for (int i = 0; i <= frame_count; i++)                                                  //遍历滑窗内的图像帧
    {
        Matrix3d Ri = all_image_frame[Headers[i].stamp.toSec()].R;                          //得到该帧IMU的在帧l坐标系中的旋转矩阵
        Vector3d Pi = all_image_frame[Headers[i].stamp.toSec()].T;                          //得到该相机帧的在帧l坐标系中的位移
        Ps[i] = Pi;                                                                         //该相机帧的在帧l坐标系中的位移更新到相关估计器的相关属性中（暂时值）
        Rs[i] = Ri;                                                                         //将帧IMU的在帧l坐标系中的旋转矩阵更新到估计器的相关属性中
        all_image_frame[Headers[i].stamp.toSec()].is_key_frame = true;                      //将窗口中的帧置为关键帧
    }

    VectorXd dep = f_manager.getDepthVector();                                              //得到特征管理器中特征点的逆深度向量
    for (int i = 0; i < dep.size(); i++)                                                    //将所有点的逆深度置为-1
        dep[i] = -1;
    f_manager.clearDepth(dep);                                                              //将特征点管理器的特征点深度置为-1

    //triangulat on cam pose , no tic
    Vector3d TIC_TMP[NUM_OF_CAM];                                                           //将相机与IMU之间的位移量暂时设为零
    for(int i = 0; i < NUM_OF_CAM; i++)
        TIC_TMP[i].setZero(); 
                                                                                            //这里将相机与IMU之间的位移设置为0是因为Ps此时是相机帧的在帧l坐标系中的位移，而三角化需要的也是此量，将TIC设置为0等效将需要传入的IMU位移参数认为是相机帧位移参数          
    ric[0] = RIC[0];                                                                        //将从配置文件中读取的相机与IMU之间的旋转矩阵赋值到估计器中
    f_manager.setRic(ric);                                                                  //特征点管理器中更新相机与IMU之间的旋转矩阵属性
    f_manager.triangulate(Ps, &(TIC_TMP[0]), &(RIC[0]));                                    //按相机帧的位姿信息对特征管理器中的特征点进行三角化

    double s = (x.tail<1>())(0);                                                            //得到相机IMU对齐后的尺度因子
    for (int i = 0; i <= WINDOW_SIZE; i++)                                                  //遍历窗口中的图像帧并重新进行预积分
    {
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    }
    for (int i = frame_count; i >= 0; i--)                                                  //遍历窗口中的图像帧
        Ps[i] = s * Ps[i] - Rs[i] * TIC[0] - (s * Ps[0] - Rs[0] * TIC[0]);                  //计算真实尺度下在帧l坐标系下帧0的IMU指向各帧IMU的向量（实际上为坐标转换，为计算矫正后坐标系位移作准备）
    int kv = -1;
    map<double, ImageFrame>::iterator frame_i;
    for (frame_i = all_image_frame.begin(); frame_i != all_image_frame.end(); frame_i++)    //遍历图像数据库中的帧
    {
        if(frame_i->second.is_key_frame)                                                    //若该帧是关键帧
        {
            kv++;
            Vs[kv] = frame_i->second.R * x.segment<3>(kv * 3);                              //计算得到该关键帧在世界坐标（帧l）中的速度
        }
    }
    for (auto &it_per_id : f_manager.feature)                                               //遍历特征点管理器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                            //得到该特征点被观测到的次数
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点是无效的，则停止本次循环
            continue;
        it_per_id.estimated_depth *= s;                                                     //按照尺度因子对特特征点的深度进行更新
    }

    Matrix3d R0 = Utility::g2R(g);                                                          //将初始化得到的重力向量方向转为矫正重力方向所需的旋转矩阵
    double yaw = Utility::R2ypr(R0 * Rs[0]).x();                                            //得到重力方向对齐后第一帧相对矫正后世界坐标的偏航角
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;                                  //得到将第一帧z轴与重力方向对齐的旋转矩阵（即第一帧对齐后的坐标为新的世界坐标）
    g = R0 * g;                                                                             //得到旋转后的重力向量
    //Matrix3d rot_diff = R0 * Rs[0].transpose();
    Matrix3d rot_diff = R0;
    for (int i = 0; i <= frame_count; i++)                                                  //遍历窗口中的所有帧
    {
        Ps[i] = rot_diff * Ps[i];                                                           //得到矫正后帧的在第一帧重力对齐坐标系中的位姿和速度
        Rs[i] = rot_diff * Rs[i];
        Vs[i] = rot_diff * Vs[i];
    }
    ROS_DEBUG_STREAM("g0     " << g.transpose());                                           //打印输出对齐后的重力向量
    ROS_DEBUG_STREAM("my R0  " << Utility::R2ypr(Rs[0]).transpose());                       //输出第一帧位姿在第一帧对齐坐标系中的欧拉角

    return true;                                                                            //返回true表示视觉IMU对齐成功
}

bool Estimator::relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l)            //计算相对位姿变换的函数（计算得到的位姿是第2帧（右）相对第1帧（左）的位姿）
{
    // find previous frame which contians enough correspondance and parallex with newest frame
    for (int i = 0; i < WINDOW_SIZE; i++)                                                   //遍历窗口中的帧（优先计算较老的帧与新帧之间的约束）
    {
        vector<pair<Vector3d, Vector3d>> corres;
        corres = f_manager.getCorresponding(i, WINDOW_SIZE);                                //得到该图像帧与最新图像帧之间具有的的特征匹配的点对在各自帧中的归一化相机坐标
        
        if (corres.size() > CORRES_THRESHOLD)                                               //若匹配数大于设定值
        {
            double sum_parallax = 0;                                                        //两帧之间的视差总和
            double average_parallax;
            for (int j = 0; j < int(corres.size()); j++)                                    //遍历匹配对
            {
                Vector2d pts_0(corres[j].first(0), corres[j].first(1));                     //得到对应匹配的XY坐标值
                Vector2d pts_1(corres[j].second(0), corres[j].second(1));
                double parallax = (pts_0 - pts_1).norm();                                   //计算对应视差大小，并对加到总的视差中
                sum_parallax = sum_parallax + parallax;

            }
            average_parallax = 1.0 * sum_parallax / int(corres.size());                     //计算平均是视差
            
            if(average_parallax * AVERAGE_FOCAL_LENGTH > PARALLAX_THRESHOLD && m_estimator.solveRelativeRT(corres, relative_R, relative_T))         //若平均视差大于设定值，且两帧之间的相对位姿计算成功
            {
                l = i;                                                                      //记录成功获取约束的较老图像帧的ID，以帧left作为参考坐标系，打印信息，返回true表示计算相对位姿成功
                ROS_INFO("average_parallax %f choose l %d and newest frame to triangulate the whole structure", average_parallax * AVERAGE_FOCAL_LENGTH, l);
                return true;
            }
        }
    }
    return false;                                                                           //若新图像帧与老图像帧计算相对位姿均失败，返回false表示计算相对位姿失败
}

void Estimator::solveOdometry()
{
    if (frame_count < WINDOW_SIZE)                                                          //若帧数小于窗口值，则直接返回，即不求解里程计
        return;
    if (solver_flag == NON_LINEAR)                                                          //若估计器的状态为非线性优化状态
    {
        TicToc t_tri;                                                                       //开始计时
        f_manager.triangulate(Ps, tic, ric);                                                //按照帧IMU的世界坐标估计特征点的深度
        ROS_DEBUG("triangulation costs %f", t_tri.toc());                                   //打印输出三角化特征点的耗时
        optimization();                                                                     //进行非线性优化
    }
}

void Estimator::vector2double()                                                             //将帧的位姿信息向量转为数组进行非线性优化的函数
{
    for (int i = 0; i <= WINDOW_SIZE; i++)                                                  //遍历滑动窗口中的图像帧
    {
        para_Pose[i][0] = Ps[i].x();                                                        //将位姿信息给相关属性的数组
        para_Pose[i][1] = Ps[i].y();
        para_Pose[i][2] = Ps[i].z();
        Quaterniond q{Rs[i]};
        para_Pose[i][3] = q.x();
        para_Pose[i][4] = q.y();
        para_Pose[i][5] = q.z();
        para_Pose[i][6] = q.w();
        
        para_SpeedBias[i][0] = Vs[i].x();                                                   //窗口中图像帧的速度、零偏信息给相关属性的数组
        para_SpeedBias[i][1] = Vs[i].y();
        para_SpeedBias[i][2] = Vs[i].z();

        para_SpeedBias[i][3] = Bas[i].x();
        para_SpeedBias[i][4] = Bas[i].y();
        para_SpeedBias[i][5] = Bas[i].z();

        para_SpeedBias[i][6] = Bgs[i].x();
        para_SpeedBias[i][7] = Bgs[i].y();
        para_SpeedBias[i][8] = Bgs[i].z();
    }

    int dvl_num = dvl_database.size();                                                      //得到dvl测量数据的个数
    if (dvl_num > 0)
    {
        for (int i = 0; i < dvl_num; i++)                                                   //遍历DVL帧
        {
            para_Pose_dvl[i][0] = dvl_database[i].P.x();                                    //将位姿信息给相关属性的数组
            para_Pose_dvl[i][1] = dvl_database[i].P.y();
            para_Pose_dvl[i][2] = dvl_database[i].P.z();
            Quaterniond q{dvl_database[i].R};
            para_Pose_dvl[i][3] = q.x();
            para_Pose_dvl[i][4] = q.y();
            para_Pose_dvl[i][5] = q.z();
            para_Pose_dvl[i][6] = q.w();

            para_SpeedBias_dvl[i][0] = dvl_database[i].V.x();                               //滑动窗口中DVL帧的速度、零偏信息给相关属性的数组
            para_SpeedBias_dvl[i][1] = dvl_database[i].V.y();
            para_SpeedBias_dvl[i][2] = dvl_database[i].V.z();

            para_SpeedBias_dvl[i][3] = dvl_database[i].ba.x();
            para_SpeedBias_dvl[i][4] = dvl_database[i].ba.y();
            para_SpeedBias_dvl[i][5] = dvl_database[i].ba.z();

            para_SpeedBias_dvl[i][6] = dvl_database[i].bg.x();
            para_SpeedBias_dvl[i][7] = dvl_database[i].bg.y();
            para_SpeedBias_dvl[i][8] = dvl_database[i].bg.z();
        }
    }

    for (int i = 0; i < NUM_OF_CAM; i++)                                                    //遍历相机
    {
        para_Ex_Pose[i][0] = tic[i].x();                                                    //将相机的外参信息给相关属性的数组
        para_Ex_Pose[i][1] = tic[i].y();
        para_Ex_Pose[i][2] = tic[i].z();
        Quaterniond q{ric[i]};
        para_Ex_Pose[i][3] = q.x();
        para_Ex_Pose[i][4] = q.y();
        para_Ex_Pose[i][5] = q.z();
        para_Ex_Pose[i][6] = q.w();
    }

    VectorXd dep = f_manager.getDepthVector();                                              //得到特征管理器中特征点的逆深度
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        para_Feature[i][0] = dep(i);                                                        //将特征点的逆深度信息传给相关属性数组
    if (ESTIMATE_TD)
        para_Td[0][0] = td;                                                                 //将相机与IMU之间的时间偏移传给相关属性数组
}

void Estimator::double2vector()                                                             //将双精度数组数据转为eigen格式
{
  
    Vector3d origin_R0 = Utility::R2ypr(Rs[0]);                                             //得到本次优化前第一帧的欧拉角、位移                                         
    Vector3d origin_P0 = Ps[0];

    if (failure_occur)                                                                      //若失败的标志位为true
    {
        origin_R0 = Utility::R2ypr(last_R0);                                                //得到上一次优化完成时的旋转矩阵、位移
        origin_P0 = last_P0;
        failure_occur = 0;                                                                  //将失败的标志位置为false
    }
    Vector3d origin_R00 = Utility::R2ypr(Quaterniond(para_Pose[0][6],
                                                      para_Pose[0][3],
                                                      para_Pose[0][4],
                                                      para_Pose[0][5]).toRotationMatrix()); //得到优化后滑动窗口中第一帧的欧拉角
   
    double y_diff = origin_R0.x() - origin_R00.x();                                         //得到优化前后第一帧偏航角yaw之差
    Matrix3d rot_diff = Utility::ypr2R(Vector3d(y_diff, 0, 0));                             //得到对应偏航角之差对应的旋转矩阵
    if (abs(abs(origin_R0.y()) - 90) < 1.0 || abs(abs(origin_R00.y()) - 90) < 1.0)          //若优化前或优化后第一帧俯仰角pitch在89-91或-89-(-91)之间
    {
        ROS_DEBUG("euler singular point!");                                                 //打印输出欧拉奇异点的提示信息
        rot_diff = Rs[0] * Quaterniond(para_Pose[0][6],
                                       para_Pose[0][3],
                                       para_Pose[0][4],
                                       para_Pose[0][5]).toRotationMatrix().transpose();
    }

    for (int i = 0; i <= WINDOW_SIZE; i++)                                                  //遍历窗口中的图像帧
    {       
        Rs[i] = rot_diff * Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();     //更新优化后图像帧对应IMU的旋转矩阵
        
        Ps[i] = rot_diff * Vector3d(para_Pose[i][0] - para_Pose[0][0],                      //更新图像帧的IMU的世界坐标位移
                                para_Pose[i][1] - para_Pose[0][1],
                                para_Pose[i][2] - para_Pose[0][2]) + origin_P0;

        Vs[i] = rot_diff * Vector3d(para_SpeedBias[i][0],                                   //更新图像帧的IMU的世界坐标速度
                                    para_SpeedBias[i][1],
                                    para_SpeedBias[i][2]);

        Bas[i] = Vector3d(para_SpeedBias[i][3],
                          para_SpeedBias[i][4],
                          para_SpeedBias[i][5]);                                            //更新优化后的加速度零偏

        Bgs[i] = Vector3d(para_SpeedBias[i][6],                                             //更新优化后角速度的零偏
                          para_SpeedBias[i][7],
                          para_SpeedBias[i][8]);
    }

    dvl_P = Ps[frame_count];
    dvl_V = Vs[frame_count];
    dvl_R = Rs[frame_count];

    int dvl_num = dvl_database.size();                                                      //得到dvl测量数据的个数
    if (dvl_num > 0)
    {
        for (int i = 0; i < dvl_num; i++)                                                   //更新优化后的dvl帧的状态量
        {
            if (dvl_database[i].is_syn_image == true)                                       //若该DVL帧是DV-syn帧，则将优化后的同步图像帧的状态量更新到该DVL帧的状态量中
            {
                int syn_image_index = dvl_database[i].syn_image_id;
                assert(syn_image_index >= 0);
                assert(syn_image_index <= WINDOW_SIZE);

                dvl_database[i].R = rot_diff * Quaterniond(para_Pose[syn_image_index][6], para_Pose[syn_image_index][3], para_Pose[syn_image_index][4], para_Pose[syn_image_index][5]).normalized().toRotationMatrix();     //更新旋转矩阵
                
                dvl_database[i].P = rot_diff * Vector3d(para_Pose[syn_image_index][0] - para_Pose[0][0],            //更新世界坐标位移
                                        para_Pose[syn_image_index][1] - para_Pose[0][1],
                                        para_Pose[syn_image_index][2] - para_Pose[0][2]) + origin_P0;

                dvl_database[i].V = rot_diff * Vector3d(para_SpeedBias[syn_image_index][0],                         //更新世界坐标速度
                                                            para_SpeedBias[syn_image_index][1],
                                                            para_SpeedBias[syn_image_index][2]);

                dvl_database[i].ba = Vector3d(para_SpeedBias[syn_image_index][3],
                                                para_SpeedBias[syn_image_index][4],
                                                para_SpeedBias[syn_image_index][5]);        //更新加速度零偏

                dvl_database[i].bg = Vector3d(para_SpeedBias[syn_image_index][6],           //更新角速度的零偏
                                                para_SpeedBias[syn_image_index][7],
                                                para_SpeedBias[syn_image_index][8]);
            }
            else                                                                            //若该DVL帧是DV-asyn帧，则直接更新其本身的位姿状态量
            {
                dvl_database[i].R = rot_diff * Quaterniond(para_Pose_dvl[i][6], para_Pose_dvl[i][3], para_Pose_dvl[i][4], para_Pose_dvl[i][5]).normalized().toRotationMatrix();         //更新优化后dvl帧的状态量

                dvl_database[i].P = rot_diff * Vector3d(para_Pose_dvl[i][0] - para_Pose[0][0],                          //更新dvl帧IMU的世界坐标位移
                                        para_Pose_dvl[i][1] - para_Pose[0][1],
                                        para_Pose_dvl[i][2] - para_Pose[0][2]) + origin_P0;
                
                dvl_database[i].V = rot_diff * Vector3d(para_SpeedBias_dvl[i][0],           //更新dvl帧IMU的世界坐标速度
                                        para_SpeedBias_dvl[i][1],
                                        para_SpeedBias_dvl[i][2]);

                dvl_database[i].ba = Vector3d(para_SpeedBias_dvl[i][3],
                                                    para_SpeedBias_dvl[i][4],
                                                    para_SpeedBias_dvl[i][5]);              //更新优化后的加速度零偏
                
                dvl_database[i].bg = Vector3d(para_SpeedBias_dvl[i][6],                     //更新优化后角速度的零偏
                                                    para_SpeedBias_dvl[i][7],
                                                    para_SpeedBias_dvl[i][8]);
            }
        }
    }

    for (int i = 0; i < NUM_OF_CAM; i++)                                                    //遍历相机
    {
        tic[i] = Vector3d(para_Ex_Pose[i][0],                                               //将优化后的IMU相机外参更新到相关属性中
                          para_Ex_Pose[i][1],
                          para_Ex_Pose[i][2]);
        ric[i] = Quaterniond(para_Ex_Pose[i][6],
                             para_Ex_Pose[i][3],
                             para_Ex_Pose[i][4],
                             para_Ex_Pose[i][5]).toRotationMatrix();
    }

    VectorXd dep = f_manager.getDepthVector();                                              //得到特征管理器中特征点的逆深度向量
    for (int i = 0; i < f_manager.getFeatureCount(); i++)                                   //遍历特征点并将优化后的逆深度更新到相关属性中
        dep(i) = para_Feature[i][0];
    f_manager.setDepth(dep);
    if (ESTIMATE_TD)                                                                        //若需估计相机IMU时延，将优化后的时延参数记录到相关属性中
        td = para_Td[0][0];

    // relative info between two loop frame
    if(relocalization_info)                                                                 //若有可用的回环信息
    { 
        Matrix3d relo_r;
        Vector3d relo_t;
        relo_r = rot_diff * Quaterniond(relo_Pose[6], relo_Pose[3], relo_Pose[4], relo_Pose[5]).normalized().toRotationMatrix();        //计算优化后有回环帧的窗口帧的位姿信息
        relo_t = rot_diff * Vector3d(relo_Pose[0] - para_Pose[0][0],
                                     relo_Pose[1] - para_Pose[0][1],
                                     relo_Pose[2] - para_Pose[0][2]) + origin_P0;
        double drift_correct_yaw;
        drift_correct_yaw = Utility::R2ypr(prev_relo_r).x() - Utility::R2ypr(relo_r).x();   //计算回环帧的相对优化后的对应窗口帧偏航角之差
        drift_correct_r = Utility::ypr2R(Vector3d(drift_correct_yaw, 0, 0));                //得到对应偏航角之差对应的旋转矩阵
        drift_correct_t = prev_relo_t - drift_correct_r * relo_t;                           //计算回环帧的相对对应窗口帧优化后偏航角漂移矫正后位置之差 
        relo_relative_t = relo_r.transpose() * (Ps[relo_frame_local_index] - relo_t);       //得到优化后该窗口图像帧在回环帧坐标系中的坐标（有回环的同一窗口帧的位姿复制为两个部分进行优化）
        relo_relative_q = relo_r.transpose() * Rs[relo_frame_local_index];                  //得到优化后该窗口图像帧在回环帧坐标系中的旋转（有回环的同一窗口帧的位姿复制为两个部分进行优化）
        relo_relative_yaw = Utility::normalizeAngle(Utility::R2ypr(Rs[relo_frame_local_index]).x() - Utility::R2ypr(relo_r).x());       //计算得到优化后该窗口VIO帧相对回环帧的偏航角
        //cout << "vins relo " << endl;
        //cout << "vins relative_t " << relo_relative_t.transpose() << endl;
        //cout << "vins relative_yaw " <<relo_relative_yaw << endl;
        relocalization_info = 0;                                                            // 重置有可用的回环信息的标志位

    }
}


bool Estimator::failureDetection()                                                          //追踪失败检测函数
{
    if (f_manager.last_track_num < MIN_FEATRUE_TRACK_NUM)                                   //若新帧与追踪器有着共同的特征点的个数小于2
    {
        ROS_INFO(" little feature %d", f_manager.last_track_num);                           //打印输出提示信息
        //return true;
    }
    if (Bas[WINDOW_SIZE].norm() > MAX_BIAS_ACC)                                             //若最新帧的零偏估计值大小大于门限，则打印零偏过大的提示信息，并返回true表示追踪失败
    {
        ROS_INFO(" big IMU acc bias estimation %f", Bas[WINDOW_SIZE].norm());
        return true;
    }
    if (Bgs[WINDOW_SIZE].norm() > MAX_BIAS_GYR)
    {
        ROS_INFO(" big IMU gyr bias estimation %f", Bgs[WINDOW_SIZE].norm());
        return true;
    }
    /*
    if (tic(0) > 1)
    {
        ROS_INFO(" big extri param estimation %d", tic(0) > 1);
        return true;
    }
    */
    Vector3d tmp_P = Ps[WINDOW_SIZE];                                                       //最新帧的位置值
    if ((tmp_P - last_P).norm() > MAX_TRANS)                                                //若最新帧与次新帧的位置距离大于门限，则打印位移过大提示信息，并返回true表示追踪失败
    {
        ROS_INFO(" Estimator:big translation");
        return true;
    }
    if (abs(tmp_P.z() - last_P.z()) > MAX_Z_TRANS)                                          //若最新帧与次新帧的之间Z轴距离大于门限，则打印Z轴位移过大提示信息，并返回true表示追踪失败
    {
        ROS_INFO(" big z translation");
        return true; 
    }
    Matrix3d tmp_R = Rs[WINDOW_SIZE];                                                       //最新帧的旋转矩阵
    Matrix3d delta_R = tmp_R.transpose() * last_R;                                          //得到最新帧与次新帧之间的相对旋转矩阵
    Quaterniond delta_Q(delta_R);                                                           //得到相对旋转矩阵对应的四元数
    double delta_angle;
    delta_angle = acos(delta_Q.w()) * 2.0 / 3.14 * 180.0;                                   //计算相对旋转对应的角度值
    if (delta_angle > MAX_DELTA_ANGEL)                                                      //若相对旋转值大于设置的门限，则打印提示信息
    {
        ROS_INFO(" big delta_angle ");      
        //return true;
    }
    return false;                                                                           //若上述检测均通过，则返回false表示未检测到追踪失败
}


void Estimator::optimization()                                                              //进行非线性优化的函数
{
    ceres::Problem problem;                                                                 //创建非线性优化问题
    ceres::LossFunction *loss_function_image, *loss_function_pre,*loss_function_mag;        //损失函数
    
    loss_function_mag = nullptr;
    loss_function_pre = nullptr;
    
    //loss_function_image = nullptr;

    loss_function_image = new ceres::CauchyLoss(1.0);                                       //图像特征点的损失核函数 
    
    for (int i = 0; i < WINDOW_SIZE + 1; i++)                                               //遍历滑动窗口中的帧
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();     
        problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);         //将窗口中图像帧IMU的位姿变量加入到优化变量参数中
        problem.AddParameterBlock(para_SpeedBias[i], SIZE_SPEEDBIAS);
    }

    for (int i = 0; i < NUM_OF_CAM; i++)                                                    //遍历相机
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();     
        problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);      //将相机IMU位姿外参变量加入优化问题
        if (!ESTIMATE_EXTRINSIC)                                                            //若有相机IMU外参，则将打印相关信息并将该参数设置为常量
        {
            ROS_DEBUG("fix extinsic param");
            problem.SetParameterBlockConstant(para_Ex_Pose[i]);
        }
        else                                                                                //否则输出估计相机IMU外参的提示信息
            ROS_DEBUG("estimate extinsic param");
    }

    if (ESTIMATE_TD)                                                                        //若需要在线较准相机与IMU的时间偏移量，则将时间偏移量作为变量加入到优化变量中
    {
        problem.AddParameterBlock(para_Td[0], 1);
        //problem.SetParameterBlockConstant(para_Td[0]);
    }

    int dvl_num = dvl_database.size();                                                      //得到dvl测量数据的个数
    if (dvl_num > 0)
    {
        for (int i = 0; i < dvl_num; i++)                                                   //遍历DVL速度测量
        {
            ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();    
            problem.AddParameterBlock(para_Pose_dvl[i], SIZE_POSE, local_parameterization); //将窗口中dvl数据状态变量加入到优化问题中
            problem.AddParameterBlock(para_SpeedBias_dvl[i], SIZE_SPEEDBIAS);
        }
    }

    TicToc t_whole, t_prepare;                                                              //开始计时
    vector2double();                                                                        //将初始化后（前一次优化后）的位姿信息赋给数组类型的相关属性（ceres需要的数据格式）

    if (last_marginalization_info)                                                          //如果存在先验的边缘化信息
    {
        // construct new marginlization_factor
        MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);           //构造边缘化因子
        problem.AddResidualBlock(marginalization_factor, loss_function_mag,                 
                                 last_marginalization_parameter_blocks);                    //向优化问题添加边缘化因子残差
    }

    for (int i = 0; i < WINDOW_SIZE; i++)                                                   //遍历窗口的图像帧，添加图像预积分的约束
    {
        int j = i + 1;                                                                      //得到下一帧的帧号（为了找到对应预积分的地址）
        if (pre_integrations_vid[j]->sum_dt > MAX_PRE_INTEGRATION_TIME)                     //若对应预积分的时间大于预设值，则认为预积分不可靠，不加入优化
            continue;

        IMUFactor* imu_factor = new IMUFactor(pre_integrations_vid[j]);                     //该预积分的代价函数地址
        
        if (image_last_is_dvl[j] == false)                                                  //图像的上一帧是图像帧
        {
            problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);       //将该预积分因子加入优化问题（代价函数中包含了残差关于优化变量的雅可比矩阵）
        }  
        else                                                                                //图像的上一帧是DVL帧
        {
            int dvl_index = image_last_dvl_index[j];                                        //得到上一DVL帧的索引
            assert(dvl_index >= 0);
            assert(dvl_index < dvl_num);
            if (dvl_database[dvl_index].is_syn_image == true)                               //若上一DVL帧是DV-syn帧
            {
                int syn_image_index = dvl_database[dvl_index].syn_image_id;
                assert(syn_image_index == i);                                               //将与该DVL帧同步的图像帧对应的状态量作为优化变量
                problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
            }
            else                                                                            //否则，将DVL帧对应的状态量作为优化变量
            {
                problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose_dvl[dvl_index], para_SpeedBias_dvl[dvl_index], para_Pose[j], para_SpeedBias[j]); 
            }       
        }
    }

    int f_m_cnt = 0;                                                                        //重投影误差因子的个数

    int feature_index = -1;                                                                 //有效特征点在特征点逆深度参数数组中的索引

    for (auto &it_per_id : f_manager.feature)                                               //遍历特征管理器的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                            //得到该特征点观测信息的条数

        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点是无效的，则停止本次循环
        {
            continue;
        }

        ++feature_index;                                                                    //计算该有效特征点在特征点逆深度参数数组中的索引

        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;                               //得到其起始帧及起始帧的前一帧的帧号

        Vector3d pts_i = it_per_id.feature_per_frame[0].point;                              //得到该特征点在其起始帧的归一相机坐标

        for (auto &it_per_frame : it_per_id.feature_per_frame)                              //遍历该特征点的观测信息
        {
            imu_j++;                                                                        //j帧帧号递增
            if (imu_i == imu_j)                                                             //若两帧都是初始帧则停止本次循环
            {
                continue;
            }

            Vector3d pts_j = it_per_frame.point;                                            //得到特征点在第j帧的归一相机坐标
            if (ESTIMATE_TD)                                                                //若需要在线较准IMU与相机之间的时延（本系统不需要在线较准）
            {                                                                               //按照在线较准构建重投影误差因子
                    ProjectionTdFactor *f_td = new ProjectionTdFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                     it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td,
                                                                     it_per_id.feature_per_frame[0].uv.y(), it_per_frame.uv.y());
                    problem.AddResidualBlock(f_td, loss_function_image, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]);        //将在线校准时延的重投影误差因子加入优化问题
                    /*
                    double **para = new double *[5];
                    para[0] = para_Pose[imu_i];
                    para[1] = para_Pose[imu_j];
                    para[2] = para_Ex_Pose[0];
                    para[3] = para_Feature[feature_index];
                    para[4] = para_Td[0];
                    f_td->check(para);
                    */
            }
            else
            {
                ProjectionFactor *f = new ProjectionFactor(pts_i, pts_j);                   //构建重投影误差因子
                problem.AddResidualBlock(f, loss_function_image, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index]);         //将重投影误差因子加入优化问题
            }
            f_m_cnt++;                                                                      //重投影误差因子的个数加一
        }
    }
        
    //ROS_WARN("visual measurement count: %d", f_m_cnt);                                    //打印输出重投影误差因子的个数

    if (dvl_num > 0)                                                                        //添加dvl约束
    {
        ceres::LossFunction  *loss_function_dvl;                                            //DVL因子核函数
        loss_function_dvl = nullptr; 
        //loss_function_dvl = new ceres::HuberLoss(30.0);
        
        for (int i = 0; i < dvl_num; i++)                                                   //添加dvl的预积分约束
        {
            if (dvl_database[i].is_syn_image == true)                                       //若与图像同步，则不添加此部分的预积分约束
                continue;
            if (dvl_database[i].pre_integration->sum_dt > MAX_PRE_INTEGRATION_TIME)         //若DVL帧对应的预积分时长大于预设值，则停止本次循环
                continue;
            
            IMUFactor*imu_factor = new IMUFactor(dvl_database[i].pre_integration);          //建立预积分因子
            if (dvl_database[i].last_is_dvl == true)                                        //若该dvl数据的上一状态量为dvl帧
            {
                int last_dvl_index = dvl_database[i].last_dvl_index;                        //将两个dvl状态量的预积分因子添加进优化问题
                assert(last_dvl_index == i-1);
                if (dvl_database[i-1].is_syn_image == true)                                 //若上一DVL帧与图像帧同步
                {
                    int image_index = dvl_database[i-1].syn_image_id;
                    assert(image_index >= 0);
                    assert(image_index <= WINDOW_SIZE);                                     //将对应同步的图像帧状态量添加进优化问题
                    problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose[image_index], para_SpeedBias[image_index], para_Pose_dvl[i], para_SpeedBias_dvl[i]);
                }
                else                                                                        //否则，将DVL帧对应的状态量添加进优化问题
                    problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose_dvl[i-1], para_SpeedBias_dvl[i-1], para_Pose_dvl[i], para_SpeedBias_dvl[i]);
            }
            else                                                                            //若该dvl数据的上一帧为图像帧
            {
                int last_image_index = dvl_database[i].last_image_index;                    //将图像和dvl状态量的预积分因子添加进优化问题
                assert(last_image_index >= 0);
                assert(last_image_index <= WINDOW_SIZE);
                problem.AddResidualBlock(imu_factor, loss_function_pre, para_Pose[last_image_index], para_SpeedBias[last_image_index], para_Pose_dvl[i], para_SpeedBias_dvl[i]);
            }
        }

        for (int i = 0; i < dvl_num; i++)                                                   //添加dvl的速度约束
        {
            DVLfactor* dvl_factor = new DVLfactor(dvl_database[i].Vid, dvl_database[i].angular_vel);                //建立dvl残差因子
            if (dvl_database[i].is_syn_image == true)                                       //若该DVL帧与图像同步
            {
                int syn_image_index = dvl_database[i].syn_image_id;                         //直接将对应同步的图像的状态量作为dvl因子的优化变量
                assert(syn_image_index >= 0);
                assert(syn_image_index <= WINDOW_SIZE);
                 problem.AddResidualBlock(dvl_factor, loss_function_dvl, para_Pose[syn_image_index], para_SpeedBias[syn_image_index]);  
            }
            else                                                                            //若该速度与图像异步，优化对象为dvl的状态量
            {
                problem.AddResidualBlock(dvl_factor, loss_function_dvl, para_Pose_dvl[i], para_SpeedBias_dvl[i]);
            }      
        }
    }

    ROS_DEBUG("prepare for ceres: %f", t_prepare.toc());                                    //打印输出向优化问题添加因子的时间

    if(relocalization_info)                                                                 //若有可用的回环信息
    {
        //printf("set relocalization factor! \n");
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();         //有回环帧的对应帧位姿参数本地化
        problem.AddParameterBlock(relo_Pose, SIZE_POSE, local_parameterization);            //将回环帧对应帧位姿参数加入优化问题
        int retrive_feature_index = 0;
        int feature_index = -1;                                                             //特征点的索引
        for (auto &it_per_id : f_manager.feature)                                           //遍历特征点管理器中的特征点
        {
            it_per_id.used_num = it_per_id.feature_per_frame.size();                        //计算该特征点被观测到的次数
            if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))      //判断该特征点是否有效
                continue;
            ++feature_index;                                                                //特征点索引递增
            int start = it_per_id.start_frame;                                              //得到该特征点的起始帧号
            if(start <= relo_frame_local_index)                                             //若该特征点的起始帧号小于等于回环帧对应帧在窗口中的索引号
            {   
                while((int)match_points[retrive_feature_index].z() < it_per_id.feature_id)  //循环查找ID大于等于该特征点ID的回环帧特征点
                {
                    retrive_feature_index++;
                }
                if((int)match_points[retrive_feature_index].z() == it_per_id.feature_id)    //若回环帧特征点ID等于该特征点ID
                {
                    Vector3d pts_j = Vector3d(match_points[retrive_feature_index].x(), match_points[retrive_feature_index].y(), 1.0);                   //得到该回环帧特征点的归一相机坐标
                    Vector3d pts_i = it_per_id.feature_per_frame[0].point;                  //得到该特征点在起始帧中的归一相机坐标
                    
                    ProjectionFactor *f = new ProjectionFactor(pts_i, pts_j);               //构建回环带来的重投影残差因子
                    problem.AddResidualBlock(f, loss_function_image, para_Pose[start], relo_Pose, para_Ex_Pose[0], para_Feature[feature_index]);      //将该因子加入优化问题中
                    retrive_feature_index++;        
                }     
            }
        }
    }
    
    //ROS_INFO("dvl_num: %d, tracked_num: %d",latest_image_has_dvl_num, trackedNum[frame_count]);
    if ((latest_image_has_dvl_num == 0) && (trackedNum[WINDOW_SIZE - 1] < 50))              //更新边缘化选择结果
    {
        marginalization_flag = MARGIN_SECOND_NEW;
    }
    
    ceres::Solver::Options options;                                                         //非线性优化的选项
    options.linear_solver_type = ceres::DENSE_SCHUR;                                        //设置求解器类型
    //options.num_threads = 2;
    options.trust_region_strategy_type = ceres::DOGLEG;                                     //设置置信区域类型
    options.max_num_iterations = NUM_ITERATIONS;                                            //设置最大迭代次数
    //options.use_explicit_schur_complement = true;
    //options.minimizer_progress_to_stdout = true;
    //options.use_nonmonotonic_steps = true;
    if (marginalization_flag == MARGIN_OLD)                                                 //按照边缘化的种类设置最大求解时间
        options.max_solver_time_in_seconds = SOLVER_TIME * 4.0 / 5.0;
    else
        options.max_solver_time_in_seconds = SOLVER_TIME;
    TicToc t_solver;                                                                        //开始计时：记录求解器求解所耗时间
    ceres::Solver::Summary summary;                                                         //求解结果
    ceres::Solve(options, &problem, &summary);                                              //进行非线性优化
    //cout << summary.BriefReport() << endl;
    //ROS_INFO("Iterations : %d", static_cast<int>(summary.iterations.size()));             //计算打印迭代次数
    ROS_DEBUG("solver costs: %f", t_solver.toc());                                          //计算打印求解所耗时间

    double2vector();                                                                        //将求解结果的数据格式转换到eigen格式

    TicToc t_whole_marginalization;
    if (marginalization_flag == MARGIN_OLD)                                                 //若边缘化最老图像帧
    {
        MarginalizationInfo *marginalization_info = new MarginalizationInfo();              //建立一个新的边缘化信息类
        vector2double();                                                                    //将估计器中帧位姿等属性转为数组

        if (last_marginalization_info)                                                      //若本次优化时包含边缘化信息
        {
            vector<int> drop_set;                                                           //与第一帧优化变量有关的边缘化变量索引
            for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)            //遍历本次优化边缘化参数块地址
            {
                if (last_marginalization_parameter_blocks[i] == para_Pose[0] ||
                    last_marginalization_parameter_blocks[i] == para_SpeedBias[0])          //若本次边缘化参数的地址与第一帧参数的地址相同
                    drop_set.push_back(i);                                                  //记录第一帧相关参数在边缘化参数块信息中的索引
            }
            // construct new marginlization_factor
            MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);       //按照本次优化的边缘化信息构建边缘化因子
            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,                //按照边缘化因子信息构建残差信息
                                                                           last_marginalization_parameter_blocks,
                                                                           drop_set);

            marginalization_info->addResidualBlockInfo(residual_block_info);                //将上一次根据边缘化信息构建的残差信息加到新的边缘化信息当中
        }

        {
            if (pre_integrations[1]->sum_dt < MAX_PRE_INTEGRATION_TIME)                     //若窗口中第二帧的预积分时间小于预设值
            {
                IMUFactor* imu_factor = new IMUFactor(pre_integrations[1]);                 //建立第二帧对应的预积分因子
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(imu_factor, loss_function_pre,
                                                                           vector<double *>{para_Pose[0], para_SpeedBias[0], para_Pose[1], para_SpeedBias[1]},
                                                                           vector<int>{0, 1});              //利用第一帧与第二帧之间的预积分因子建立残差信息
                marginalization_info->addResidualBlockInfo(residual_block_info);            //将新建的残差信息加入到边缘化信息中
            }
        }

        {
            int feature_index = -1;
            for (auto &it_per_id : f_manager.feature)                                       //遍历特征管理器中特征点
            {
                it_per_id.used_num = it_per_id.feature_per_frame.size();                    //得到该特征点被观测的次数
                if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))  //若该特征点无效则停止本次循环
                    continue;

                ++feature_index;                                                            //得到该特征点的索引

                int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;                       //得到其起始帧号及前一帧帧号
                if (imu_i != 0)                                                             //若起始帧的不是第一帧则停止本次循环
                    continue;

                Vector3d pts_i = it_per_id.feature_per_frame[0].point;                      //得到其在起始帧的归一相机坐标

                for (auto &it_per_frame : it_per_id.feature_per_frame)                      //遍历该特征点的观测信息
                {
                    imu_j++;
                    if (imu_i == imu_j)
                        continue;
                    
                    Vector3d pts_j = it_per_frame.point;                                    //得到该特征点的j帧观测的归一相机坐标
                    if (ESTIMATE_TD)                                                        //若需要估计延迟参数
                    {
                        ProjectionTdFactor *f_td = new ProjectionTdFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td,
                                                                          it_per_id.feature_per_frame[0].uv.y(), it_per_frame.uv.y());      //构建延迟的重投影误差因子
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f_td, loss_function_image,
                                                                                        vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]},
                                                                                        vector<int>{0, 3});     //按照延迟重投影误差因子构建残差信息
                        marginalization_info->addResidualBlockInfo(residual_block_info);    //将残差信息加入到边缘化信息中
                    }
                    else                                                                    //不进行延迟参数的估计
                    {
                       
                        ProjectionFactor *f = new ProjectionFactor(pts_i, pts_j);           //得到对应的重投影残差因子
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function_image,
                                                                                       vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index]},
                                                                                       vector<int>{0, 3});      //按照重投影误差因子构建残差信息
                        marginalization_info->addResidualBlockInfo(residual_block_info);    //将残差信息加入到边缘化信息中       
                    }
                }
            }
        }

        TicToc t_pre_margin;
        marginalization_info->preMarginalize();                                             //进行预边缘化
        ROS_DEBUG("pre marginalization %f ms", t_pre_margin.toc());                         //打印输出预边缘化耗时
        
        TicToc t_margin;
        marginalization_info->marginalize();                                                //进行边缘化
        ROS_DEBUG("marginalization %f ms", t_margin.toc());                                 //打印输出边缘化耗时

        std::unordered_map<long, double *> addr_shift;                                      //窗口地址偏移容器
        for (int i = 1; i <= WINDOW_SIZE; i++)                                              //遍历窗口中的图像帧
        {
            addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];            //将上一帧的位姿地址赋给本帧对应索引位置的属性
            addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
        }
        for (int i = 0; i < NUM_OF_CAM; i++)            
            addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];
        if (ESTIMATE_TD)
        {
            addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];
        }
        vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);       //计算下次优化时边缘化因子对应优化变量参数的地址

        if (last_marginalization_info)                                                      //若有本次优化时包含的边缘化信息，则删除对应的边缘化信息
            delete last_marginalization_info;
        last_marginalization_info = marginalization_info;                                   //将新建的边缘化信息赋给相关属性，便于下次优化
        last_marginalization_parameter_blocks = parameter_blocks;                           //将需要保留的参数地址赋给相关属性，便于下次优化
        
    }
    else                                                                                    //若边缘化次新帧
    {
        if (last_marginalization_info &&                                                    //若本次优化中包含边缘化信息，并且优化参数包含次新帧的位姿
            std::count(std::begin(last_marginalization_parameter_blocks), std::end(last_marginalization_parameter_blocks), para_Pose[WINDOW_SIZE - 1]))
        {       
                                                                                            //次新帧滑出窗口时，其视觉约束直接丢弃
            MarginalizationInfo *marginalization_info = new MarginalizationInfo();          //建立新的边缘化信息
            vector2double();                                                                //转化数据格式
            if (last_marginalization_info)                                                  //判断无效，一定会执行下列代码
            {
                vector<int> drop_set;
                for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)                        //遍历本次优化中的边缘化信息参数
                {  
                    ROS_ASSERT(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]);                    //若本次优化中的边缘化信息参数包含次新帧的速度零偏信息，则打印输出提示信息
                    if (last_marginalization_parameter_blocks[i] == para_Pose[WINDOW_SIZE - 1])                                 //若本次优化中的边缘化信息参数包含次新帧的位姿信息，则记录其在边缘化参数中的索引
                        drop_set.push_back(i);
                }
                // construct new marginlization_factor
                MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);           //按本次优化的边缘化信息构造边缘化因子
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                               last_marginalization_parameter_blocks,
                                                                               drop_set);   //利用本次优化的边缘化因子构建残差信息

                marginalization_info->addResidualBlockInfo(residual_block_info);            //将本次优化的边缘化因子构建残差信息加到新建的边缘化信息中
            }

            TicToc t_pre_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->preMarginalize();                                         //进行边缘化信息的预边缘化，并打印输出提示信息及耗时
            ROS_DEBUG("end pre marginalization, %f ms", t_pre_margin.toc());

            TicToc t_margin;
            ROS_DEBUG("begin marginalization");
            marginalization_info->marginalize();                                            //进行边缘化，并打印输出提示信息及耗时
            ROS_DEBUG("end marginalization, %f ms", t_margin.toc());
            
            std::unordered_map<long, double *> addr_shift;
            for (int i = 0; i <= WINDOW_SIZE; i++)                                          //遍历窗口中的图像帧
            {
                if (i == WINDOW_SIZE - 1)                                                   //若为次新帧则停止本次循环
                    continue;
                else if (i == WINDOW_SIZE)                                                  //若为最新帧
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];    //记录最新帧在下一次窗口优化时的地址
                    addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
                }
                else                                                                        //若为其他帧
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i];        //记录其他帧在下一次窗口优化时的地址
                    addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i];
                }
            }
            for (int i = 0; i < NUM_OF_CAM; i++)                                            //相机参数及时延参数
                addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];
            if (ESTIMATE_TD)
            {
                addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];
            }
            
            vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);       //计算下次优化时边缘化因子对应优化变量参数的地址
            if (last_marginalization_info)                                                  //若有本次优化时包含的边缘化信息，则删除对应的边缘化信息
                delete last_marginalization_info;
            last_marginalization_info = marginalization_info;                               //将新建的边缘化信息赋给相关属性，便于下次优化
            last_marginalization_parameter_blocks = parameter_blocks;                       //将需要保留的参数地址赋给相关属性，便于下次优化
            
        }
    }
   
    ROS_DEBUG("whole marginalization costs: %f", t_whole_marginalization.toc());            //打印输出构建边缘化信息时间
    t_opmi = t_whole.toc();
    ROS_DEBUG("whole time for ceres: %f", t_opmi);                                          //打印输出本次后端优化所耗时间
}

void Estimator::slideWindow()                                                               //窗口滑动函数
{
    TicToc t_margin;                                                                        //开始计时
    if (marginalization_flag == MARGIN_OLD)                                                 //若边缘化的是最老帧
    {
        double t_0 = Headers[0].stamp.toSec();                                              //得到最老帧的时间戳
        back_R0 = Rs[0];                                                                    //记录滑窗前最老帧的状态量
        back_P0 = Ps[0];
        if (frame_count == WINDOW_SIZE)                                                     //若窗口是满的
        {
            int dvl_num = dvl_database.size();                                              //滑窗中包含的DVL帧总数
            int out_dvl_num = 0;                                                            //滑出窗口的dvl帧的个数
            if (dvl_num > 0)                                                                //若滑窗中包含DVL帧                                                            
            {
                for (int i = 0; i < dvl_num; i++)                                           //遍历DVL帧
                {
                    if (dvl_database[i].last_image_index == 0)                              //若该DVL帧的上一帧是最老图像帧
                    {
                        out_dvl_num++;                                                      //需要滑出该DVL帧
                        if (dvl_database[i].pre_integration != nullptr)                     //清除该DVL帧对应的IMU预积分
                        {
                            delete dvl_database[i].pre_integration;
                            dvl_database[i].pre_integration = nullptr;
                        }     
                    }
                }

                if (out_dvl_num > 0)                                                        //在dvl数据库中删除对应dvl数据
                    dvl_database.erase(dvl_database.begin(),dvl_database.begin() + out_dvl_num);

                dvl_num = dvl_database.size();                                              //滑窗中剩余的DVL帧个数
                if (dvl_num > 0)                                                            //若还存在DVL帧数据
                {
                    for (int i = 0; i < dvl_num; i++)                                       //更新剩余DVL帧的相关索引信息
                        dvl_database[i].windowIndexSlide(1, out_dvl_num);
                }   
            }

            for (int i = 0; i < WINDOW_SIZE; i++)                                           //遍历滑窗中除最新帧的其他图像帧
            {
                std::swap(pre_integrations[i], pre_integrations[i + 1]);                    //前移预积分对象
                std::swap(pre_integrations_vid[i], pre_integrations_vid[i + 1]);

                dt_buf[i].swap(dt_buf[i + 1]);                                              //前移积分时间长度属性
                linear_acceleration_buf[i].swap(linear_acceleration_buf[i + 1]);            //前移预积分加速度、角速度属性
                angular_velocity_buf[i].swap(angular_velocity_buf[i + 1]);

                dt_buf_vid[i].swap(dt_buf_vid[i + 1]);                                      //前移积分时间长度属性
                linear_acceleration_buf_vid[i].swap(linear_acceleration_buf_vid[i + 1]);    //前移预积分加速度、角速度属性
                angular_velocity_buf_vid[i].swap(angular_velocity_buf_vid[i + 1]);

                Headers[i] = Headers[i + 1];                                                //前移报头信息
                Ps[i].swap(Ps[i + 1]);                                                      //前移位移、速度、零偏属性        
                Vs[i].swap(Vs[i + 1]);
                Rs[i].swap(Rs[i + 1]);                                                      //前移旋转矩阵
                Bas[i].swap(Bas[i + 1]);
                Bgs[i].swap(Bgs[i + 1]);

                image_last_is_dvl[i] = image_last_is_dvl[i+1];                              //前移相关属性
                image_has_syn_dvl[i] = image_has_syn_dvl[i+1];
                image_last_dvl_index[i] = image_last_dvl_index[i+1] - out_dvl_num;
                
                trackedNum[i] = trackedNum[i+1];                                            //前移特征点个数信息
            }

            Headers[WINDOW_SIZE] = Headers[WINDOW_SIZE - 1];                                //初始化（未来）最新图像帧的相关信息
            Ps[WINDOW_SIZE] = Ps[WINDOW_SIZE - 1];
            Vs[WINDOW_SIZE] = Vs[WINDOW_SIZE - 1];
            Rs[WINDOW_SIZE] = Rs[WINDOW_SIZE - 1];
            Bas[WINDOW_SIZE] = Bas[WINDOW_SIZE - 1];
            Bgs[WINDOW_SIZE] = Bgs[WINDOW_SIZE - 1];

            image_last_is_dvl[WINDOW_SIZE] = false;                                         //设置相关标志位
            image_last_is_dvl[0] = false;
            image_has_syn_dvl[WINDOW_SIZE] = false;
            image_last_dvl_index[WINDOW_SIZE] = -1;
            image_last_dvl_index[0] = -1;

            trackedNum[WINDOW_SIZE] = 0;

            delete pre_integrations[WINDOW_SIZE];                                           //删除最后一图像帧对应的预积分（实际上为滑出窗口第一帧对应的预积分对象）
            delete pre_integrations_vid[WINDOW_SIZE];
            pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};          //为最新帧建立一个新的预积分对象
            pre_integrations_vid[WINDOW_SIZE] = nullptr;

            dt_buf[WINDOW_SIZE].clear();                                                    //清空最新图像帧对应的预积分缓冲器的数据
            linear_acceleration_buf[WINDOW_SIZE].clear();
            angular_velocity_buf[WINDOW_SIZE].clear();

            dt_buf_vid[WINDOW_SIZE].clear();                                                //清空最新帧对应的预积分缓冲器的数据
            linear_acceleration_buf_vid[WINDOW_SIZE].clear();
            angular_velocity_buf_vid[WINDOW_SIZE].clear();

            if (true || solver_flag == INITIAL)                                             //该判断无效，一定执行
            {
                map<double, ImageFrame>::iterator it_0;                                     //得到图像帧数据库的指针
                it_0 = all_image_frame.find(t_0);                                           //在图像数据库中找到第一帧对应的图像信息地址
                delete it_0->second.pre_integration;                                        //删除第一帧图像中包含的预积分对象
                it_0->second.pre_integration = nullptr;                                     //第一帧图像中包含的预积分对象地址置为空
 
                for (map<double, ImageFrame>::iterator it = all_image_frame.begin(); it != it_0; ++it)      //遍历删除的滑窗第一图像帧之前的图像帧
                {
                    if (it->second.pre_integration)                                         //删除对应图像中包含的预积分对象
                        delete it->second.pre_integration;
                    it->second.pre_integration = NULL;                                      //对应图像中包含的预积分对象地址置为空
                }

                all_image_frame.erase(all_image_frame.begin(), it_0);                       //在图像数据库中删除滑出窗口第一帧之前的帧
                all_image_frame.erase(t_0);                                                 //在图像数据库中滑出窗口的第一帧

            }
            slideWindowOld();                                                               //特征点管理器滑出最老帧对应特征点
        }
    }
    else                                                                                    //若边缘化的是次新图像帧
    {
        if (frame_count == WINDOW_SIZE)                                                     //此时的帧的数量必须为窗口长度（即为非线性优化阶段，窗口已满）
        {
            int dvl_num = dvl_database.size();                                              //得到滑窗中的DVL帧数量
            if (dvl_num > 0)                                                                //若存在DVL帧
            {
                for (int i = 0; i < dvl_num; i++)                                           //遍历DVL帧
                {
                    if (dvl_database[i].last_image_index == WINDOW_SIZE - 1)                //若DVL帧的前一图像帧是次新图像帧
                    {
                        if (dvl_database[i].is_syn_image == true)                           //若该帧与次新图像帧同步
                        {
                            dvl_database[i].is_syn_image = false;                           //重新设置是否同步的相关信息
                            dvl_database[i].syn_image_id = -1;
                            dvl_database[i].last_image_index = WINDOW_SIZE - 2;
                            dvl_database[i].last_is_dvl = image_last_is_dvl[WINDOW_SIZE - 1];
                        }
                        else                                                                //若与次新图像帧不同步
                        {
                            dvl_database[i].windowIndexSlide(1,0);                          //更新该帧的索引信息
                            if (dvl_database[i].last_is_dvl == false)                       //若该帧的前一帧是图像帧
                            {
                                dvl_database[i].last_is_dvl = image_last_is_dvl[WINDOW_SIZE - 1];                       //更新索引标志位

                                vector<double> dt_buf_temp = dvl_database[i].pre_integration->dt_buf;                   //得到该DVL帧原始IMU预积分对象中包含的IMU测量数据的时间长度、加速度、角速度缓存器
                                vector<Eigen::Vector3d> acc_buf_temp = dvl_database[i].pre_integration->acc_buf;
                                vector<Eigen::Vector3d> gyr_buf_temp = dvl_database[i].pre_integration->gyr_buf;
                                delete dvl_database[i].pre_integration;                                                 //删除原始预积分

                                dvl_database[i].pre_integration = pre_integrations_vid[WINDOW_SIZE - 1];                //将次新帧的预积分设置为新的本DVL帧的IMU预积分
                                pre_integrations_vid[WINDOW_SIZE - 1] = nullptr;

                                for (unsigned int j = 0; j < dt_buf_temp.size(); j++)                                   //将原始IMU预积分的相关测量加到新的IMU预积分中
                                {
                                    double temp_dt = dt_buf_temp[j];
                                    Vector3d temp_acc = acc_buf_temp[j];
                                    Vector3d temp_gyr = gyr_buf_temp[j];

                                    dvl_database[i].pre_integration->push_back(temp_dt, temp_acc, temp_gyr);
                                }
                            }
                        }
                    }

                    if (dvl_database[i].last_image_index == WINDOW_SIZE)                    //若DVL帧的前一图像帧为最新帧（该帧只能为与最新帧同步的DV-syn帧）
                        dvl_database[i].windowIndexSlide(1,0);                              //更新该DVL帧的相关索引信息
                }
            }

            for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)                   //遍历最新图像帧的预积分时间长度缓冲器
            {
                double tmp_dt = dt_buf[frame_count][i];                                     //得到对应IMU测量值的测量时间、加速度、角速度
                Vector3d tmp_linear_acceleration = linear_acceleration_buf[frame_count][i];
                Vector3d tmp_angular_velocity = angular_velocity_buf[frame_count][i];

                pre_integrations[frame_count - 1]->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);        //将该测量值加入次新帧对应的预积分

                dt_buf[frame_count - 1].push_back(tmp_dt);                                  //在次新帧IMU测量数据缓存器中加入该测量数据
                linear_acceleration_buf[frame_count - 1].push_back(tmp_linear_acceleration);
                angular_velocity_buf[frame_count - 1].push_back(tmp_angular_velocity);
            }

            Headers[frame_count - 1] = Headers[frame_count];                                //将最新帧的相关属性复制到次新帧的相关属性当中
            Ps[frame_count - 1] = Ps[frame_count];
            Vs[frame_count - 1] = Vs[frame_count];
            Rs[frame_count - 1] = Rs[frame_count];
            Bas[frame_count - 1] = Bas[frame_count];
            Bgs[frame_count - 1] = Bgs[frame_count];
            
            trackedNum[frame_count - 1] = trackedNum[frame_count];
            trackedNum[frame_count] = 0;
           
            if (image_last_is_dvl[frame_count] == true)                                     //若最新图像帧的上一帧是DVL帧
            {
               
                if (pre_integrations_vid[frame_count - 1])                                  //删除最新图像的对应预积分
                    delete pre_integrations_vid[frame_count - 1];
                
                pre_integrations_vid[frame_count - 1] = pre_integrations_vid[frame_count];  //将最新帧的IMU预积分转到次新帧中
                pre_integrations_vid[frame_count] = nullptr;

                dt_buf_vid[frame_count - 1] = dt_buf_vid[frame_count];                      //转移相关缓存数据
                linear_acceleration_buf_vid[frame_count - 1] = linear_acceleration_buf_vid[frame_count];
                angular_velocity_buf_vid[frame_count - 1] = angular_velocity_buf_vid[frame_count];

                dt_buf_vid[frame_count].clear();                                            //清空最新帧对应IMU预积分的相关缓存数据
                linear_acceleration_buf_vid[frame_count].clear();
                angular_velocity_buf_vid[frame_count].clear();
            }
            else                                                                            //若最新图像帧的上一帧是图像帧
            {
                for (int i = 0; i < dt_buf_vid[frame_count].size(); i++)                    //遍历最新图像帧的IMU缓存数据
                {
                    double tmp_dt = dt_buf_vid[frame_count][i];                             //得到对应IMU测量值的测量时间、加速度、角速度
                    Vector3d tmp_linear_acceleration = linear_acceleration_buf_vid[frame_count][i];
                    Vector3d tmp_angular_velocity = angular_velocity_buf_vid[frame_count][i];
        
                    pre_integrations_vid[frame_count - 1]->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);        //将该测量值加入次新帧对应的预积分
                    
                    dt_buf_vid[frame_count - 1].push_back(tmp_dt);                          //在次新帧IMU测量数据缓存器中加入该测量数据
                    linear_acceleration_buf_vid[frame_count - 1].push_back(tmp_linear_acceleration);
                    angular_velocity_buf_vid[frame_count - 1].push_back(tmp_angular_velocity);
                }
                
                if (pre_integrations_vid[WINDOW_SIZE])                                      //删除最新帧对应的IMU预积分
                    delete pre_integrations_vid[WINDOW_SIZE];
                pre_integrations_vid[WINDOW_SIZE] = nullptr;

                dt_buf_vid[WINDOW_SIZE].clear();                                            //清空最新帧对应IMU预积分的相关缓存数据      
                linear_acceleration_buf_vid[WINDOW_SIZE].clear();
                angular_velocity_buf_vid[WINDOW_SIZE].clear();
            }

            if (image_last_is_dvl[frame_count] == true)                                     //若最新帧的前一帧的是DVL帧，则将次新帧的相关标志位设置为相同值
                image_last_is_dvl[frame_count - 1] = true;

            image_last_is_dvl[frame_count] = false;                                         //最新图像帧的相关标志位进行初始化

            image_has_syn_dvl[frame_count - 1] = image_has_syn_dvl[frame_count];            //设置次新图像帧是否有同步的DVL帧的标志位
            image_has_syn_dvl[frame_count] = false;

            image_last_dvl_index[frame_count - 1] = image_last_dvl_index[frame_count];      //设置次新图像帧的上一DVL帧的索引
            image_last_dvl_index[frame_count] = -1;

            delete pre_integrations[WINDOW_SIZE];                                           //删除最新帧的旧的预积分对象
            pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};                  //为最新帧建立新的预积分对象

            dt_buf[WINDOW_SIZE].clear();                                                    //初始化最新帧的IMU测量数据缓冲器
            linear_acceleration_buf[WINDOW_SIZE].clear();
            angular_velocity_buf[WINDOW_SIZE].clear();

            slideWindowNew();                                                               //进行删除次新帧特征点滑窗操作
        }
    }
}

// real marginalization is removed in solve_ceres()
void Estimator::slideWindowNew()
{
    sum_of_front++;                                                                         //窗口前端剔除次新帧的数量加一
    f_manager.removeFront(frame_count);                                                     //特征点管理器删除次新帧的观测信息并进行特征点的滑窗前移
}

// real marginalization is removed in solve_ceres()
void Estimator::slideWindowOld()                                                            //特征点管理器滑出最老帧对应特征点的函数
{
    sum_of_back++;                                                                          //滑出窗口的最老帧数量加一

    bool shift_depth = solver_flag == NON_LINEAR ? true : false;                            //判断是否为非线性优化阶段
    if (shift_depth)                                                                        //若为非线性优化阶段
    {
        Matrix3d R0, R1;
        Vector3d P0, P1;
        R0 = back_R0 * ric[0];                                                              //得到滑出窗口最老图像帧的相机世界坐标旋转矩阵
        R1 = Rs[0] * ric[0];                                                                //得到新的最老帧的相机世界坐标（滑动之前为次老帧）旋转矩阵
        P0 = back_P0 + back_R0 * tic[0];                                                    //得到滑出窗口最老图像帧的相机世界坐标位移
        P1 = Ps[0] + Rs[0] * tic[0];                                                        //得到新的最老图像帧的相机世界坐标（滑动之前为次老帧）位移      
        f_manager.removeBackShiftDepth(R0, P0, R1, P1);                                     //将特征点管理器中的特征点进行滑动
    }
    else                                                                                    //若不是非线性优化阶段
        f_manager.removeBack();                                                             //将特征点管理器中的特征点进行滑动
}

void Estimator::setReloFrame(double _frame_stamp, int _frame_index, vector<Vector3d> &_match_points, Vector3d _relo_t, Matrix3d _relo_r)
{                                                                                           //将传入的帧（时间戳、位姿图帧ID、含有的特征点世界坐标、世界坐标位姿）设置为估计器回环帧的函数
    relo_frame_stamp = _frame_stamp;                                                        //得到检测到回环帧的新帧的时间戳
    relo_frame_index = _frame_index;                                                        //得到有回环帧的窗口帧位姿图ID
    match_points.clear();                                                                   //清空回环帧特征点容器
    match_points = _match_points;                                                           //重新设置回环帧特征点
    prev_relo_t = _relo_t;                                                                  //记录回环帧初始的世界坐标位姿
    prev_relo_r = _relo_r;
    for(int i = 0; i < WINDOW_SIZE; i++)                                                    //遍历窗口中的图像帧
    {
        if(relo_frame_stamp == Headers[i].stamp.toSec())                                    //若该窗口中的帧是检测到回环帧的新帧
        {
            relo_frame_local_index = i;                                                     //记录对应帧在窗口中的索引
            relocalization_info = 1;                                                        //是否有可用回环信息的标志位置为1
            for (int j = 0; j < SIZE_POSE; j++)
                relo_Pose[j] = para_Pose[i][j];                                             //设置检测到回环帧的新帧的位姿初始值（即复制一份数据）
        }
    }
}

void Estimator::recordTrackFeatureNum(const int feature_num,const int tracked_num,const std_msgs::Header &header)
{
    std::ofstream fout(VID_SLAM_TRACK_FEATRUE_NUM_PATH, std::ios::app);                         //输出特征点的追踪信息
        fout.setf(ios::fixed, ios::floatfield);                                             //设置为输出常规小数的格式，设置输出位数控制的是小数点部分
        fout.precision(0);                                                                  //固定0为小数点（即不要小数点）
        fout << header.stamp.toSec() * 1e9 << ",";                                          //打印输出时间戳
        fout << header.seq  << ","                                                          //打印帧ID
             << feature_num <<","                                                           //记录该帧的特征点总数
             << tracked_num <<","<< endl;                                                   //记录该帧与特征点管理器共有的特征点的点数
    fout.close();
}


