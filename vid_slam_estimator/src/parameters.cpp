#include "parameters.h"

#define INIT_DEPTH_DEFAULT 5.0                          //视觉特征点深度初始值默认值
#define BIAS_ACC_THRESHOLD_DEFAULT 0.1                  //IMU加速度零偏阈值默认值
#define BIAS_GYR_THRESHOLD_DEFAULT 0.1                  //IMU角速度零偏阈值默认值

double INIT_DEPTH;                                      //视觉特征点深度初始值
double MIN_PARALLAX;                                    //关键帧选择时平均视差的阈值（像素）
double ACC_N, ACC_W;                                    //IMU的加速度测量噪声和零偏游走噪声的标准差
double GYR_N, GYR_W;                                    //IMU的角速度测量噪声和零偏游走噪声的标准差
double DVL_N_X,DVL_N_Y,DVL_N_Z;                         //DVL测量噪声标准差（顺序：X轴，Y轴，Z轴）

std::vector<Eigen::Matrix3d> RIC;                       //相机坐标系到IMU坐标系的旋转矩阵外参
std::vector<Eigen::Vector3d> TIC;                       //相机坐标系到IMU坐标系的位移外参
std::vector<Eigen::Matrix3d> RID;                       //DVL坐标系到IMU坐标系的旋转矩阵外参
std::vector<Eigen::Vector3d> TID;                       //DVL坐标系到IMU坐标系的位移外参
Eigen::Matrix3d S;                                      //DVL在IMU坐标中的位置上变换得到的S矩阵外参
Eigen::Vector3d G{0.0, 0.0, 9.8};                       //重力加速度向量[0,0,g]

double BIAS_ACC_THRESHOLD;                              //IMU加速度零偏阈值
double BIAS_GYR_THRESHOLD;                              //IMU角速度零偏阈值
double SOLVER_TIME;                                     //因子图优化最大解算时间
int NUM_ITERATIONS;                                     //因子图优化最大迭代次数
int DVL_ABNORMAL_DETECTION_FLAG;                        //是否进行DVL异常检测的标志位
double DVL_AB_DE_THRESHOLD_X;                           //DVL异常检测的X轴上的容忍门限参数
double DVL_AB_DE_THRESHOLD_Y;                           //DVL异常检测的Y轴上的容忍门限参数
double DVL_AB_DE_THRESHOLD_Z;                           //DVL异常检测的Z轴上的容忍门限参数
double DVL_SYN_MARKING_TIME_THRESHOLD;                  //DVL同步标记的时间门限
double MIN_PRE_INTEGRATION_TIME;                        //IMU预积分的最低时间长度
int ESTIMATE_EXTRINSIC;                                 //IMU和相机的外参Rt:0准确；1不准确；2没有外参                               
int ESTIMATE_TD;                                        //在线校准IMU和相机时间差：1在线校准；0不在线校准
int ROLLING_SHUTTER;                                    //相机类型：1卷帘快门相机；2全局快门相机
std::string EX_CALIB_RESULT_PATH;                       //相机与IMU外参的输出路径（若无外参，过程需要估计外参）
std::string VID_SLAM_RESULT_PATH;                       //记录VID_SLAM最新帧位姿的文件路径
std::string VID_SLAM_RESULT_FINAL_PATH;                 //记录VID_SLAM最老帧位姿的文件路径
std::string VID_SLAM_TRACK_FEATRUE_NUM_PATH;            //记录VID_SLAM每帧图像追踪到的特征点的个数的文件路径
std::string RECORD_LANDMARK;                            //记录视觉路标点世界坐标的文件路径
int record_landmark_flag;                               //是否记录视觉路标点的标志位
std::string IMU_TOPIC;                                  //IMU测量数据的话题
std::string DVL_TOPIC;                                  //DVL测量数据的话题
double ROW, COL;                                        //图片的高和宽
double FOCAL_LENGTH_X,FOCAL_LENGTH_Y,AVERAGE_FOCAL_LENGTH;      //相机内参
double TD, TR;                                          //相机时间参数

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)       //在ROS节点读取参数的模板函数
{
    T ans;
    if (n.getParam(name, ans))                          //若成功读取，打印读取参数信息
    {
        ROS_INFO_STREAM("Loaded " << name << ": " << ans);
    }
    else                                                //读取失败，打印错误信息
    {
        ROS_ERROR_STREAM("Failed to load " << name);
        n.shutdown();
    }
    return ans;
}

void readParameters(ros::NodeHandle &n)                                             //读取节点参数的函数
{
    std::string config_file;                                                        //配置文件路径
    config_file = readParam<std::string>(n, "config_file");                         //读取配置文件路径
    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);                 //打开配置文件
    if(!fsSettings.isOpened())                                                      //若没打开配置文件则输出错误信息
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["imu_topic"] >> IMU_TOPIC;                                           //读取IMU数据话题名称
    fsSettings["dvl_topic"] >> DVL_TOPIC;                                           //读取DVL数据话题名称
    FOCAL_LENGTH_X = fsSettings["focal_length_x"];                                  //读取相机内参
    FOCAL_LENGTH_Y = fsSettings["focal_length_y"];
    AVERAGE_FOCAL_LENGTH = (FOCAL_LENGTH_X+FOCAL_LENGTH_Y)*0.5;                     //计算相机平均内参

    SOLVER_TIME = fsSettings["max_solver_time"];                                    //读取最大求解时间
    NUM_ITERATIONS = fsSettings["max_num_iterations"];                              //读取最大迭代次数
    DVL_ABNORMAL_DETECTION_FLAG = fsSettings["dvl_abnormal_detection_flag"];        //读取是否进行DVL异常检测的标志位
    DVL_AB_DE_THRESHOLD_X = fsSettings["dvl_abnormal_detection_threshold_x"];       //读取DVL异常检测的X轴容忍门限参数
    DVL_AB_DE_THRESHOLD_Y = fsSettings["dvl_abnormal_detection_threshold_y"];       //读取DVL异常检测的Y轴容忍门限参数
    DVL_AB_DE_THRESHOLD_Z = fsSettings["dvl_abnormal_detection_threshold_z"];       //读取DVL异常检测的Z轴容忍门限参数
    DVL_SYN_MARKING_TIME_THRESHOLD = fsSettings["dvl_syn_marking_time_threshold"];  //读取DVL同步标记的时间门限
    MIN_PRE_INTEGRATION_TIME = fsSettings["min_pre_integration_time"];              //读取IMU预积分的最低时间长度

    MIN_PARALLAX = fsSettings["keyframe_parallax"];                                 //读取配置文件中关键帧距离门限像素
    MIN_PARALLAX = MIN_PARALLAX / AVERAGE_FOCAL_LENGTH;                             //计算关键帧距离门限
    record_landmark_flag = fsSettings["record_landmark"];                           //读取是否记录路标点的标志位

    int MAX_FEA_NUM = fsSettings["max_cnt"];                                        //读取每帧图像特征点个数上限

    std::string OUTPUT_PATH;
    fsSettings["output_path"] >> OUTPUT_PATH;                                       //读取结果文件的输出路径
    VID_SLAM_RESULT_PATH = OUTPUT_PATH + "/vid_result_no_loop.csv";                 //创建VID_SLAM最新帧位姿的文件路径
    VID_SLAM_RESULT_FINAL_PATH = OUTPUT_PATH + "/vid_window_optimized_final.csv";   //创建VID_SLAM最老帧位姿的文件路径
    VID_SLAM_TRACK_FEATRUE_NUM_PATH = OUTPUT_PATH + "/vid_track_feature_num.csv";   //创建VID_SLAM每帧图像追踪到的特征点的个数的文件路径
    RECORD_LANDMARK = OUTPUT_PATH + "/landmark.csv";                                //创建记录视觉路标点世界坐标的文件路径
    std::cout << "result path " << VID_SLAM_RESULT_PATH << std::endl;               //打印输出文件的路径提示信息

    // create folder if not exists
    FileSystemHelper::createDirectoryIfNotExists(OUTPUT_PATH.c_str());              //创建输出文件夹

    std::ofstream fout(VID_SLAM_RESULT_PATH, std::ios::trunc);                      //创建VID_SLAM最新帧位姿的文件输出对象并暂时关闭该对象
    fout.close();

    std::ofstream foutF(VID_SLAM_RESULT_FINAL_PATH, std::ios::trunc);               //创建VID_SLAM最老帧位姿的文件输出对象并暂时关闭该对象
    foutF.close();

    std::ofstream foutT(VID_SLAM_TRACK_FEATRUE_NUM_PATH, std::ios::trunc);          //创建VID_SLAM每帧图像追踪到的特征点的个数的文件输出对象并暂时关闭该对象
    foutT.close();

    std::ofstream foutL(RECORD_LANDMARK, std::ios::trunc);                          //创建视觉路标点世界坐标的文件输出对象并暂时关闭该对象
    foutL.close();

    ACC_N = fsSettings["acc_n"];                                                    //读取IMU噪声相关参数
    ACC_W = fsSettings["acc_w"];
    GYR_N = fsSettings["gyr_n"];
    GYR_W = fsSettings["gyr_w"];
    DVL_N_X = fsSettings["dvl_n_x"];                                                //读取DVL测量噪声
    DVL_N_Y = fsSettings["dvl_n_y"];
    DVL_N_Z = fsSettings["dvl_n_z"];

    G.z() = fsSettings["g_norm"];                                                   //读取重力加速度大小
    ROW = fsSettings["image_height"];                                               //读取图像高和宽
    COL = fsSettings["image_width"];
    ROS_INFO("ROW: %f COL: %f ", ROW, COL);                                         //打印图像大小信息

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];                          //读取相机与IMU之间的外参
    if (ESTIMATE_EXTRINSIC == 2)                                                    //若没有明确外参
    {
        ROS_WARN("have no prior about extrinsic param, calibrate extrinsic param"); //打印输出警告信息并设置IMU与相机为同一坐标系
        RIC.push_back(Eigen::Matrix3d::Identity());
        TIC.push_back(Eigen::Vector3d::Zero());
        EX_CALIB_RESULT_PATH = OUTPUT_PATH + "/extrinsic_parameter.csv";            //设置估计得到的IMU与相机之间的外参输出路径
    }
    else 
    {
        if ( ESTIMATE_EXTRINSIC == 1)                                               //若有不准确的外参
        {
            ROS_WARN(" Optimize extrinsic param around initial guess!");            //打印输出警告并设置外参输出路径
            EX_CALIB_RESULT_PATH = OUTPUT_PATH + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)                                                //若有准确的外参，打印相关信息
            ROS_WARN(" fix extrinsic param ");

        cv::Mat cv_R, cv_T;
        fsSettings["extrinsicRotation"] >> cv_R;                                    //读取相机及IMU外参数据
        fsSettings["extrinsicTranslation"] >> cv_T;
        Eigen::Matrix3d eigen_R;                                                    //转换数据格式
        Eigen::Vector3d eigen_T;
        cv::cv2eigen(cv_R, eigen_R);
        cv::cv2eigen(cv_T, eigen_T);
        Eigen::Quaterniond Q(eigen_R);                                              //得到旋转对应的四元数
        eigen_R = Q.normalized();                                                   //四元数归一化
        RIC.push_back(eigen_R);                                                     //将读取的旋转矩阵进行记录并打印输出
        TIC.push_back(eigen_T);
        ROS_INFO_STREAM("Extrinsic_R : " << std::endl << RIC[0]);
        ROS_INFO_STREAM("Extrinsic_T : " << std::endl << TIC[0].transpose());
        
    } 
    cv::Mat Ri_d, Ti_d;
    fsSettings["extrinsicDVLRotation"] >> Ri_d;                                     //读取DVL及IMU外参数据
    fsSettings["extrinsicDVLTranslation"] >> Ti_d;
    Eigen::Matrix3d eigen_Ri_d;                                                     //转换数据格式
    Eigen::Vector3d eigen_Ti_d;
    cv::cv2eigen(Ri_d, eigen_Ri_d);
    cv::cv2eigen(Ti_d, eigen_Ti_d);
    Eigen::Quaterniond Q(eigen_Ri_d);                                               //得到旋转对应的四元数
    eigen_Ri_d = Q.normalized();                                                    //四元数归一化
    RID.push_back(eigen_Ri_d);                                                      //将读取的旋转矩阵进行记录并打印输出
    TID.push_back(eigen_Ti_d);

    S << 0,TID[0].z(),-TID[0].y(),                                                  //设置DVL与IMU之间的S矩阵
        -TID[0].z(),0,TID[0].x(),
        TID[0].y(),-TID[0].x(),0;

    //ROS_INFO_STREAM("Extrinsic_Ri_d : " << std::endl << RID[0]);
    //ROS_INFO_STREAM("Extrinsic_S : " << std::endl << S);
    //ROS_INFO_STREAM("Extrinsic_Ti_d : " << std::endl << TID[0].transpose());  

    INIT_DEPTH = INIT_DEPTH_DEFAULT;                                                //设置视觉特征点深度初始值
    BIAS_ACC_THRESHOLD = BIAS_ACC_THRESHOLD_DEFAULT;                                //设置IMU零偏门限
    BIAS_GYR_THRESHOLD = BIAS_GYR_THRESHOLD_DEFAULT;

    TD = fsSettings["td"];                                                          //读取相机与IMU之间的时间偏差并决定是否要在线校准
    ESTIMATE_TD = fsSettings["estimate_td"];
    if (ESTIMATE_TD)                                                                //打印是否在线校准提示信息
        ROS_INFO_STREAM("Unsynchronized sensors, online estimate time offset, initial td: " << TD);
    else
        ROS_INFO_STREAM("Synchronized sensors, fix time offset: " << TD);

    ROLLING_SHUTTER = fsSettings["rolling_shutter"];                                //读取相机快门类型
    if (ROLLING_SHUTTER)                                                            //若为卷帘快门则读取参数并打印输出相关信息
    {
        TR = fsSettings["rolling_shutter_tr"];
        ROS_INFO_STREAM("rolling shutter camera, read out time per line: " << TR);
    }
    else
    {
        TR = 0;                                                                     //全局快门则相机快门时间设置为0
    }
    
    fsSettings.release();                                                           //关闭配置文件
}
