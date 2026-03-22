#pragma once

#include "parameters.h"
#include "feature_manager.h"
#include "dvl_manager.h"
#include "utility/utility.h"
#include "utility/tic_toc.h"
#include "initial/solve_5pts.h"
#include "initial/initial_sfm.h"
#include "initial/initial_alignment.h"
#include "initial/initial_ex_rotation.h"
#include <std_msgs/Header.h>
#include <std_msgs/Float32.h>

#include <ceres/ceres.h>
#include "factor/imu_factor.h"
#include "factor/pose_local_parameterization.h"
#include "factor/projection_factor.h"
#include "factor/projection_td_factor.h"
#include "factor/marginalization_factor.h"
#include "factor/dvl_factor.h"

#include <unordered_map>
#include <queue>
#include <opencv2/core/eigen.hpp>

#define DVL_MAX_NUM 100                                                                     //滑动窗口中dvl因子的最大个数

class Estimator
{
  public:
    Estimator();                                                                            //估计器的构造函数
    void setParameter();                                                                    //设置估计器相关参数的函数

    //处理IMU测量数据的函数（进行图像帧与图像帧之间的IMU预积分）
    void processIMU(double t, const Vector3d &linear_acceleration, const Vector3d &angular_velocity);

    void processEmptyDvl();                                                                 //估计器在没有DVL测量数据时的处理函数

    //估计器处理DVL帧的函数
    void processDVL(const Vector3d lin_acc, const Vector3d lin_gyr, const bool is_syn_to_image, const vector<double> &dvl_dt_buf, const vector<Vector3d> &dvl_acc_buf, 
                          const vector<Vector3d> &dvl_gyr_buf, const  Vector3d dvl_measurement, const Vector3d dvl_angular_velocity, std_msgs::Header header);
    
    //估计器构建图像帧对应预积分的函数                      
    void processImgVidPreIntegration(const Vector3d acc_begin, const Vector3d gyr_begin, const bool has_syn_dvl, const int dvl_num, 
                                                const vector<double> &dt_buf, const vector<Vector3d> &acc_buf, const vector<Vector3d> &gyr_buf);

    //估计器处理图像帧的函数
    void processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const int feature_Num, const int dvl_number,const std_msgs::Header &header);  

    //将传入的帧（时间戳、位姿图帧ID、含有的特征点世界坐标、世界坐标位姿）设置为估计器回环帧的函数                
    void setReloFrame(double _frame_stamp, int _frame_index, vector<Vector3d> &_match_points, Vector3d _relo_t, Matrix3d _relo_r);      

    void clearState();                                                                      //初始化估计器的函数
    bool initialStructure();                                                                //初始化估计窗口内图像帧的位姿和路标点坐标的函数 
    bool visualInitialAlign();                                                              //视觉与IMU预积分对齐函数
    bool relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l);                  //计算相对位姿变换的函数（计算得到的位姿是第2帧（右）相对第1帧（左）的位姿）
    void solveOdometry();                                                                   //里程计求解函数 
    void vector2double();                                                                   //将帧的位姿信息向量转为数组进行非线性优化的函数
    void double2vector();                                                                   //将优化后的帧的位姿数组信息转为估计器相关属性的函数
    bool failureDetection();                                                                //追踪失败检测函数
    void optimization();                                                                    //后端因子图优化函数
    void slideWindow();                                                                     //窗口滑动函数                                                                //估计器进行里程计求解的函数
    void slideWindowNew();                                                                  //删除次新帧特征点滑窗操作函数
    void slideWindowOld();                                                                  //特征点管理器滑出最老帧对应特征点的函数
    
    //记录每帧追踪到的特征点的数目信息的函数
    void recordTrackFeatureNum(const int feature_num,const int tracked_num,const std_msgs::Header &header); 

    enum SolverFlag                                                                         //估计器的状态种类
    {
        INITIAL,
        NON_LINEAR
    };

    enum MarginalizationFlag                                                                //边缘化选择项
    {
        MARGIN_OLD = 0,
        MARGIN_SECOND_NEW = 1
    };

    SolverFlag solver_flag;                                                                 //估计器的状态
    MarginalizationFlag  marginalization_flag;                                              //滑出最老图像帧或次新图像帧的决定结果
    Vector3d g;                                                                             //世界坐标系中的重力加速度向量

    Matrix3d ric[NUM_OF_CAM];                                                               //相机与IMU之间的旋转矩阵外参
    Vector3d tic[NUM_OF_CAM];                                                               //相机与IMU之间的位移外参
    Matrix3d rid;                                                                           //IMU与DVL之间的旋转外参
    Matrix3d Sid;                                                                           //IMU与DVL之间的位移上变换外参
    Vector3d tid;                                                                           //IMU与DVL之间的位移外参

    Vector3d Ps[(WINDOW_SIZE + 1)];                                                         //窗口中图像帧IMU的世界坐标位移量（初始化的部分阶段为相机帧相对世界坐标的位移）（初始化后变为相对第一帧重力对齐坐标中的位移向量）
    Vector3d Vs[(WINDOW_SIZE + 1)];                                                         //窗口中图像帧IMU的世界坐标速度（初始化后变为相对第一帧重力对齐坐标中的速度）
    Matrix3d Rs[(WINDOW_SIZE + 1)];                                                         //窗口中图像帧IMU的世界坐标旋转矩阵（初始化后变为相对第一帧重力对齐坐标中的旋转矩阵）
    Vector3d Bas[(WINDOW_SIZE + 1)];                                                        //窗口中图像帧的加速度偏移量
    Vector3d Bgs[(WINDOW_SIZE + 1)];                                                        //窗口中图像帧的角速度偏移量
    bool image_last_is_dvl[(WINDOW_SIZE + 1)];                                              //滑动窗口中图像帧前一帧是否是DVL帧的标志位（true是，false不是）
    bool image_has_syn_dvl[(WINDOW_SIZE + 1)];                                              //滑动窗口中图像帧是否有同步的DVL帧的标志位（true有，false没有）
    int image_last_dvl_index[(WINDOW_SIZE + 1)];                                            //滑动窗口中图像帧前一个DVL帧的在滑窗中的位置索引

    std_msgs::Header Headers[(WINDOW_SIZE + 1)];                                            //滑动窗口中包含的图像帧的标准头信息
    IntegrationBase *pre_integrations[(WINDOW_SIZE + 1)];                                   //滑动窗口中图像帧与图像帧之间的预积分对象的地址向量
    IntegrationBase *pre_integrations_vid[(WINDOW_SIZE + 1)];                               //滑动窗口中图像帧对应的预积分对象的地址向量

    vector<double> dt_buf[(WINDOW_SIZE + 1)];                                               //滑动窗口中图像帧与图像帧之间的预积分对象的IMU测量时间间隔缓存
    vector<Vector3d> linear_acceleration_buf[(WINDOW_SIZE + 1)];                            //滑动窗口中图像帧与图像帧之间的预积分对象的IMU测量加速度缓存
    vector<Vector3d> angular_velocity_buf[(WINDOW_SIZE + 1)];                               //滑动窗口中图像帧与图像帧之间的预积分对象的IMU测量角速度缓存

    vector<double> dt_buf_vid[(WINDOW_SIZE + 1)];                                           //滑动窗口中图像帧对应预积分的IMU测量数据时间间隔缓存
    vector<Vector3d> linear_acceleration_buf_vid[(WINDOW_SIZE + 1)];                        //滑动窗口中图像帧对应预积分的IMU测量数据加速度缓存
    vector<Vector3d> angular_velocity_buf_vid[(WINDOW_SIZE + 1)];                           //滑动窗口中图像帧对应预积分的IMU测量数据角速度缓存

    Vector3d dvl_P;                                                                         //估计器中最近一次处理的DVL帧通过IMU测量得到的位置估计
    Vector3d dvl_V;                                                                         //估计器中最近一次处理的DVL帧通过IMU测量得到的速度估计
    Matrix3d dvl_R;                                                                         //估计器中最近一次处理的DVL帧通过IMU测量得到的旋转矩阵估计

    int trackedNum[(WINDOW_SIZE + 1)];                                                      //滑动窗口中图像帧与其他图像帧共视路标点个数
    int latest_image_has_dvl_num;                                                           //最新图像帧与次新图像帧之间的包含的DVL帧个数

    double td;                                                                              //相机与IMU之间的时间偏移
    double t_opmi;                                                                          //优化求解耗时

    vector<dvl_frame> dvl_database;                                                         //估计器中存储DVL帧相关属性的数据库
   
    Matrix3d back_R0, last_R, last_R0;                                                      //最近一次滑出的最老图像帧的旋转矩阵;最近一次优化滑窗后最新图像帧的旋转矩阵；最近一次优化滑窗后最老图像帧的旋转矩阵
    Vector3d back_P0, last_P, last_P0;                                                      //最近一次滑出的最老图像帧的位移;最近一次优化滑窗后最新图像帧的位移；最近一次优化滑窗后最老图像帧的位移
    Vector3d acc_0, gyr_0;                                                                  //最近一次处理IMU测量数据时对应的加速度和角速度
    Vector3d acc_for_dvl;                                                                   //最新一次imu测量的本体加速度（已剔除重力加速度，用于DVL数据的异常检测）

    int frame_count;                                                                        //滑动窗口中包含的图像帧数量
    int sum_of_back, sum_of_front;                                                          //滑出窗口最老帧的累积数量、窗口前端剔除次新帧的数量

    FeatureManager f_manager;                                                               //估计器的图像特征管理器
    MotionEstimator m_estimator;                                                            //运动估计器（用于估计两帧之间的相对位姿）
    InitialEXRotation initial_ex_rotation;

    bool first_imu;                                                                         //是否已经接收过IMU测量数据的标志位（true接收过，false未接收）
    bool failure_occur;                                                                     //里程计跟踪失败的标志位

    vector<Vector3d> key_poses;                                                             //最新一次优化滑窗完成后窗口中图像帧世界坐标位置向量
    double initial_timestamp;                                                               //估计器最近一次初始化的时间

    double para_Pose[WINDOW_SIZE + 1][SIZE_POSE];                                           //窗口中图像帧对应IMU的世界坐标位姿信息数组
    double para_SpeedBias[WINDOW_SIZE + 1][SIZE_SPEEDBIAS];                                 //窗口中图像帧对应IMU的速度、零偏信息数组
    double para_Pose_dvl[DVL_MAX_NUM][SIZE_POSE];                                           //窗口中DVL帧对应IMU的世界坐标位姿信息数组
    double para_SpeedBias_dvl[DVL_MAX_NUM][SIZE_SPEEDBIAS];                                 //窗口中DVL帧对应IMU的速度、零偏信息数组
    double para_Feature[NUM_OF_F][SIZE_FEATURE];                                            //特征管理器中特征点逆深度信息数组
    double para_Ex_Pose[NUM_OF_CAM][SIZE_POSE];                                             //相机IMU外参信息数组
    double para_Retrive_Pose[SIZE_POSE];
    double para_Td[1][1];                                                                   //在线较准相机和IMU时间偏移的时间偏移量数组
    double para_Tr[1][1];

    int loop_window_index;

    MarginalizationInfo *last_marginalization_info;                                         //先验信息
    vector<double *> last_marginalization_parameter_blocks;                                 //非线性优化阶段边缘化残差变量参数的地址向量

    map<double, ImageFrame> all_image_frame;                                                //图像帧数据库
    IntegrationBase *tmp_pre_integration;                                                   //暂时的预积分对象的地址

    //relocalization variable
    bool relocalization_info;                                                               //是否有可用回环信息的标志位
    double relo_frame_stamp;                                                                //检测到回环帧的新帧的时间戳
    double relo_frame_index;                                                                //有回环帧的窗口帧位姿图ID
    int relo_frame_local_index;                                                             //窗口中有回环帧的帧在窗口中的索引（序号）
    vector<Vector3d> match_points;                                                          //回环帧中包含的特征点的归一相机XY值、特征点ID
    double relo_Pose[SIZE_POSE];                                                            //检测到回环帧的新帧的的位姿（对窗口中对应帧的位姿信息复制一次）
    Matrix3d drift_correct_r;                                                               //回环帧的相对优化后的对应窗口帧偏航角之差对应的旋转矩阵
    Vector3d drift_correct_t;                                                               //回环帧的相对对应窗口帧优化后偏航角漂移矫正后位置之差 
    Vector3d prev_relo_t;                                                                   //回环帧的世界坐标位置信息
    Matrix3d prev_relo_r;                                                                   //回环帧的世界坐标旋转信息
    Vector3d relo_relative_t;                                                               //优化后该窗口图像帧在回环帧坐标系中的坐标（有回环的同一窗口帧的位姿复制为两个部分进行优化）
    Quaterniond relo_relative_q;                                                            //优化后该窗口图像帧在回环帧坐标系中的旋转（有回环的同一窗口帧的位姿复制为两个部分进行优化）
    double relo_relative_yaw;                                                               //优化后该窗口图像帧相对回环帧的偏航角
};
