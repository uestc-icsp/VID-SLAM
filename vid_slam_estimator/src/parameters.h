#pragma once

#include <ros/ros.h>
#include <vector>
#include <eigen3/Eigen/Dense>
#include "utility/utility.h"
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include <fstream>

#define WINDOW_SIZE_DEFAULT 10                              //滑动窗口默认长度
#define NUM_OF_FEA_MAX 1500                                 //滑动窗口内视觉路标点数量上限默认值

const int WINDOW_SIZE = WINDOW_SIZE_DEFAULT;                //滑动窗口长度
const int NUM_OF_CAM = 1;                                   //相机个数
const int NUM_OF_F = NUM_OF_FEA_MAX;                        //路标点总数量上限

extern double INIT_DEPTH;                                   //视觉特征点深度初始值
extern double MIN_PARALLAX;                                 //关键帧选择时平均视差的阈值（像素）
extern int ESTIMATE_EXTRINSIC;                              //IMU和相机的外参Rt:0准确；1不准确；2没有外参

extern double ACC_N, ACC_W;                                 //IMU的加速度测量噪声和零偏游走噪声的标准差
extern double GYR_N, GYR_W;                                 //IMU的角速度测量噪声和零偏游走噪声的标准差
extern double DVL_N_X,DVL_N_Y,DVL_N_Z;                      //DVL测量噪声标准差（顺序：X轴，Y轴，Z轴）

extern std::vector<Eigen::Matrix3d> RIC;                    //相机坐标系到IMU坐标系的旋转矩阵外参
extern std::vector<Eigen::Vector3d> TIC;                    //相机坐标系到IMU坐标系的位移外参
extern std::vector<Eigen::Matrix3d> RID;                    //DVL坐标系到IMU坐标系的旋转矩阵外参
extern std::vector<Eigen::Vector3d> TID;                    //DVL坐标系到IMU坐标系的位移外参
extern Eigen::Matrix3d S;                                   //DVL在IMU坐标中的位置上变换得到的S矩阵外参
extern Eigen::Vector3d G;                                   //重力加速度向量[0,0,g]

extern double BIAS_ACC_THRESHOLD;                           //IMU加速度零偏阈值（大于此门限则认为该IMU数据无效）
extern double BIAS_GYR_THRESHOLD;                           //IMU角速度零偏阈值                
extern double SOLVER_TIME;                                  //因子图优化最大解算时间（保证实时性）
extern int NUM_ITERATIONS;                                  //因子图优化最大迭代次数（保证实时性）
extern int DVL_ABNORMAL_DETECTION_FLAG;                     //是否进行DVL异常检测的标志位
extern double DVL_AB_DE_THRESHOLD_X;                        //DVL异常检测的X轴上的容忍门限参数
extern double DVL_AB_DE_THRESHOLD_Y;                        //DVL异常检测的Y轴上的容忍门限参数
extern double DVL_AB_DE_THRESHOLD_Z;                        //DVL异常检测的Z轴上的容忍门限参数
extern double DVL_SYN_MARKING_TIME_THRESHOLD;               //DVL同步标记的时间门限
extern double MIN_PRE_INTEGRATION_TIME;                     //IMU预积分的最低时间长度
extern std::string EX_CALIB_RESULT_PATH;                    //相机与IMU外参的输出路径（若无外参，过程需要估计外参）
extern std::string VID_SLAM_RESULT_PATH;                    //记录VID_SLAM最新帧位姿的文件路径
extern std::string VID_SLAM_RESULT_FINAL_PATH;              //记录VID_SLAM最老帧位姿的文件路径
extern std::string VID_SLAM_TRACK_FEATRUE_NUM_PATH;         //记录VID_SLAM每帧图像追踪到的特征点的个数的文件路径
extern std::string RECORD_LANDMARK;                         //记录视觉路标点世界坐标的文件路径
extern int record_landmark_flag;                            //是否记录视觉路标点的标志位（1记录，0不记录）
extern std::string IMU_TOPIC;                               //IMU测量数据的话题
extern std::string DVL_TOPIC;                               //DVL测量数据的话题
extern double TD;                                           //IMU和相机之间的时间差（即物理同时测量的数据在返回数据时之间的时间偏移）
extern double TR;                                           //卷帘快门每帧时间
extern int ESTIMATE_TD;                                     //在线校准IMU和相机时间差：1在线校准；0不在线校准
extern int ROLLING_SHUTTER;                                 //相机类型：1卷帘快门相机；2全局快门相机
extern double ROW, COL;                                     //图片的高和宽
extern double FOCAL_LENGTH_X;                               //相机内参
extern double FOCAL_LENGTH_Y;
extern double AVERAGE_FOCAL_LENGTH;                         //相机平均内参（用以计算像素位移门限）

void readParameters(ros::NodeHandle &n);                    //读取节点参数的函数

enum SIZE_PARAMETERIZATION
{
    SIZE_POSE = 7,                                          //进行位姿优化时四元数+位移的维度=7
    SIZE_SPEEDBIAS = 9,                                     //进行速度零偏优化时速度加零偏的维度=9
    SIZE_FEATURE = 1                                        //进行特征点逆深度优化时逆深度的维度=1
};

enum StateOrder
{
    O_P = 0,
    O_R = 3,
    O_V = 6,
    O_BA = 9,
    O_BG = 12
};

enum NoiseOrder
{
    O_AN = 0,
    O_GN = 3,
    O_AW = 6,
    O_GW = 9
};
