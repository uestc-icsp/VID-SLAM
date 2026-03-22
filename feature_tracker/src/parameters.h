#pragma once
#include <ros/ros.h>
#include <opencv2/highgui/highgui.hpp>
#include <fstream>

extern int ROW;                         //图像高度
extern int COL;                         //图像宽度
extern double FOCAL_LENGTH_X;           //相机X轴内参（针孔归一相机坐标与像素坐标的映射系数） 
extern double FOCAL_LENGTH_Y;           //相机Y轴内参（针孔归一相机坐标与像素坐标的映射系数）        
const int NUM_OF_CAM = 1;               //相机的个数

extern std::string IMAGE_TOPIC;                         //相机图像的话题（相机图像数据）
extern std::string IMU_TOPIC;                           //IMU的话题（IMU数据）
extern std::string OPTICAL_TRACK_SUCCESS_NUM_PATH;      //光流追踪成功的特征点个数输出文件
extern std::string FISHEYE_MASK;                        //鱼眼相机mask图的位置
extern std::vector<std::string> CAM_NAMES;              //相机参数配置的文件名
extern int MAX_CNT;                     //特征点个数上限
extern int MIN_DIST;                    //特征点之间的最小间隔（保持图像特征点的均匀性）
extern int WINDOW_SIZE;                 //与显示特征点颜色深浅有关的参数
extern int FREQ;                        //控制图像光流跟踪的频率
extern double F_THRESHOLD;              //RANSAC算法的门限
extern int SHOW_TRACK;                  //是否在可视化界面显示跟踪点的标志位（1显示，0不显示）
extern int STEREO_TRACK;                //双目跟踪则为1（本算法为单目，置为0）
extern int EQUALIZE;                    //是否进行直方图均衡的标志位（1进行，0不进行）
extern int FISHEYE;                     //是否为鱼眼相机的标志位（1是，0不是）
extern bool PUB_THIS_FRAME;             //是否发布本帧的标志位（1发布，0不发布）

void readParameters(ros::NodeHandle &n);                //读取参数配置文件的函数
