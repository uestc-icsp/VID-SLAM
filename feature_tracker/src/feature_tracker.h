#pragma once
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/PointCloud.h>
#include <cstdio>
#include <iostream>
#include <queue>
#include <execinfo.h>
#include <csignal>
#include <opencv2/opencv.hpp>
#include <eigen3/Eigen/Dense>
#include "camodocal/camera_models/CameraFactory.h"
#include "camodocal/camera_models/CataCamera.h"
#include "camodocal/camera_models/PinholeCamera.h"
#include "parameters.h"
#include "tic_toc.h"

using namespace std;
using namespace camodocal;
using namespace Eigen;

bool inBorder(const cv::Point2f &pt);                               //判断对应像素点坐标是否在图像边界内的函数

void reduceVector(vector<cv::Point2f> &v, vector<uchar> status);    //去除追踪失败的特征点坐标的函数（去除特征点像素坐标）
void reduceVector(vector<int> &v, vector<uchar> status);            //去除追踪失败的特征点ID的函数（去除特征点ID）

class FeatureTracker    //特征点追踪器类
{
  public:
    FeatureTracker();                                             //特征追踪器的空构造函数

    void readImage(const cv::Mat &_img, double _cur_time);        //读取图像并进行光流追踪的函数

    void setMask();                                               //图像掩膜剔除函数（基于被追踪次数较多的特征点进行掩膜设置，并对冗余特征点进行剔除）

    void addPoints();                                             //向特征点信息容器中添加光流追踪新帧中新提取的特征点的函数

    bool updateID(unsigned int i);                                //为新特征点分配ID的函数

    void readIntrinsicParameter(const string &calib_file);        //从YAML文件中读取相机内参的函数

    void showUndistortion(const string &name);                    //显示去畸变后的图像函数

    void rejectWithF();                                           //利用RANSAC算法和基础矩阵剔除特征点错误匹配的函数

    void undistortedPoints();                                     //计算下一次光流追踪时旧帧包含特征点对应的归一相机坐标信息的函数

    void RecordTrackNum(const sensor_msgs::ImageConstPtr &img_msg,int tracked_num);    //记录光流成功追踪的特征点个数的函数（仅用于算法运行调试）

    cv::Mat mask;                                           //图像掩膜，用于保证特征点间距满足最低要求
    cv::Mat fisheye_mask;                                   //若使用鱼眼相机，其对应的掩膜以去除边缘噪点
    cv::Mat prev_img, cur_img, forw_img;                    //最近一次光流追踪时新帧图像；光流追踪旧帧；光流追踪新帧
    vector<cv::Point2f> n_pts;                              //新提取的特征点的像素坐标容器
    vector<cv::Point2f> prev_pts, cur_pts, forw_pts;        //最近一次光流追踪时新帧中包含的特征点像素坐标容器；光流追踪旧帧的特征点像素坐标；光流追踪新帧的特征点像素坐标
    vector<cv::Point2f> prev_un_pts, cur_un_pts;            //最近一次光流追踪时新帧中包含的特征点相机归一坐标容器；下一次光流追踪时旧帧包含特征点的归一相机坐标信息容器
    vector<cv::Point2f> pts_velocity;                       //特征点像素速度容器
    vector<int> ids;                                        //当前追踪器所含特征点ID集合
    vector<int> track_cnt;                                  //当前追踪器所含特征点对应的被连续追踪次数的容器
    map<int, cv::Point2f> cur_un_pts_map;                   //下一次光流追踪时旧帧包含特征点的归一相机坐标索引信息容器<特征点ID，特征点归一相机坐标>
    map<int, cv::Point2f> prev_un_pts_map;                  //上一次光流追踪时新帧包含特征点的归一相机坐标索引信息容器
    camodocal::CameraPtr m_camera;                          //相机模型
    double cur_time;                                        //追踪器处理的当前帧对应时间戳
    double prev_time;                                       //追踪器处理的上一帧的时间戳
    int optical_track_success_num;                          //本次光流追踪成功的特征点个数

    static int n_id;                                        //特征点ID序号（新特征点分配此序号）
};
