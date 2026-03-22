#pragma once

#include <ros/ros.h>
#include <std_msgs/Header.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PointStamped.h>
#include <visualization_msgs/Marker.h>
#include <tf/transform_broadcaster.h>
#include "CameraPoseVisualization.h"
#include <eigen3/Eigen/Dense>
#include "../estimator.h"
#include "../parameters.h"
#include <fstream>

extern ros::Publisher pub_odometry;                                                         
extern ros::Publisher pub_path, pub_pose;                                                   
extern ros::Publisher pub_cloud, pub_map;                                                   
extern ros::Publisher pub_key_poses;                                                        
extern ros::Publisher pub_ref_pose, pub_cur_pose;                                           
extern ros::Publisher pub_key;
extern nav_msgs::Path path;
extern ros::Publisher pub_pose_graph;
extern int IMAGE_ROW, IMAGE_COL;

void registerPub(ros::NodeHandle &n);                                                       //设置节点发布器的函数

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q, const Eigen::Vector3d &V, const std_msgs::Header &header);        //发布最新（预测）位姿的函数（只能在非线性优化阶段，通过IMU的测量值进行位姿的预测）

void printStatistics(const Estimator &estimator, double t);                                 //终端打印估计器求解的最新帧的位置、速度信息、最新帧估计器优化的耗时、最新帧与次新帧之间的位移长度、估计器优化总耗时、路径总长度、（时延和外参）的函数

void pubOdometry(const Estimator &estimator, const std_msgs::Header &header);               //发布并文本记录里程计中最新帧的位姿信息，发布路径位姿、重定位路径位姿信息的函数

void pubKeyPoses(const Estimator &estimator, const std_msgs::Header &header);               //发布每次优化滑窗完成后窗口中图像关键帧世界坐标位置的函数

void pubCameraPose(const Estimator &estimator, const std_msgs::Header &header);             //发布每次优化滑窗后窗口中最后一个图像帧的相机位姿信息及其可视化信息的函数

void pubPointCloud(const Estimator &estimator, const std_msgs::Header &header);             //发布窗口中特征点点云信息的函数

void pubTF(const Estimator &estimator, const std_msgs::Header &header);                     //广播最新帧坐标系到世界坐标系的转换关系（位姿）、相机到IMU坐标系之间的转换关系、发布相机与IMU之间的外参信息的函数

void pubKeyframe(const Estimator &estimator);                                               //发布优化滑窗后最新帧的前一帧的位姿、发布优化滑窗后最新帧的前一帧包含的点云信息（不含该帧起始的特征点）的函数

void pubRelocalization(const Estimator &estimator);                                         //发布估计器回环优化后漂移信息的函数