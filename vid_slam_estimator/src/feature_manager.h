#ifndef FEATURE_MANAGER_H
#define FEATURE_MANAGER_H

#include <list>
#include <algorithm>
#include <vector>
#include <numeric>
using namespace std;

#include <eigen3/Eigen/Dense>
using namespace Eigen;

#include <ros/console.h>
#include <ros/assert.h>

#include "parameters.h"

class FeaturePerFrame                             //特定特征点在对应帧中的信息类
{
  public:
    FeaturePerFrame(const Eigen::Matrix<double, 7, 1> &_point, double td)
    {
        point.x() = _point(0);                    //特征点的相机坐标系坐标
        point.y() = _point(1);
        point.z() = _point(2);
        uv.x() = _point(3);                       //特征点的像素坐标
        uv.y() = _point(4);
        velocity.x() = _point(5);                 //特征点的像素速度
        velocity.y() = _point(6); 
        cur_td = td;                              //IMU与相机之间的时间差
    }
    double cur_td;                                //IMU与相机之间的时间差
    Vector3d point;                               //特征点在相机坐标系中坐标
    Vector2d uv;                                  //特征点在该帧中的像素坐标
    Vector2d velocity;                            //特征点在该帧中的像素速度
    double z;
    bool is_used;
    double parallax;
    MatrixXd A;
    VectorXd b;
    double dep_gradient;
};

class FeaturePerId                                                //特定特征点（路标点）的属性信息类（记录了所有观测帧的观测信息）
{
  public:
    const int feature_id;                                         //特征点的ID
    int start_frame;                                              //第一次观测到该特征点的窗口帧序号
    vector<FeaturePerFrame> feature_per_frame;                    //其所有观测帧信息

    int used_num;                                                 //特征点被观测到的次数（即观测信息FeaturePerFrame帧的个数）
    bool is_outlier;                                              //是否为外点
    bool is_margin;                                               //是否边缘化
    double estimated_depth;                                       //特征点对应的深度（start_frame帧的坐标系）
    int solve_flag;                                               // 0 haven't solve yet; 1 solve succ; 2 solve fail;

    Vector3d gt_p;

    FeaturePerId(int _feature_id, int _start_frame)               //构造函数
        : feature_id(_feature_id), start_frame(_start_frame),
          used_num(0), estimated_depth(-1.0), solve_flag(0)
    {
    }

    int endFrame();                                               //该特征点的最后一个观测窗口帧序号的接口函数
};

class FeatureManager                                                        //特征点管理器
{
  public:
    FeatureManager(Matrix3d _Rs[]);                                         //特征管理器构造函数（将IMU在世界坐标中的旋转矩阵数组的地址传给特征管理器）

    void setRic(Matrix3d _ric[]);                                           //设置相机与IMU之间旋转矩阵外参的函数
    void clearState();                                                      //清除管理器中所有特征点属性的函数
    int getFeatureCount();                                                  //管理器稳定有效特征点的个数接口函数
    int getVisualConstraintsCount();                                        //管理器有效视觉约束的个数接口函数

    //在特征管理器中添加新图像中包含的特征点观测信息，并判断该帧是否需要作为关键帧的函数
    //参数：查询时的估计器中窗口包含的帧的数量；本征图像特征信息<特征点ID，<相机ID（本系统只有相机ID0）,特征点的观测信息（归一相机坐标，像素坐标，速度）>>；相机与IMU之间的时间偏移
    bool addFeatureCheckParallax(int frame_count, const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, double td);      

    void debugShow();                                                       //调试输出管理器中的特征点信息（调试使用）

    //得到在滑动窗口中帧号frame_count_l与frame_count_r两帧之间完整追踪到的特征点在这两帧中的归一化相机坐标
    vector<pair<Vector3d, Vector3d>> getCorresponding(int frame_count_l, int frame_count_r);      

    //void updateDepth(const VectorXd &x);
    void setDepth(const VectorXd &x);                                       //通过逆深度向量设置有效特征点深度的函数（顺序是特征管理器中链表中的特征点的顺序）
    void removeFailures();                                                  //追踪管理器移除深度求解失败的特征点的函数
    void clearDepth(const VectorXd &x);                                     //通过逆深度向量初始化特征点深度的函数（顺序是特征管理器中特征点的顺序，且未更新深度标志位）
    VectorXd getDepthVector();                                              //管理器中包含的有效特征点的逆深度接口（顺序是特征管理器中链表中的特征点的顺序）
    void triangulate(Vector3d Ps[], Vector3d tic[], Matrix3d ric[]);        //特征点三角化估计深度的函数（参数：该相机帧对应时刻IMU的世界坐标；相机与IMU之间的位移外参；相机与IMU之间的旋转矩阵外参）
    void removeOutlier();                                                   //去除管理器中外点特征点的函数（在本系统中未使用）

    //滑出最旧帧的特征点后更新特征点管理器中特征点观测信息的函数
    //参数：最旧帧的在世界坐标系中的旋转矩阵；最旧帧的在世界坐标系中的位移；次旧帧的在世界坐标系中的旋转矩阵；；次旧帧的在世界坐标系中的旋转矩阵；
    void removeBackShiftDepth(Eigen::Matrix3d marg_R, Eigen::Vector3d marg_P, Eigen::Matrix3d new_R, Eigen::Vector3d new_P);    

    void removeBack();                                                      //滑出滑动窗口中最旧帧的特征点的函数（没有转移深度信息，只能在系统初始化阶段使用）
    void removeFront(int frame_count);                                      //在窗口中滑出次新帧特征点的函数（只能在窗口为满时调用）
    
    list<FeaturePerId> feature;                                             //特征点管理器中包含的特征点属性的链表（存储特征点的观测信息）
    int last_track_num;                                                     //最新图像帧与滑动窗口帧共视的路标点的个数

  private:
    double compensatedParallax2(const FeaturePerId &it_per_id, int frame_count);        //计算特征点第三新帧与第二新帧之间视差的函数
    const Matrix3d *Rs;                                                                 //相机帧对应时刻IMU的在世界坐标系的旋转矩阵地址
    Matrix3d ric[NUM_OF_CAM];                                                           //相机与IMU之间的旋转矩阵外参
};

#endif