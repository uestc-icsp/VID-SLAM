#pragma once
#include "parameters.h"
#include <eigen3/Eigen/Dense>
#include <opencv2/core/eigen.hpp>
#include "factor/imu_factor.h"
#include <std_msgs/Header.h>

class dvl_frame                                                                             //估计器中DVL帧的属性信息类
{
  public:
    dvl_frame() = delete;                                                                   //禁止空构造
    dvl_frame(Eigen::Matrix3d _R, Eigen::Vector3d _P, Eigen::Vector3d _V, 
                Eigen::Vector3d _bg, Eigen::Vector3d _ba, bool _is_syn_image, int _syn_image_id, 
                bool _last_is_dvl, int _last_dvl_index, int _last_image_index,
                    Eigen::Vector3d _Vid, Eigen::Vector3d _angular_vel, std_msgs::Header _header, 
                    IntegrationBase *_pre_integration)
    {
        Vid = _Vid;                                                                         //构造函数记录相关属性信息
        angular_vel = _angular_vel;                                                         
        pre_integration = _pre_integration;                                                 
        header = _header;
        last_is_dvl = _last_is_dvl;
        last_dvl_index = _last_dvl_index;
        last_image_index = _last_image_index;

        is_syn_image = _is_syn_image;
        if (is_syn_image)
        {
            syn_image_id = _syn_image_id;
            last_is_dvl = false;
            last_image_index = syn_image_id;
        }    
        else
            syn_image_id = -1;

        P = _P;
        R = _R;
        V = _V;
        bg = _bg;
        ba = _ba;

    }

    void windowIndexSlide(const int out_image_num, const int out_dvl_num)                   //更改该DVL帧在优化窗口中索引位置的函数
    {
        assert(out_image_num >= 0);                                                         //检测输入数据的合理性
        assert(out_dvl_num >= 0);

        last_dvl_index = last_dvl_index - out_dvl_num;                                      //更新该DVL帧的上一DVL帧的位置索引
        last_image_index = last_image_index - out_image_num;                                //更新该DVL帧的上一图像帧的位置索引
        assert(last_image_index >= 0);

        if (is_syn_image)                                                                   //若该DVL帧为DV-syn帧
        {
            syn_image_id = syn_image_id - out_image_num;                                    //更新同步图像帧索引并检测有效性
            assert(syn_image_id >= 0);
            assert(syn_image_id == last_image_index);
        }

    }

    bool is_syn_image;                                                                      //该DVL帧是否与图像数据同步的标志位
    int syn_image_id;                                                                       //该DVL帧同步的对应图像的序号（若同步）
    Eigen::Vector3d Vid;                                                                    //该DVL帧在IMU坐标系中的测量速度
    Eigen::Vector3d angular_vel;                                                            //该DVL帧对应时刻的IMU测量角速度
    IntegrationBase *pre_integration;                                                       //该DVL帧对应的IMU预积分

    bool last_is_dvl;                                                                       //该DVL帧前一帧是否是DVL帧的标志位（false表示该DVL帧前面是图像数据）
    int last_dvl_index;                                                                     //该DVL帧前第一个DVL帧在滑动窗口中的索引位置
    int last_image_index;                                                                   //该DVL帧前第一个图像帧在滑动窗口中的索引位置

    Eigen::Vector3d P;                                                                      //该DVL帧对应的位移状态量
    Eigen::Vector3d V;                                                                      //该DVL帧对应的速度状态量
    Eigen::Matrix3d R;                                                                      //该DVL帧对应的旋转矩阵状态量
    Eigen::Vector3d bg;                                                                     //该DVL帧对应的IMU角速度零偏状态量
    Eigen::Vector3d ba;                                                                     //该DVL帧对应的IMU加速度零偏状态量
    std_msgs::Header header;                                                                //该DVL帧的头信息

};

