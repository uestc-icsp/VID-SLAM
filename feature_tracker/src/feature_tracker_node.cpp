#pragma once
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>  

#include "feature_tracker.h"

#define SHOW_UNDISTORTION 0                         //默认在可视化界面中不显示去畸后的图像

vector<uchar> r_status;                             //该三个变量未使用
vector<float> r_err;
queue<sensor_msgs::ImageConstPtr> img_buf;

ros::Publisher pub_img,pub_match;                   //图像特征点消息发布器；图像特征点可视化消息发布器
ros::Publisher pub_restart;                         //追踪器重启消息的发布器

FeatureTracker trackerData[NUM_OF_CAM];             //按照相机的个数创建追踪器
double first_image_time;                            //第一帧图像的时间戳（单位/秒）
int pub_count = 1;                                  //已经连续发布图像帧的数量
bool first_image_flag = true;                       //第一帧图像的标志位初始化为true
double last_image_time = 0;                         //上一帧图像的时间戳（单位/秒）
bool init_pub = false;                              //追踪器是否发布过消息（true表示发布过）

void img_callback(const sensor_msgs::ImageConstPtr &img_msg)        //追踪器节点对图像帧数据的回调函数
{
    if(first_image_flag)                                            //若接收图像是第一帧，记录对应时间戳后返回
    {
        first_image_flag = false;                                   //更新第一帧标志位为false
        first_image_time = img_msg->header.stamp.toSec();           //记录第一帧图像的时间戳
        last_image_time = img_msg->header.stamp.toSec();            //更新上一帧图像的时间戳
        return;
    }

    // detect unstable camera stream
    if (img_msg->header.stamp.toSec() - last_image_time > 1.0 || img_msg->header.stamp.toSec() < last_image_time)       //若本帧与上一帧之间时间差超过1秒，或时间顺序有问题，则重新启动追踪器
    {
        ROS_WARN("image discontinue! reset the feature tracker!");              //打印图像不连续的错误信息
        first_image_flag = true;                                                //重置第一帧图像的标志位
        last_image_time = 0;                                                    //重置上一帧图像的时间戳
        pub_count = 1;                                                          //重置已经连续发布图像帧的数量
        std_msgs::Bool restart_flag;                                            //生成追踪器重启的消息
        restart_flag.data = true;
        pub_restart.publish(restart_flag);                                      //发布追踪器重启的消息
        return;
    }
    last_image_time = img_msg->header.stamp.toSec();                            //更新上一帧图像的时间戳

    // frequency control
    if (round(1.0 * pub_count / (img_msg->header.stamp.toSec() - first_image_time)) <= FREQ)        //若发布帧的速度低于预设的频率
    {
        PUB_THIS_FRAME = true;                                                  //将发布本帧的标志位置为true
        // reset the frequency control
        if (abs(1.0 * pub_count / (img_msg->header.stamp.toSec() - first_image_time) - FREQ) < 0.01 * FREQ)     //若发布帧的频率在预设频率的99%-101%区间
        {
            first_image_time = img_msg->header.stamp.toSec();                   //将本帧时间戳置为第一帧图像时间戳
            pub_count = 0;                                                      //将发布帧的计数器置为0
        }
    }
    else                                                                        //若发布频率大于预设值则将发布本帧的标志位置为false
        PUB_THIS_FRAME = false;

    cv_bridge::CvImageConstPtr ptr;                         //将ROS图像格式转为mono格式
    if (img_msg->encoding == "8UC1")                        //若ROS中图像格式是8UC1
    {
        sensor_msgs::Image img;                             //复制图像信息
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);        //转为opencv的图像格式并得到图像的地址
    }
    else                                                                            //若为其他格式，则直接转为mono8格式
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat show_img = ptr->image;                                                  //得到转换后的图像
    TicToc t_r;                                                                     //开始计时
    for (int i = 0; i < NUM_OF_CAM; i++)                                            //遍历每一个相机（本算法只有一个相机）
    {
        ROS_DEBUG("processing camera %d", i);                                       //打印输出信息
        if (i != 1 || !STEREO_TRACK)                                                //若为单目
            trackerData[i].readImage(ptr->image.rowRange(ROW * i, ROW * (i + 1)), img_msg->header.stamp.toSec());       //利用光流追踪法进行特征点追踪
        else                                                                        //若为双目，则打印错误信息，并不进行光流追踪处理
        {       
            //ROS_WARN("vid-slam can't be used for stereo!");
            if (EQUALIZE)           
            {
                cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE();   
                clahe->apply(ptr->image.rowRange(ROW * i, ROW * (i + 1)), trackerData[i].cur_img);  
            }
            else        
                trackerData[i].cur_img = ptr->image.rowRange(ROW * i, ROW * (i + 1));          
        }

#if SHOW_UNDISTORTION                                                               //若要显示去畸变后的图像
        trackerData[i].showUndistortion("undistrotion_" + std::to_string(i));       //显示当前帧去畸变后的图像
#endif
    }
    int num = trackerData[0].optical_track_success_num;         //得到光流成功追踪到的特征点数目
    //trackerData[0].RecordTrackNum(img_msg, num);              //记录光流成功追踪到的特征点数目

  
    for (unsigned int i = 0;; i++)                              //为追踪器中新提取到的特征点分配ID
    {
        bool completed = false;                                 //是否完成的标志位
        for (int j = 0; j < NUM_OF_CAM; j++)                    //遍历每个相机
            if (j != 1 || !STEREO_TRACK)                        //为新特征点分配ID
                completed |= trackerData[j].updateID(i);        
        if (!completed)
            break;
    }

   if (PUB_THIS_FRAME)                                                              //如果需要发布本帧
   {
        pub_count++;                                                                //累计发布消息数量加一
        sensor_msgs::PointCloudPtr feature_points(new sensor_msgs::PointCloud);     //新建一个特征点点云信息消息
        sensor_msgs::ChannelFloat32 id_of_point;                                    //新建特征点ID信息消息
        sensor_msgs::ChannelFloat32 u_of_point;                                     //新建特征点像素坐标信息消息
        sensor_msgs::ChannelFloat32 v_of_point;
        sensor_msgs::ChannelFloat32 velocity_x_of_point;                            //新建特征点像素速度消息
        sensor_msgs::ChannelFloat32 velocity_y_of_point;

        feature_points->header = img_msg->header;                                   //设置特征点消息的头和帧ID
        feature_points->header.frame_id = "world";

        vector<set<int>> hash_ids(NUM_OF_CAM);                                      //存储图像中追踪到的追踪次数大于1的特征点的ID（实际未使用）      
        for (int i = 0; i < NUM_OF_CAM; i++)                                        //遍历每个相机
        {
            auto &un_pts = trackerData[i].cur_un_pts;                               //得到光流追踪结束后最新帧包含特征点的归一相机坐标容器的引用
            auto &cur_pts = trackerData[i].cur_pts;                                 //得到光流追踪结束后最新帧包含特征点的像素坐标容器的引用
            auto &ids = trackerData[i].ids;                                         //得到光流追踪结束后最新帧包含特征点ID容器的引用
            auto &pts_velocity = trackerData[i].pts_velocity;                       //得到光流追踪结束后最新帧包含特征点像素速度容器的引用
            for (unsigned int j = 0; j < ids.size(); j++)                           //遍历追踪到的特征点
            {
                if (trackerData[i].track_cnt[j] > 1)                                //若该特征点被追踪到的次数大于1（即能够构造匹配对）
                {
                    int p_id = ids[j];                                              //得到对应特征点ID
                    hash_ids[i].insert(p_id);                                       //在容器中插入本特征点ID
                    geometry_msgs::Point32 p;                                       //创建该特征点归一化相机坐标消息
                    p.x = un_pts[j].x;
                    p.y = un_pts[j].y;
                    p.z = 1;

                    feature_points->points.push_back(p);                            //将特征点归一坐标信息撰写到点云信息中
                    id_of_point.values.push_back(p_id * NUM_OF_CAM + i);            //撰写该点的特征点ID信息
                    u_of_point.values.push_back(cur_pts[j].x);                      //撰写该点的特征点的像素坐标信息
                    v_of_point.values.push_back(cur_pts[j].y);
                    velocity_x_of_point.values.push_back(pts_velocity[j].x);        //撰写该点的特征点的速度信息
                    velocity_y_of_point.values.push_back(pts_velocity[j].y);
                }
            }
        }
        
        feature_points->channels.push_back(id_of_point);                            //将各种信息打包到消息中
        feature_points->channels.push_back(u_of_point);
        feature_points->channels.push_back(v_of_point);
        feature_points->channels.push_back(velocity_x_of_point);
        feature_points->channels.push_back(velocity_y_of_point);
        ROS_DEBUG("publish %f, at %f", feature_points->header.stamp.toSec(), ros::Time::now().toSec());             //打印发布该消息的时间

        // skip the first image; since no optical speed on frist image
        if (!init_pub)                                          //舍弃第一次需要发布的消息
        {
            init_pub = 1;                                       
        }
        else
            pub_img.publish(feature_points);                    //发布光流追踪后的特征点点云消息

        if (SHOW_TRACK)                                         //若要在可视化界面显示追踪的特征点
        {
            ptr = cv_bridge::cvtColor(ptr, sensor_msgs::image_encodings::BGR8);             //转换图像消息的格式
            //cv::Mat stereo_img(ROW * NUM_OF_CAM, COL, CV_8UC3);
            cv::Mat stereo_img = ptr->image;                                                //浅拷贝图像数据                                          

            for (int i = 0; i < NUM_OF_CAM; i++)                                            //遍历相机
            {
                cv::Mat tmp_img = stereo_img.rowRange(i * ROW, (i + 1) * ROW);                                                  //浅拷贝对应区域图像数据
                cv::cvtColor(show_img, tmp_img, CV_GRAY2RGB);                                                                   //转换格式
                for (unsigned int j = 0; j < trackerData[i].cur_pts.size(); j++)                                                //遍历追踪器中的特征点
                {
                    double len = std::min(1.0, 1.0 * trackerData[i].track_cnt[j] / WINDOW_SIZE);                                //计算特征点颜色深度
                    cv::circle(tmp_img, trackerData[i].cur_pts[j], 2, cv::Scalar(255 * (1 - len), 0, 255 * len), 2);            //在图像上圈出对应特征点区域
                    //draw speed line
                    /*
                    Vector2d tmp_cur_un_pts (trackerData[i].cur_un_pts[j].x, trackerData[i].cur_un_pts[j].y);
                    Vector2d tmp_pts_velocity (trackerData[i].pts_velocity[j].x, trackerData[i].pts_velocity[j].y);
                    Vector3d tmp_prev_un_pts;
                    tmp_prev_un_pts.head(2) = tmp_cur_un_pts - 0.10 * tmp_pts_velocity;
                    tmp_prev_un_pts.z() = 1;
                    Vector2d tmp_prev_uv;
                    trackerData[i].m_camera->spaceToPlane(tmp_prev_un_pts, tmp_prev_uv);
                    cv::line(tmp_img, trackerData[i].cur_pts[j], cv::Point2f(tmp_prev_uv.x(), tmp_prev_uv.y()), cv::Scalar(255 , 0, 0), 1 , 8, 0);
                    */
                    //char name[10];
                    //sprintf(name, "%d", trackerData[i].ids[j]);
                    //cv::putText(tmp_img, name, trackerData[i].cur_pts[j], cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0));
                }
            }
            //cv::imshow("vis", stereo_img);
            //cv::waitKey(5);
            pub_match.publish(ptr->toImageMsg());                                   //发布标注了特征点的图像消息
        }
    }
    ROS_INFO("whole feature tracker processing costs: %f", t_r.toc());              //打印处理图像帧消息耗时
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "feature_tracker");                                                   //初始化追踪器节点
    ros::NodeHandle n("~");                                                                     //设置节点句柄
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);        //设置日志输出级别
    readParameters(n);                                                                          //读取追踪器节点配置参数

    for (int i = 0; i < NUM_OF_CAM; i++)                                    //按相机个数读取相机参数并创立追踪器（本算法为单目，只有一个相机）
        trackerData[i].readIntrinsicParameter(CAM_NAMES[i]);

    if(FISHEYE)                                                             //若为鱼眼相机
    {
        for (int i = 0; i < NUM_OF_CAM; i++)                                //遍历每个相机
        {
            trackerData[i].fisheye_mask = cv::imread(FISHEYE_MASK, 0);      //读取每个鱼眼相机的掩膜
            if(!trackerData[i].fisheye_mask.data)                           //若有鱼眼相机的掩膜没有读取到，则打印输出错误信息并停止系统
            {
                ROS_INFO("load mask fail");
                ROS_BREAK();
            }
            else                                                            //若成功读取，打印提示信息
                ROS_INFO("load mask success");
        }
    }

    ros::Subscriber sub_img = n.subscribe(IMAGE_TOPIC, 100, img_callback);      //追踪器订阅图像帧话题并按照回调函数处理消息

    pub_img = n.advertise<sensor_msgs::PointCloud>("feature", 1000);            //特征点点云消息发布器
    pub_match = n.advertise<sensor_msgs::Image>("feature_img",1000);            //追踪可视化图像消息发布器
    pub_restart = n.advertise<std_msgs::Bool>("restart",1000);                  //追踪器重启消息发布器
    /*
    if (SHOW_TRACK)
        cv::namedWindow("vis", cv::WINDOW_NORMAL);
    */
    ros::spin();                                                                //循环执行回调函数
    return 0;
}
