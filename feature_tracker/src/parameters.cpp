#include "parameters.h"

std::string IMAGE_TOPIC;
std::string IMU_TOPIC;
std::string OPTICAL_TRACK_SUCCESS_NUM_PATH; 
std::vector<std::string> CAM_NAMES;
std::string FISHEYE_MASK;
int MAX_CNT;
int MIN_DIST;
int WINDOW_SIZE;
int FREQ;
double F_THRESHOLD;
int SHOW_TRACK;
int STEREO_TRACK;
int EQUALIZE;
int ROW;
int COL;
double FOCAL_LENGTH_X;
double FOCAL_LENGTH_Y;
int FISHEYE;
bool PUB_THIS_FRAME;

#define WINDOW_COLOR 20             //特征点可视化颜色参数
#define FRED_DEFAULT 100            //默认图像发布频率为100Hz

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)       //读取对应节点的参数变量的模板函数
{
    T ans;
    if (n.getParam(name, ans))  //读取name的值（字符串）
    {
        ROS_INFO_STREAM("Loaded " << name << ": " << ans);
    }
    else                        //若读取失败则打印错误信息
    {
        ROS_ERROR_STREAM("Failed to load " << name);
        n.shutdown();
    }
    return ans;                 //返回读取的参数值
}

void readParameters(ros::NodeHandle &n)                 //读取节点的参数配置
{
    std::string config_file;                                            //配置文件的名称
    config_file = readParam<std::string>(n, "config_file");             //读取节点的配置文件名称
    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);     //读取配置文件
    if(!fsSettings.isOpened())                                          //若配置文件打不开则输出错误信息
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }
    std::string VID_FOLDER_PATH = readParam<std::string>(n, "vid_slam_folder");        //读取项目所在的文件夹路径

    std::string OUTPUT_PATH;                            //节点运行结果输出路径   
    fsSettings["output_path"] >> OUTPUT_PATH;           //读取运行结果输出路径
    OPTICAL_TRACK_SUCCESS_NUM_PATH = OUTPUT_PATH + "/optical_track_success_num.csv";        //记录成功追踪到特征点数目的文件对应的输出路径
    //std::ofstream fout(OPTICAL_TRACK_SUCCESS_NUM_PATH, std::ios::trunc);                  //创建输出对象并暂时关闭该对象
    //fout.close();

    fsSettings["image_topic"] >> IMAGE_TOPIC;           //读取图像ROS TOPIC的名称信息
    fsSettings["imu_topic"] >> IMU_TOPIC;               //读取IMU的ROS TOPIC的名称信息
    MAX_CNT = fsSettings["max_cnt"];                    //读取特征点个数上限
    MIN_DIST = fsSettings["min_dist"];                  //读取特征点间最小间距参数
    ROW = fsSettings["image_height"];                   //读取图像高度参数
    COL = fsSettings["image_width"];                    //读取图像宽度参数
    FOCAL_LENGTH_X =  fsSettings["focal_length_x"];     //读取相机内参（针孔归一相机坐标与像素坐标的映射系数）
    FOCAL_LENGTH_Y =  fsSettings["focal_length_y"];
    FREQ = fsSettings["freq"];                          //读取控制光流跟踪结果发布频率的参数
    F_THRESHOLD = fsSettings["F_threshold"];            //读取RANSAC门限参数
    SHOW_TRACK = fsSettings["show_track"];              //读取是否在可视化界面显示图像特征点的标志位
    EQUALIZE = fsSettings["equalize"];                  //读取是否直方图均衡的标志位
    FISHEYE = fsSettings["fisheye"];                    //读取是否为鱼眼相机的标志位

    if (FISHEYE == 1)               //若为鱼眼相机
        FISHEYE_MASK = VID_FOLDER_PATH + "underwater_slam_config/fisheye_mask.jpg";     //读取鱼眼相机掩膜路径
    CAM_NAMES.push_back(config_file);       //将配置文件的名称记录到相机参数配置文件名称向量容器中

    WINDOW_SIZE = WINDOW_COLOR;             //在可视化界面设置特征点显示颜色深度的参数
    STEREO_TRACK = false;                   //双目相机标志位设为0（本算法为单目相机）
    PUB_THIS_FRAME = false;                 //发布本帧的标志位默认值设为false

    if (FREQ == 0)                  //若读取控制光流跟踪频率参数为0，则设置默认参数为100Hz
        FREQ = FRED_DEFAULT;

    fsSettings.release();           //关闭配置文件

}
