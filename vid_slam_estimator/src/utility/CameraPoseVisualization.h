#pragma once

#include <ros/ros.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>

class CameraPoseVisualization {
public:
	std::string m_marker_ns;															//对象的名称

	CameraPoseVisualization(float r, float g, float b, float a);						//相机位姿可视化信息的构造函数
	
	void setImageBoundaryColor(float r, float g, float b, float a=1.0);					//可视化信息图像边界的颜色设置函数
	void setOpticalCenterConnectorColor(float r, float g, float b, float a=1.0);		//可视化信息光心连接线颜色的设置函数
	void setScale(double s);															//尺度因子的设置函数
	void setLineWidth(double width);													//连接线粗细度的设置函数

	void add_pose(const Eigen::Vector3d& p, const Eigen::Quaterniond& q);				//添加标记点信息的函数
	void reset();																		//清空可视化信息的函数

	void publish_by(ros::Publisher& pub, const std_msgs::Header& header);				//发布可视化信息的函数
	void add_edge(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1);
	void add_loopedge(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1);
private:
	std::vector<visualization_msgs::Marker> m_markers;									//每帧可视化信息的容器
	std_msgs::ColorRGBA m_image_boundary_color;											//图像边界的颜色
	std_msgs::ColorRGBA m_optical_center_connector_color;								//光心连接线的颜色
	double m_scale;																		//尺度缩放因子
	double m_line_width;																//连接线的粗细度

	static const Eigen::Vector3d imlt;													//图像的四个边界点的相机坐标系坐标
	static const Eigen::Vector3d imlb;
	static const Eigen::Vector3d imrt;
	static const Eigen::Vector3d imrb;
	static const Eigen::Vector3d oc  ;													//相机光心的坐标
	static const Eigen::Vector3d lt0 ;			
	static const Eigen::Vector3d lt1 ;
	static const Eigen::Vector3d lt2 ;
};
