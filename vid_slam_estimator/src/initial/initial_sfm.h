#pragma once 
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <eigen3/Eigen/Dense>
#include <iostream>
#include <cstdlib>
#include <deque>
#include <map>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
using namespace Eigen;
using namespace std;

struct SFMFeature																			//初始化SFM中特征点的对应的观测信息
{
    bool state;																				//是否被三角化的标志
    int id;																					//该特征点的ID
    vector<pair<int,Vector2d>> observation;													//该特征点SFM特征对应的每帧的观测信息<帧ID，对应归一化相机坐标的XY值>
    double position[3];																		//三角化后的坐标（相对于参考坐标系（初始化阶段为匹配帧的坐标系））
    double depth;
};

struct ReprojectionError3D																	//重投影误差结构体
{
	ReprojectionError3D(double observed_u, double observed_v)								//构造函数
		:observed_u(observed_u), observed_v(observed_v)
		{}

	template <typename T>																	//括号符的重载（详见ceres的使用）
	bool operator()(const T* const camera_R, const T* const camera_T, const T* point, T* residuals) const
	{
		T p[3];
		ceres::QuaternionRotatePoint(camera_R, point, p);									//计算路标点在该帧坐标系中的坐标
		p[0] += camera_T[0]; p[1] += camera_T[1]; p[2] += camera_T[2];
		T xp = p[0] / p[2];																	//得到归一化相机坐标
    	T yp = p[1] / p[2];
    	residuals[0] = xp - T(observed_u);													//计算路标点的重投影误差
    	residuals[1] = yp - T(observed_v);
    	return true;
	}

	static ceres::CostFunction* Create(const double observed_x,								//静态函数构建一个逆投影对象
	                                   const double observed_y) 
	{
	  return (new ceres::AutoDiffCostFunction<												//使用自动求导模板参数，顺序为：误差类型，输出维度，输入维度
	          ReprojectionError3D, 2, 4, 3, 3>(												//误差类型：ReprojectionError3D，输出维度：2，即residuals[0],[1]，输入维度：相机旋转四元数4，位移3，路标点的三维坐标3
	          	new ReprojectionError3D(observed_x,observed_y)));
	}

	double observed_u;																		//观测的归一相机坐标XY
	double observed_v;
};

class GlobalSFM
{
public:
	GlobalSFM();																			//空构造
	bool construct(int frame_num, Quaterniond* q, Vector3d* T, int l,						//SFM重构函数：窗口+长度，q为其他帧相对帧l坐标系的旋转数组地址，
			  const Matrix3d relative_R, const Vector3d relative_T,							//T为其他帧相对帧l坐标系的位移数组地址，l为与最新帧最优匹配的帧号，relative_R和relative_T是最新帧相对匹配帧的旋转和位移
			  vector<SFMFeature> &sfm_f, map<int, Vector3d> &sfm_tracked_points);			//sfm_f是特征点的sfm观测信息容器，sfm_tracked_points是sfm特征点ID及其在匹配帧坐标系下的路标点三维坐标
	//注意：这里返还的q,T数组元素是窗口帧在匹配帧（帧l）坐标系中的旋转量和位移，sfm_f和sfm_tracked_points的路标点三维坐标在匹配帧坐标系中

private:
	bool solveFrameByPnP(Matrix3d &R_initial, Vector3d &P_initial, int i, vector<SFMFeature> &sfm_f);			//利用已经三角化的特征点基于3D-2D的PnP计算帧号i的逆位姿的函数

	void triangulatePoint(Eigen::Matrix<double, 3, 4> &Pose0, Eigen::Matrix<double, 3, 4> &Pose1,
							Vector2d &point0, Vector2d &point1, Vector3d &point_3d);		//三角化特征点的函数（参数：两帧逆位姿（相对于参考坐标系），对应特征点相机坐标XY值，三角化结果（相对于参考坐标系））

	void triangulateTwoFrames(int frame0, Eigen::Matrix<double, 3, 4> &Pose0, 
							  int frame1, Eigen::Matrix<double, 3, 4> &Pose1,
							  vector<SFMFeature> &sfm_f);									//三角化两帧中均包含的特征点（得到相对于参考坐标系的路标点坐标）

	int feature_num;																		//传入的SFM特征点的数量
};