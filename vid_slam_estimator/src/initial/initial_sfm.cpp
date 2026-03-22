#include "initial_sfm.h"

#define PNP_WARNING_THRESHOLD 15															//通过三角化的特征点求解帧位姿的警告门限
#define PNP_THRESHOLD 10																	//三角化特征点求解位姿的特征点数目门限
#define MAX_SOLVER_TIME_IN_SECONDS 0.2														//非线性优化最大时间
#define MAX_FINAL_COST	5e-03																//优化后最大残差门限

GlobalSFM::GlobalSFM(){}

void GlobalSFM::triangulatePoint(Eigen::Matrix<double, 3, 4> &Pose0, Eigen::Matrix<double, 3, 4> &Pose1,
						Vector2d &point0, Vector2d &point1, Vector3d &point_3d)				//三角化特征点的函数
{
	Matrix4d design_matrix = Matrix4d::Zero();
	design_matrix.row(0) = point0[0] * Pose0.row(2) - Pose0.row(0);							//初始化SVD分解矩阵
	design_matrix.row(1) = point0[1] * Pose0.row(2) - Pose0.row(1);
	design_matrix.row(2) = point1[0] * Pose1.row(2) - Pose1.row(0);
	design_matrix.row(3) = point1[1] * Pose1.row(2) - Pose1.row(1);
	Vector4d triangulated_point;
	triangulated_point =																	//得到SVD分解得到的最小奇异值对应的单位奇异矢量
		      design_matrix.jacobiSvd(Eigen::ComputeFullV).matrixV().rightCols<1>();
	point_3d(0) = triangulated_point(0) / triangulated_point(3);							//计算得到路标点在参考坐标系（pose0）中的相机坐标
	point_3d(1) = triangulated_point(1) / triangulated_point(3);
	point_3d(2) = triangulated_point(2) / triangulated_point(3);
}


bool GlobalSFM::solveFrameByPnP(Matrix3d &R_initial, Vector3d &P_initial, int i,
								vector<SFMFeature> &sfm_f)									//利用已经三角化的特征点基于3D-2D的PnP计算帧号i的逆位姿
{
	vector<cv::Point2f> pts_2_vector;														//存储帧号i中包含的已三角化特征点的归一相机坐标XY
	vector<cv::Point3f> pts_3_vector;														//存储帧号i中包含的已三角化特征点的路标点相对参考系（初始化阶段为匹配帧坐标系）坐标
	for (int j = 0; j < feature_num; j++)													//遍历SFM特征点属性
	{
		if (sfm_f[j].state != true)															//若特征点未被三角化则停止本次循环
			continue;
		Vector2d point2d;
		for (int k = 0; k < (int)sfm_f[j].observation.size(); k++)							//遍历该特征点的观测信息
		{
			if (sfm_f[j].observation[k].first == i)											//若在传入的帧号中有该点的观测信息
			{
				Vector2d img_pts = sfm_f[j].observation[k].second;							//得到对应观测信息的归一化相机坐标XY值
				cv::Point2f pts_2(img_pts(0), img_pts(1));									//得到相关坐标信息并存入相关容器
				pts_2_vector.push_back(pts_2);
				cv::Point3f pts_3(sfm_f[j].position[0], sfm_f[j].position[1], sfm_f[j].position[2]);
				pts_3_vector.push_back(pts_3);
				break;
			}
		}
	}
	if (int(pts_2_vector.size()) < PNP_WARNING_THRESHOLD)									//若帧号i中包含的已三角化特征点个数小于预设值
	{
		printf("unstable features tracking, please slowly move you device!\n");				//打印提示信息
		if (int(pts_2_vector.size()) < PNP_THRESHOLD)										//若帧号i中包含的已三角化特征点个数小于预设值，则返回false表示3D-2D的PnP计算帧号i的逆位姿失败
			return false; 
	}
	cv::Mat r, rvec, t, D, tmp_r;															//pnp计算后的旋转矩阵(opencv)；旋转向量；位移量；未知；计算pnp前的旋转矩阵
	cv::eigen2cv(R_initial, tmp_r);															//旋转矩阵转为opencv矩阵格式
	cv::Rodrigues(tmp_r, rvec);																//旋转矩阵转为旋转向量
	cv::eigen2cv(P_initial, t);																//位移量转为opencv矩阵格式
	cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);						//相机的内参矩阵设置为单位阵
	bool pnp_succ;																			//pnp计算的结果
	pnp_succ = cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1);					//计算pnp并返回是否计算成功的标志位
	if(!pnp_succ)																			//若pnp计算失败则返回false表示3D-2D的PnP计算帧号i的逆位姿失败
	{
		return false;
	}
	cv::Rodrigues(rvec, r);																	//将旋转向量转为旋转矩阵
	//cout << "r " << endl << r << endl;
	MatrixXd R_pnp;
	cv::cv2eigen(r, R_pnp);																	//转为eigen格式的旋转矩阵
	MatrixXd T_pnp;				
	cv::cv2eigen(t, T_pnp);																	//转为eigen格式的位移量
	R_initial = R_pnp;																		//将计算得到的逆位姿返给传入参数的引用
	P_initial = T_pnp;
	return true;																			//返回true表示3D-2D的PnP计算帧号i的逆位姿成功

}

void GlobalSFM::triangulateTwoFrames(int frame0, Eigen::Matrix<double, 3, 4> &Pose0, 
									 int frame1, Eigen::Matrix<double, 3, 4> &Pose1,
									 vector<SFMFeature> &sfm_f)								//三角化两帧中均包含的特征点（得到相对于参考坐标系的路标点坐标）
{
	assert(frame0 != frame1);																//保证三角化的不是同一帧
	for (int j = 0; j < feature_num; j++)													//遍历SFM特征点
	{
		if (sfm_f[j].state == true)															//若对应的特征点已经三角化则停止本次循环
			continue;
		bool has_0 = false, has_1 = false;
		Vector2d point0;
		Vector2d point1;
		for (int k = 0; k < (int)sfm_f[j].observation.size(); k++)							//遍历该特征点的观测信息
		{
			if (sfm_f[j].observation[k].first == frame0)									//若在观测信息中找到了在三角化第一帧中的观测信息
			{
				point0 = sfm_f[j].observation[k].second;									//记录该特征点在该帧中的归一化相机坐标，并将标志位置为true表示找到了
				has_0 = true;
			}
			if (sfm_f[j].observation[k].first == frame1)									//若在观测信息中找到了在三角化第二帧中的观测信息
			{
				point1 = sfm_f[j].observation[k].second;									//记录该特征点在该帧中的归一化相机坐标，并将标志位置为true表示找到了
				has_1 = true;
			}
		}
		if (has_0 && has_1)																	//若在两帧中均找到了该特征点的观测信息
		{
			Vector3d point_3d;
			triangulatePoint(Pose0, Pose1, point0, point1, point_3d);						//三角化对应特征点
			sfm_f[j].state = true;															//三角化的标志位置为ture表示完成了三角化
			sfm_f[j].position[0] = point_3d(0);												//更新路标点的坐标
			sfm_f[j].position[1] = point_3d(1);
			sfm_f[j].position[2] = point_3d(2);
			//cout << "trangulated : " << frame1 << "  3d point : "  << j << "  " << point_3d.transpose() << endl;
		}							  
	}
}

// 	 q w_R_cam t w_R_cam
//  c_rotation cam_R_w 
//  c_translation cam_R_w
// relative_q[i][j]  j_q_i
// relative_t[i][j]  j_t_ji  (j < i)
bool GlobalSFM::construct(int frame_num, Quaterniond* q, Vector3d* T, int l,
			  const Matrix3d relative_R, const Vector3d relative_T,
			  vector<SFMFeature> &sfm_f, map<int, Vector3d> &sfm_tracked_points)
{
	feature_num = sfm_f.size();																//得到特征点SFM特征的个数
	//cout << "set 0 and " << l << " as known " << endl;
	// have relative_r relative_t
	// intial two view
	q[l].w() = 1;																			//匹配帧的位姿初始化为单位情况
	q[l].x() = 0;
	q[l].y() = 0;
	q[l].z() = 0;
	T[l].setZero();
	q[frame_num - 1] = q[l] * Quaterniond(relative_R);										//最新帧的位姿初始化为先前计算得到的相对位姿（这里是最新帧相对于匹配帧的位姿）
	T[frame_num - 1] = relative_T;
	//cout << "init q_l " << q[l].w() << " " << q[l].vec().transpose() << endl;
	//cout << "init t_l " << T[l].transpose() << endl;

	//rotate to cam frame
	Matrix3d c_Rotation[frame_num];			
	Vector3d c_Translation[frame_num];
	Quaterniond c_Quat[frame_num];
	double c_rotation[frame_num][4];
	double c_translation[frame_num][3];
	Eigen::Matrix<double, 3, 4> Pose[frame_num];

	c_Quat[l] = q[l].inverse();																//初始化与最新帧匹配的帧的逆位姿（单位位姿）
	c_Rotation[l] = c_Quat[l].toRotationMatrix();
	c_Translation[l] = -1 * (c_Rotation[l] * T[l]);
	Pose[l].block<3, 3>(0, 0) = c_Rotation[l];
	Pose[l].block<3, 1>(0, 3) = c_Translation[l];

																							//由于最新帧的位姿初始化为先前计算得到的相对位姿（是最新帧相对于匹配帧的位姿），因此需要求逆转换一次，变为匹配帧相对于最新帧的位姿才能进行三角化（见三角化原理）
	c_Quat[frame_num - 1] = q[frame_num - 1].inverse();										//初始化最新帧的逆位姿（初始化为匹配帧相对于最新帧的位姿）
	c_Rotation[frame_num - 1] = c_Quat[frame_num - 1].toRotationMatrix();
	c_Translation[frame_num - 1] = -1 * (c_Rotation[frame_num - 1] * T[frame_num - 1]);
	Pose[frame_num - 1].block<3, 3>(0, 0) = c_Rotation[frame_num - 1];
	Pose[frame_num - 1].block<3, 1>(0, 3) = c_Translation[frame_num - 1];


	//1: trangulate between l ----- frame_num - 1
	//2: solve pnp l + 1; trangulate l + 1 ------- frame_num - 1; 
	for (int i = l; i < frame_num - 1 ; i++)												//从与最新帧相匹配的帧开始遍历窗口中的帧
	{
		// solve pnp
		if (i > l)																			//若是匹配帧后的帧
		{
			Matrix3d R_initial = c_Rotation[i - 1];											//逆位姿初始化为上一帧的逆位姿
			Vector3d P_initial = c_Translation[i - 1];
			if(!solveFrameByPnP(R_initial, P_initial, i, sfm_f))							//若3D-2D的pnp计算帧号i的逆位姿失败，则返回false表示初始化重构失败
				return false;
			c_Rotation[i] = R_initial;														//更新pnp计算得到帧号i的逆位姿估计结果到相关数组中
			c_Translation[i] = P_initial;
			c_Quat[i] = c_Rotation[i];		
			Pose[i].block<3, 3>(0, 0) = c_Rotation[i];
			Pose[i].block<3, 1>(0, 3) = c_Translation[i];
		}

		// triangulate point based on the solve pnp result
		triangulateTwoFrames(i, Pose[i], frame_num - 1, Pose[frame_num - 1], sfm_f);		//三角化该帧与最新帧共有的特征点
	}
	//3: triangulate l-----l+1 l+2 ... frame_num -2
	for (int i = l + 1; i < frame_num - 1; i++)												//遍历窗口中匹配帧后面的帧
		triangulateTwoFrames(l, Pose[l], i, Pose[i], sfm_f);								//三角化该帧与匹配帧共有的特征点
	//4: solve pnp l-1; triangulate l-1 ----- l
	//             l-2              l-2 ----- l
	for (int i = l - 1; i >= 0; i--)														//遍历窗口中匹配帧前面的帧
	{
		//solve pnp
		Matrix3d R_initial = c_Rotation[i + 1];												//逆位姿初始化为该帧下一帧的位姿
		Vector3d P_initial = c_Translation[i + 1];
		if(!solveFrameByPnP(R_initial, P_initial, i, sfm_f))								//若3D-2D的pnp计算帧号i的逆位姿失败，则返回false表示初始化重构失败
			return false;
		c_Rotation[i] = R_initial;															//更新pnp计算得到帧号i的逆位姿估计结果到相关数组中
		c_Translation[i] = P_initial;
		c_Quat[i] = c_Rotation[i];				
		Pose[i].block<3, 3>(0, 0) = c_Rotation[i];
		Pose[i].block<3, 1>(0, 3) = c_Translation[i];
		//triangulate
		triangulateTwoFrames(i, Pose[i], l, Pose[l], sfm_f);								//三角化该帧与匹配帧共有的特征点
	}
	//5: triangulate all other points
	for (int j = 0; j < feature_num; j++)													//遍历SFM特征点，将所有特征点三角化
	{
		if (sfm_f[j].state == true)															//若该特征点已经被三角化则停止本次循环
			continue;
		if ((int)sfm_f[j].observation.size() >= 2)											//若该特征点未被三角化且被观测次数大于等于2
		{
			Vector2d point0, point1;
			int frame_0 = sfm_f[j].observation[0].first;									//得到其第一次观测和最后一次观测的帧号及归一相机XY值
			point0 = sfm_f[j].observation[0].second;
			int frame_1 = sfm_f[j].observation.back().first;
			point1 = sfm_f[j].observation.back().second;
			Vector3d point_3d;
			triangulatePoint(Pose[frame_0], Pose[frame_1], point0, point1, point_3d);		//利用这两帧的逆位姿（根据前面的计算已有位姿估计）三角化该特征点
			sfm_f[j].state = true;															//三角化的标志位置为ture表示完成了三角化
			sfm_f[j].position[0] = point_3d(0);												//更新路标点的坐标
			sfm_f[j].position[1] = point_3d(1);
			sfm_f[j].position[2] = point_3d(2);
			//cout << "trangulated : " << frame_0 << " " << frame_1 << "  3d point : "  << j << "  " << point_3d.transpose() << endl;
		}		
	}

	/*
	for (int i = 0; i < frame_num; i++)
	{
		q[i] = c_Rotation[i].transpose(); 
		cout << "solvePnP  q" << " i " << i <<"  " <<q[i].w() << "  " << q[i].vec().transpose() << endl;
	}
	for (int i = 0; i < frame_num; i++)
	{
		Vector3d t_tmp;
		t_tmp = -1 * (q[i] * c_Translation[i]);
		cout << "solvePnP  t" << " i " << i <<"  " << t_tmp.x() <<"  "<< t_tmp.y() <<"  "<< t_tmp.z() << endl;
	}
	*/
	//full BA
	ceres::Problem problem;
	ceres::LocalParameterization* local_parameterization = new ceres::QuaternionParameterization();		
	//cout << " begin full BA " << endl;
	for (int i = 0; i < frame_num; i++)														//遍历窗口中的帧
	{
		//double array for ceres
		c_translation[i][0] = c_Translation[i].x();											//记录窗口中的逆位姿
		c_translation[i][1] = c_Translation[i].y();
		c_translation[i][2] = c_Translation[i].z();
		c_rotation[i][0] = c_Quat[i].w();
		c_rotation[i][1] = c_Quat[i].x();
		c_rotation[i][2] = c_Quat[i].y();
		c_rotation[i][3] = c_Quat[i].z();
		problem.AddParameterBlock(c_rotation[i], 4, local_parameterization);				//添加四元数参数，参数：四元数、优化变量的维数、过参数化限制（四元数模长为1）
		problem.AddParameterBlock(c_translation[i], 3);										//添加位移参数，参数：位移量，参数维度
		if (i == l)																			//若帧是匹配帧，则保持其四元数不变
		{
			problem.SetParameterBlockConstant(c_rotation[i]);
		}
		if (i == l || i == frame_num - 1)													//若帧是匹配帧或最新帧，则保持其位移不变
		{
			problem.SetParameterBlockConstant(c_translation[i]);
		}
	}

	for (int i = 0; i < feature_num; i++)													//遍历sfm中的特征点
	{
		if (sfm_f[i].state != true)															//若该特征点未被三角化则停止本次循环
			continue;
		for (int j = 0; j < int(sfm_f[i].observation.size()); j++)							//遍历该点的观测信息
		{
			int l = sfm_f[i].observation[j].first;											//得到其观测信息的帧号
			ceres::CostFunction* cost_function = ReprojectionError3D::Create(				//依据观测信息构建代价函数
												sfm_f[i].observation[j].second.x(),
												sfm_f[i].observation[j].second.y());

    		problem.AddResidualBlock(cost_function, NULL, c_rotation[l], c_translation[l], 
    								sfm_f[i].position);	 									//将其代价函数、空损失函数、代价函数对应的优化变量、路标点三维坐标传入优化问题
		}

	}
	ceres::Solver::Options options;															//设置非线性优化选项：优化类型、最大求解时间
	options.linear_solver_type = ceres::DENSE_SCHUR;		
	//options.minimizer_progress_to_stdout = true;
	options.max_solver_time_in_seconds = MAX_SOLVER_TIME_IN_SECONDS;
	ceres::Solver::Summary summary;															//优化结果
	ceres::Solve(options, &problem, &summary);												//进行非线性优化
	//std::cout << summary.BriefReport() << "\n";
	if (summary.termination_type == ceres::CONVERGENCE || summary.final_cost < MAX_FINAL_COST)					//若收敛或者总残差小于设置的阈值，则认为优化成功
	{
		//cout << "vision only BA converge" << endl;
	}
	else																					//否则，认为优化失败，返回false表示初始化重构失败
	{
		//cout << "vision only BA not converge " << endl;
		return false;
	}
	for (int i = 0; i < frame_num; i++)														//遍历窗口中的帧
	{
		q[i].w() = c_rotation[i][0]; 														//将优化后的四元数更新到相关变量中
		q[i].x() = c_rotation[i][1]; 
		q[i].y() = c_rotation[i][2]; 
		q[i].z() = c_rotation[i][3]; 
		q[i] = q[i].inverse();																//将四元数求逆：转为该帧相对匹配帧坐标系的旋转
		//cout << "final  q" << " i " << i <<"  " <<q[i].w() << "  " << q[i].vec().transpose() << endl;
	}
	for (int i = 0; i < frame_num; i++)														//遍历窗口中的帧
	{

		T[i] = -1 * (q[i] * Vector3d(c_translation[i][0], c_translation[i][1], c_translation[i][2]));			//得到该帧在匹配帧坐标系的位移量
		//cout << "final  t" << " i " << i <<"  " << T[i](0) <<"  "<< T[i](1) <<"  "<< T[i](2) << endl;
	}
	for (int i = 0; i < (int)sfm_f.size(); i++)												//遍历SFM特征点
	{
		if(sfm_f[i].state)																	//若特征点被三角化
			sfm_tracked_points[sfm_f[i].id] = Vector3d(sfm_f[i].position[0], sfm_f[i].position[1], sfm_f[i].position[2]);		//在对应SFM特征点ID的位置上记录其在匹配帧坐标系中对应路标点的三维坐标
	}
	return true;																			//返回true表示重建成功

}

