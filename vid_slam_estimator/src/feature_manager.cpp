#include "feature_manager.h"

int FeaturePerId::endFrame()                                //某一特征点的最后一个观测窗口帧序号的接口函数
{
    return start_frame + feature_per_frame.size() - 1;
}

FeatureManager::FeatureManager(Matrix3d _Rs[])              //特征点管理器构造函数
    : Rs(_Rs)                                               
{
    for (int i = 0; i < NUM_OF_CAM; i++)                    //将相机相对于IMU的旋转矩阵初始化为单位矩阵
        ric[i].setIdentity();
}

void FeatureManager::setRic(Matrix3d _ric[])                //设置相机与IMU之间的旋转矩阵外参的函数
{
    for (int i = 0; i < NUM_OF_CAM; i++)                    //设置外参
    {
        ric[i] = _ric[i];
    }
}

void FeatureManager::clearState()                           //清除所有特征点的属性的函数
{
    feature.clear();                                        //清除所有特征点信息
}

int FeatureManager::getFeatureCount()                       //管理器稳定有效特征点的个数接口函数
{
    int cnt = 0;
    for (auto &it : feature)                                //遍历管理器中包含的特征点
    {
        it.used_num = it.feature_per_frame.size();          //更新特征点被观测到的次数

        if (it.used_num >= 2 && it.start_frame < WINDOW_SIZE - 2)                       //若该特征点是稳定有效的
        {                                                                               //即在窗口次新帧之前，该特征点就构造了特征匹配对
            cnt++;                                          //特征点个数加一
        }
    }
    return cnt;                                             //返回统计个数
}

int FeatureManager::getVisualConstraintsCount()             //管理器有效视觉约束的个数接口函数
{
    int V_c_num = 0;
    for (auto &it_per_id : feature)                         //遍历管理器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                        //得到该特征点被观测次数

        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))      //若该特征点是不是稳定有效的则切到下一特征点
        {
            continue;
        }

        V_c_num = V_c_num + (it_per_id.used_num - 1);       //若该特征点稳定有效，记录被观测次数到总次数

    }

    return V_c_num;                                         //返回有效视觉约束的个数
}

bool FeatureManager::addFeatureCheckParallax(int frame_count, const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, double td)
{   
    ROS_DEBUG("input feature: %d", (int)image.size());                          //计算打印该帧包含的特征点的数量
    ROS_DEBUG("num of feature: %d", getFeatureCount());                         //计算输出当前管理器中的有效特征点的数量

    double parallax_sum = 0;                                                    //两帧之间的视差总和
    int parallax_num = 0;                                                       //具有视差的特征点数量
    last_track_num = 0;                                                         //该帧与滑动窗口帧共视的路标点的个数
    for (auto &id_pts : image)                                                  //遍历该帧中的每个特征点
    {
        FeaturePerFrame f_per_fra(id_pts.second[0].second, td);                 //得到该特征点在该帧中的观测信息

        int feature_id = id_pts.first;                                          //得到该特征点ID
        auto it = find_if(feature.begin(), feature.end(), [feature_id](const FeaturePerId &it)
                          {
            return it.feature_id == feature_id;
                          });                                                   //在追踪器中查找是否有该特征点

        if (it == feature.end())                                                //若在追踪器中未找到
        {
            feature.push_back(FeaturePerId(feature_id, frame_count));           //在追踪器中添加该特征点ID
            feature.back().feature_per_frame.push_back(f_per_fra);              //在该特征点的观测信息中添加其在该帧中的观测信息
        }
        else if (it->feature_id == feature_id)                                  //若在追踪器中找到
        {
            it->feature_per_frame.push_back(f_per_fra);                         //在对应特征点的帧信息中加入在该帧中的观测信息
            last_track_num++;                                                   //该帧与滑动窗口帧共视的路标点的个数加一
        }
    }

    if (frame_count < 2 || last_track_num < 20)                                 //估计器滑动窗口帧的数量小于2或该帧的共视路标点数量小于20，则返回true认为是关键帧
    {
        //ROS_INFO("track num is smaller than threshold");
        return true;
    }  

    for (auto &it_per_id : feature)                                             //遍历追踪器中的特征点
    {
        if (it_per_id.start_frame <= frame_count - 2 &&                         //若该特征点的起始帧小于等于倒数第三帧，终止帧大于等于倒数第二帧
            it_per_id.start_frame + int(it_per_id.feature_per_frame.size()) - 1 >= frame_count - 1)
        {
            parallax_sum += compensatedParallax2(it_per_id, frame_count);       //累加该特征点ID在观测到其的第三新帧与第二新帧之间视差的函数
            parallax_num++;                                                     //具有视差的特征点数加一（便于后期计算平均视差）
        }
    }

    if (parallax_num == 0)                                                      //若具有视差的特征点数量为0，则必须添加关键帧
    {
        //ROS_INFO("parallax_num is zero");
        return true;
    }
    else
    {
        ROS_DEBUG("parallax_sum: %lf, parallax_num: %d", parallax_sum, parallax_num);           //打印输出总的时差和特征点数
        //ROS_INFO("current parallax: %lf", parallax_sum / parallax_num * AVERAGE_FOCAL_LENGTH);      
        return parallax_sum / parallax_num >= MIN_PARALLAX;                     //计算平均视差并返回是否作为关键帧的判断结果
    }
}

void FeatureManager::debugShow()                                                //调试输出管理器中的特征点的信息
{
    ROS_DEBUG("debug show");
    for (auto &it : feature)                                                    //遍历管理器中的每个特征点
    {
        ROS_ASSERT(it.feature_per_frame.size() != 0);                           //若不满足判断条件则停止并输出信息
        ROS_ASSERT(it.start_frame >= 0);
        ROS_ASSERT(it.used_num >= 0);

        ROS_DEBUG("%d,%d,%d ", it.feature_id, it.used_num, it.start_frame);     //打印输出特征点ID、被观测次数、起始帧ID
        int sum = 0;
        for (auto &j : it.feature_per_frame)                                    //遍历该特征点的观测信息
        {
            ROS_DEBUG("%d,", int(j.is_used));                                   //打印其在该观测帧中的归一相机坐标系的XY轴坐标
            sum += j.is_used;
            printf("(%lf,%lf) ",j.point(0), j.point(1));
        }
        ROS_ASSERT(it.used_num == sum);                                         //检测特征点被观测的次数是否正确
    }
}

vector<pair<Vector3d, Vector3d>> FeatureManager::getCorresponding(int frame_count_l, int frame_count_r)         //得到在滑动窗口中帧号frame_count_l与frame_count_r两帧之间完整追踪到的特征点在这两帧中的归一化相机坐标
{
    vector<pair<Vector3d, Vector3d>> corres;                                    //查询结果
    for (auto &it : feature)                                                    //遍历管理器中的特征点
    {
        if (it.start_frame <= frame_count_l && it.endFrame() >= frame_count_r)  //若特征点在输入的帧的范围中均追踪到
        {
            Vector3d a = Vector3d::Zero(), b = Vector3d::Zero();
            int idx_l = frame_count_l - it.start_frame;                         //计算该特征点的这两帧的观测信息索引
            int idx_r = frame_count_r - it.start_frame;

            a = it.feature_per_frame[idx_l].point;                              //得到特征点在frame_count_l和frame_count_r中的归一化相机坐标

            b = it.feature_per_frame[idx_r].point;
            
            corres.push_back(make_pair(a, b));                                  //记录该特征点在frame_count_l和frame_count_r中的归一化相机坐标
        }
    }
    return corres;                                                              //返回查询结果
}

void FeatureManager::setDepth(const VectorXd &x)                                //通过逆深度向量设置特征点深度的函数
{
    int feature_index = -1;    
    for (auto &it_per_id : feature)                                             //遍历追踪器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                //得到该特征点被观测到的次数
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点不是稳定有效的，则不更新此点
            continue;

        it_per_id.estimated_depth = 1.0 / x(++feature_index);                   //计算该特征点的深度
        //ROS_INFO("feature id %d , start_frame %d, depth %f ", it_per_id->feature_id, it_per_id-> start_frame, it_per_id->estimated_depth);
        if (it_per_id.estimated_depth < 0)                                      //若深度为负，则该特征点设置为求解失败，否则设置为求解成功
        {
            it_per_id.solve_flag = 2;
        }
        else
            it_per_id.solve_flag = 1;
    }
}

void FeatureManager::removeFailures()                                           //管理器移除深度求解失败的特征点函数
{
    for (auto it = feature.begin(), it_next = feature.begin();
         it != feature.end(); it = it_next)                                     //遍历管理器中的特征点
    {
        it_next++;          
        if (it->solve_flag == 2)                                                //若其逆深度求解失败，则在管理器中删除对应的特征点
            feature.erase(it);
    }
}

void FeatureManager::clearDepth(const VectorXd &x)                              //通过逆深度向量初始化特征点深度的函数（顺序是特征管理器中特征点的顺序，且未更新深度标志位）
{
    int feature_index = -1;
    for (auto &it_per_id : feature)                                             //遍历管理器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                //得到该特征点被观测到的次数
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点不是稳定有效的，则不更新此特征点
            continue;
        it_per_id.estimated_depth = 1.0 / x(++feature_index);                   //计算并更新该特征点的深度
    }
}

VectorXd FeatureManager::getDepthVector()                                       //管理器中包含的有效特征点的逆深度接口（顺序是特征管理器中链表中的特征点的顺序）
{
    VectorXd dep_vec(getFeatureCount());                                        //按管理器中有效特征点数量初始化逆深度向量
    int feature_index = -1;
    for (auto &it_per_id : feature)                                             //遍历管理器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                //更新该特征点被观测的次数
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点不是稳定有效的，则不返回其逆深度
            continue;
#if 1
        dep_vec(++feature_index) = 1. / it_per_id.estimated_depth;              //计算并记录该特征点的逆深度
#else
        dep_vec(++feature_index) = it_per_id->estimated_depth;
#endif
    }
    return dep_vec;                                                             //返回特征点逆深度向量
}

void FeatureManager::triangulate(Vector3d Ps[], Vector3d tic[], Matrix3d ric[])             //三角化估计特征点深度的函数
{  
    for (auto &it_per_id : feature)                                             //遍历管理器中的特征点
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();                //更新该特征点被观测的次数
        if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))          //若该特征点不是稳定有效的，则不计算该点
            continue;

        if (it_per_id.estimated_depth > 0)                                      //若该点的深度大于0，则表示为已经三角化过，跳过
            continue;
        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;                   //得到该特征点的起始帧和起始帧的前一帧的索引

        ROS_ASSERT(NUM_OF_CAM == 1);
        Eigen::MatrixXd svd_A(2 * it_per_id.feature_per_frame.size(), 4);       //SVD分解的系数矩阵
        int svd_idx = 0;

        Eigen::Matrix<double, 3, 4> P0;
        Eigen::Vector3d t0 = Ps[imu_i] + Rs[imu_i] * tic[0];                    //得到相机在世界坐标系中的坐标
        Eigen::Matrix3d R0 = Rs[imu_i] * ric[0];                                //得到相机相对世界坐标的旋转矩阵
        P0.leftCols<3>() = Eigen::Matrix3d::Identity();                         //初始化求解的位姿矩阵（R+t）
        P0.rightCols<1>() = Eigen::Vector3d::Zero();

        for (auto &it_per_frame : it_per_id.feature_per_frame)                  //遍历观测到该特征点的帧
        {
            imu_j++;      

            Eigen::Vector3d t1 = Ps[imu_j] + Rs[imu_j] * tic[0];                //计算该相机帧在世界坐标系中的坐标
            Eigen::Matrix3d R1 = Rs[imu_j] * ric[0];                            //计算该相机帧相对世界坐标系中旋转向量
            Eigen::Vector3d t = R0.transpose() * (t1 - t0);                     //计算该帧坐标系在imu_i帧中的相机坐标
            Eigen::Matrix3d R = R0.transpose() * R1;                            //计算该帧相对于imu_i的旋转矩阵
            Eigen::Matrix<double, 3, 4> P;
            P.leftCols<3>() = R.transpose();                                    //imu_i帧坐标系相对该帧坐标系的旋转矩阵
            P.rightCols<1>() = -R.transpose() * t;                              //imu_i帧在该帧坐标系中的坐标
            Eigen::Vector3d f = it_per_frame.point.normalized();                //得到该特征点在该帧中的单位球体坐标
            svd_A.row(svd_idx++) = f[0] * P.row(2) - f[2] * P.row(0);           //该帧带来的特征点世界坐标约束（见三角化原理）
            svd_A.row(svd_idx++) = f[1] * P.row(2) - f[2] * P.row(1);

            if (imu_i == imu_j)
                continue;
        }
        ROS_ASSERT(svd_idx == svd_A.rows());                                    //检查A矩阵的行数是否正确
        Eigen::Vector4d svd_V = Eigen::JacobiSVD<Eigen::MatrixXd>(svd_A, Eigen::ComputeThinV).matrixV().rightCols<1>();         //进行SVD分解
        double svd_method = svd_V[2] / svd_V[3];                                //计算该路标点在imu_i帧坐标系中的深度
        //it_per_id->estimated_depth = -b / A;
        //it_per_id->estimated_depth = svd_V[2] / svd_V[3];

        it_per_id.estimated_depth = svd_method;                                 //更新该点在观测到其的第一帧坐标系中的深度
        //it_per_id->estimated_depth = INIT_DEPTH;

        if (it_per_id.estimated_depth < 0.1)                                    //若深度过小，则设置为预设的初始深度
        {
            it_per_id.estimated_depth = INIT_DEPTH;
        }

    }
}

void FeatureManager::removeOutlier()                                            //移除特征点为外点的函数
{
    ROS_BREAK();                                                                //系统停止
    int i = -1;
    for (auto it = feature.begin(), it_next = feature.begin();                  //遍历管理器中的特征点
         it != feature.end(); it = it_next)
    {
        it_next++;
        i += it->used_num != 0;
        if (it->used_num != 0 && it->is_outlier == true)                        //若特征点被观测的次数不为0且为外点则在管理器中移除
        {
            feature.erase(it);
        }
    }
}

void FeatureManager::removeBackShiftDepth(Eigen::Matrix3d marg_R, Eigen::Vector3d marg_P, Eigen::Matrix3d new_R, Eigen::Vector3d new_P)         //滑出最旧帧的特征点后更新特征点管理器中特征点观测信息的函数
{  
    int out_con_num = 0;                                                        //滑出的特征点总数

    for (auto it = feature.begin(), it_next = feature.begin();
         it != feature.end(); it = it_next)                                     //遍历管理器中的特征点
    {
        it_next++;

        if (it->start_frame != 0)                                               //如果特征点的起始帧不是最旧帧，则起始帧号帧号减一
            it->start_frame--;
        else                                                                    //如果特征点的起始帧是最旧帧
        {
            out_con_num++;
            Eigen::Vector3d uv_i = it->feature_per_frame[0].point;              //得到其在起始帧归一化相机坐标系中的坐标

            if (record_landmark_flag)                                           //若需要记录路标点
            {
                if (it->feature_per_frame.size() == 2)
                {
                    Eigen::Vector3d pt_dep = uv_i * it->estimated_depth;        //得到特征点在其原起始帧中的相机坐标系坐标
                    Eigen::Vector3d landmark_w = marg_R * pt_dep + marg_P;      //计算特征点的世界坐标

                    std::ofstream fout(RECORD_LANDMARK, std::ios::app);         //打开对应文件

                    fout << landmark_w.x() << ","                               //记录路标点的坐标信息
                        << landmark_w.y() << ","
                        << landmark_w.z()<< endl; 

                    fout.close();                                               //关闭记录路标点坐标的文件  
                }
            }
            
            it->feature_per_frame.erase(it->feature_per_frame.begin());         //删除特征点在最旧帧的观测属性
            if (it->feature_per_frame.size() < 2)                               //若删除后该特征点的观测帧的个数小于2，则在管理器中删除该特征点
            {
                feature.erase(it);
                continue;
            }
            else                                                                //若删除最旧帧后特征点的观测帧的个数不小于2
            {
                Eigen::Vector3d pts_i = uv_i * it->estimated_depth;             //得到特征点在其原起始帧中的相机坐标系坐标
                Eigen::Vector3d w_pts_i = marg_R * pts_i + marg_P;              //计算特征点的世界坐标
                Eigen::Vector3d pts_j = new_R.transpose() * (w_pts_i - new_P);  //计算特征点在新起始帧中的相机坐标
                double dep_j = pts_j(2);                                        //特征点在新相机坐标系中的深度
                if (dep_j > 0)                                                  //若深度大于0，则更新特征点的深度，否则设置为初始深度
                    it->estimated_depth = dep_j;
                else
                    it->estimated_depth = INIT_DEPTH;
            }
        }
        // remove tracking-lost feature after marginalize
        /*
        if (it->endFrame() < WINDOW_SIZE - 1)
        {
            feature.erase(it);
        }
        */
    }

    //ROS_INFO("out con num: %d", out_con_num);
}

void FeatureManager::removeBack()                                               //滑出滑动窗口中最旧帧的特征点的函数
{
    for (auto it = feature.begin(), it_next = feature.begin();                  //遍历管理器中的特征点
         it != feature.end(); it = it_next)
    {
        it_next++;

        if (it->start_frame != 0)                                               //如果特征点的起始帧不是最旧帧，则起始帧号帧号减一
            it->start_frame--;
        else                                                                    //如果特征点的起始帧是最旧帧
        {
            it->feature_per_frame.erase(it->feature_per_frame.begin());         //删除特征点在最旧帧的观测属性
            if (it->feature_per_frame.size() == 0)                              //若删除后该特征点最旧帧后没有观测帧，则在管理器中删除本特征点
                feature.erase(it);
        }
    }
}

void FeatureManager::removeFront(int frame_count)                               //在窗口中滑出次新帧特征点的函数（只能在窗口为满时调用）
{
    for (auto it = feature.begin(), it_next = feature.begin(); it != feature.end(); it = it_next)       //遍历管理器中的特征点
    {
        it_next++;

        if (it->start_frame == frame_count)                                     //如果特征点的起始帧是最新帧，则起始帧号变为次新帧
        {
            it->start_frame--;          
        }
        else                                                                    //如果起始帧不是最新帧
        {
            int j = WINDOW_SIZE - 1 - it->start_frame;                          //得到该特征点在次新帧中的观测信息在该特征点对应观测信息容器中的索引
            if (it->endFrame() < frame_count - 1)                               //若特征点的最后观测帧号小于次新帧，则说明次新帧及后面的帧未观测到此特征点，停止本次循环
                continue;
            it->feature_per_frame.erase(it->feature_per_frame.begin() + j);     //删除本特征点在次新帧中的观测信息
            if (it->feature_per_frame.size() == 0)                              //若删除次新帧后特征点的观测信息为空，则删除本特征点
                feature.erase(it);
        }
    }
}

double FeatureManager::compensatedParallax2(const FeaturePerId &it_per_id, int frame_count)     //计算特征点第三新帧与第二新帧之间视差的函数
{
    //check the second last frame is keyframe or not
    //parallax betwwen seconde last frame and third last frame
    const FeaturePerFrame &frame_i = it_per_id.feature_per_frame[frame_count - 2 - it_per_id.start_frame];      //特征点的第三新帧的观测信息
    const FeaturePerFrame &frame_j = it_per_id.feature_per_frame[frame_count - 1 - it_per_id.start_frame];      //特征点的第二新帧的观测信息

    double ans = 0;
    Vector3d p_j = frame_j.point;                                               //特征点在第二新帧的相机坐标系中的坐标

    double u_j = p_j(0);                                                        //特征点的第二新帧中的归一相机坐标
    double v_j = p_j(1);

    Vector3d p_i = frame_i.point;                                               //特征点在第三新帧中的归一相机坐标
    Vector3d p_i_comp;

    //int r_i = frame_count - 2;
    //int r_j = frame_count - 1;
    //p_i_comp = ric[camera_id_j].transpose() * Rs[r_j].transpose() * Rs[r_i] * ric[camera_id_i] * p_i;
    p_i_comp = p_i;
    double dep_i = p_i(2);                                                      //特征点在第三新帧中的深度
    double u_i = p_i(0) / dep_i;                                                //计算在第三新帧中的归一化相机坐标XY值
    double v_i = p_i(1) / dep_i;
    double du = u_i - u_j, dv = v_i - v_j;                                      //计算两帧之间的视差

    double dep_i_comp = p_i_comp(2);            
    double u_i_comp = p_i_comp(0) / dep_i_comp;
    double v_i_comp = p_i_comp(1) / dep_i_comp;
    double du_comp = u_i_comp - u_j, dv_comp = v_i_comp - v_j;

    ans = max(ans, sqrt(min(du * du + dv * dv, du_comp * du_comp + dv_comp * dv_comp)));        

    return ans;                                                                 //返回计算得到的视差
}