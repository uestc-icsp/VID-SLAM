#include "feature_tracker.h"

int FeatureTracker::n_id = 0;               //特征点初始序号设置为 0

bool inBorder(const cv::Point2f &pt)        //判断像素点坐标是否在图像内（1表示在界内，0表示不在界内）
{
    const int BORDER_SIZE = 1;
    int img_x = cvRound(pt.x);              //将单精度浮点数的像素坐标取整
    int img_y = cvRound(pt.y);
    return BORDER_SIZE <= img_x && img_x < COL - BORDER_SIZE && BORDER_SIZE <= img_y && img_y < ROW - BORDER_SIZE;      //判断坐标是否在图像边界内并返回结果
}

void reduceVector(vector<cv::Point2f> &v, vector<uchar> status)         //基于追踪状态去除追踪失败的特征点坐标的函数
{
    int j = 0;          
    for (int i = 0; i < int(v.size()); i++)         //遍历特征点（坐标）
        if (status[i])                              //若追踪成功，则保留对应特征点坐标
            v[j++] = v[i];
    v.resize(j);                                    //调整特征点容器大小（即去除了失效特征点坐标）
}

void reduceVector(vector<int> &v, vector<uchar> status)                 //基于追踪状态去除追踪失败的特征点ID的函数
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)         //遍历特征点（ID）
        if (status[i])                              //若追踪成功，则保留对应特征点ID
            v[j++] = v[i];
    v.resize(j);                                    //调整特征点容器大小（即去除了失效特征点ID）
}


FeatureTracker::FeatureTracker()            //特征点追踪器的空构造函数
{
}

void FeatureTracker::setMask()              //图像特征点掩膜设置函数
{
    if(FISHEYE)                                             //若为鱼眼相机，则得到对应鱼眼掩膜
        mask = fisheye_mask.clone();
    else                                                    //否则掩膜为白色基底
        mask = cv::Mat(ROW, COL, CV_8UC1, cv::Scalar(255));
    

    // prefer to keep features that are tracked for long time
    vector<pair<int, pair<cv::Point2f, int>>> cnt_pts_id;               //特征点信息向量<被追踪到的次数, <像素坐标, 特征点ID>>

    for (unsigned int i = 0; i < forw_pts.size(); i++)                  //遍历光流追踪新帧中的特征点，将对应信息添加到特征点信息向量中
        cnt_pts_id.push_back(make_pair(track_cnt[i], make_pair(forw_pts[i], ids[i])));

    sort(cnt_pts_id.begin(), cnt_pts_id.end(), [](const pair<int, pair<cv::Point2f, int>> &a, const pair<int, pair<cv::Point2f, int>> &b)       
         {return a.first > b.first;});                                  //基于被追踪次数由大到小对特征点进行排序

    forw_pts.clear();                   //清除光流追踪新帧中特征点像素坐标信息
    ids.clear();                        //清除光流追踪新帧中特征点ID信息
    track_cnt.clear();                  //清除光流追踪新帧中特征点被追踪次数信息

    for (auto &it : cnt_pts_id)         //遍历重新排序后的特征点信息
    {
        if (mask.at<uchar>(it.second.first) == 255)                 //若对应特征点位置在掩膜中合法
        {
            forw_pts.push_back(it.second.first);                    //将该特征点加入光流追踪新帧中特征点像素坐标信息向量
            ids.push_back(it.second.second);                        //将该特征点加入光流追踪新帧中特征点ID信息向量
            track_cnt.push_back(it.first);                          //将该特征点加入光流追踪新帧中特征点被追踪次数信息向量
            cv::circle(mask, it.second.first, MIN_DIST, 0, -1);     //在mask中将当前特征点周围半径为MIN_DIST的区域设置为0，后面不再选取该区域内的点（使跟踪点不集中在一个区域上）
        }
    }
}

void FeatureTracker::addPoints()        //在特征点信息容器中添加新提取的特征点
{
    for (auto &p : n_pts)               //遍历新提取的特征点
    {
        forw_pts.push_back(p);          //添加新特征点的像素坐标
        ids.push_back(-1);              //添加新特征点的ID（先预设为-1，后续成功追踪后再进行更新）
        track_cnt.push_back(1);         //添加新特征点被追踪的次数
    }
}

void FeatureTracker::readImage(const cv::Mat &_img, double _cur_time)       //读取图像信息并光流追踪的函数
{
    cv::Mat img;                    //图像矩阵
    TicToc t_r;                     //处理计时器开始计时
    cur_time = _cur_time;           //获取当前图像帧的时间戳

    if (EQUALIZE)                   //若设置了需要进行直方图均衡
    {
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));        //创建直方图均衡器
        TicToc t_c;                                                             //开始计时         
        clahe->apply(_img, img);                                                //进行直方图均衡
        ROS_DEBUG("CLAHE costs: %fms", t_c.toc());                              //打印直方图均衡所耗时间
    }
    else                            //若不需要均衡则直接复制图像
        img = _img;

    if (forw_img.empty())           //若光流追踪旧帧为空
    {
        prev_img = cur_img = forw_img = img;        //则本帧为第一帧，将图像信息复制到上一帧；光流追踪旧帧；光流追踪新帧
    }
    else                            //若光流追踪旧帧不为空（即之前追踪过）
    {
        forw_img = img;             //将本帧图像复制到光流追踪新帧
    }

    forw_pts.clear();               //将光流追踪新帧中的特征点坐标信息清空

    if (cur_pts.size() > 0)         //若追踪器中的含有的特征点数目不为空
    {
        TicToc t_o;                 //开始计时
        vector<uchar> status;       //特征点追踪状态向量
        vector<float> err;          //误差状态向量
        cv::calcOpticalFlowPyrLK(cur_img, forw_img, cur_pts, forw_pts, status, err, cv::Size(21, 21), 3);       //进行LK光流追踪

        for (int i = 0; i < int(forw_pts.size()); i++)          //遍历光流追踪新帧中的特征点
            if (status[i] && !inBorder(forw_pts[i]))            //若对应特征点追踪成功但不在图像范围内，则将对应点的状态置为无效
                status[i] = 0;

        reduceVector(prev_pts, status);         //在最近结束的一次光流追踪特征点中剔除无效特征点
        reduceVector(cur_pts, status);          //在光流追踪旧帧特征点中剔除无效特征点
        reduceVector(forw_pts, status);         //在光流追踪新帧特征点中剔除无效特征点
        reduceVector(ids, status);              //在当前追踪器所含特征点ID集合中剔除无效特征点
        reduceVector(cur_un_pts, status);       //在光流追踪旧帧特征点归一化坐标集合中剔除无效特征点
        reduceVector(track_cnt, status);        //在记录当前包含的特征点被追踪次数的容器中剔除无效特征点
        ROS_DEBUG("temporal optical flow costs: %fms", t_o.toc());          //打印光流追踪所耗时间
    }

    optical_track_success_num = forw_pts.size();        //得到光流成功追踪的特征点的个数

    for (auto &n : track_cnt)                           //将成功追踪的特征点对应的被追踪次数加一
        n++;

    if (PUB_THIS_FRAME)                                 //若需要发布追踪后的特征点信息
    {
        rejectWithF();                                  //通过基础矩阵剔除错误特征点匹配
        ROS_DEBUG("set mask begins");                   //打印信息并开始计时
        TicToc t_m;
        setMask();                                      //掩膜剔除冗余特征点，保证相邻特征点的间距大于设定范围
        ROS_DEBUG("set mask costs %fms", t_m.toc());    //计算并打印设置掩膜的耗时
        ROS_DEBUG("detect feature begins");             //打印信息并开始计时
        TicToc t_t;
        
        int n_max_cnt = MAX_CNT - static_cast<int>(forw_pts.size());        //计算光流追踪新帧中特征点数量与预设值之间的数量缺口
        if (n_max_cnt > 0)                                                  //若被追踪的点数量未达到预设数量
        {
            if(mask.empty())                                                //若掩膜为空则打印信息
                cout << "mask is empty " << endl;
            if (mask.type() != CV_8UC1)                                     //检测掩膜格式信息
                cout << "mask type wrong " << endl;
            if (mask.size() != forw_img.size())                             //检测掩膜大小是否和图像大小相同
                cout << "wrong size " << endl;
            cv::goodFeaturesToTrack(forw_img, n_pts, MAX_CNT - forw_pts.size(), 0.01, MIN_DIST, mask);      //在光流追踪新帧中提取对应缺口数量的新特征点
        }
        else                                                                //若新帧成功追踪的特征点数量满足达到门限
            n_pts.clear();                                                  //记录新特征点坐标的容器清空
        
        ROS_DEBUG("detect feature costs: %fms", t_t.toc());                 //计算并打印检测新特征点耗时

        ROS_DEBUG("add feature begins");                                    //打印添加新特征点的提示信息
        TicToc t_a;                                        
        addPoints();                                                        //将新特征点对应信息添加进对应的容器中
        ROS_DEBUG("selectFeature costs: %fms", t_a.toc());                  //打印输出添加新特征点的耗时
    }

    prev_img = cur_img;                 //更新最近一次光流追踪时新帧图像
    prev_pts = cur_pts;                 //更新最近一次光流追踪时新帧中包含的特征点像素坐标信息
    prev_un_pts = cur_un_pts;           //更新最近一次光流追踪时新帧中包含的特征点归一坐标信息
    cur_img = forw_img;                 //更新下一次光流追踪时旧帧图像
    cur_pts = forw_pts;                 //更新下一次光流追踪时旧帧中包含的特征点像素坐标信息
    undistortedPoints();                //计算并更新下一次光流追踪时旧帧包含特征点对应的归一相机坐标信息
    prev_time = cur_time;               //更新最近一次光流追踪时新帧的时间戳
}

void FeatureTracker::rejectWithF()          //利用基础矩阵剔除错误特征点匹配的函数
{
    if (forw_pts.size() >= 8)               //特征点对数不小于8对才能通过基础矩阵剔除外点
    {
        ROS_DEBUG("FM ransac begins");      //开始RANSAC算法剔除错误匹配并开始计时
        TicToc t_f;         
        vector<cv::Point2f> un_cur_pts(cur_pts.size()), un_forw_pts(forw_pts.size());           //光流追踪新旧两帧中特征点的归一化像素坐标向量
        for (unsigned int i = 0; i < cur_pts.size(); i++)                                       //遍历光流追踪新旧两帧中包含的特征点
        {
            Eigen::Vector3d tmp_p;                                                              //逆投影得到特征点对应路标点在相机坐标系中的三维坐标
            m_camera->liftProjective(Eigen::Vector2d(cur_pts[i].x, cur_pts[i].y), tmp_p);       //基于相机模型和特征点坐标，逆投影得到旧帧特征点对应路标点在相机坐标系中的坐标
            tmp_p.x() = FOCAL_LENGTH_X * tmp_p.x() / tmp_p.z() + COL / 2.0;                     //转为归一化像素坐标
            tmp_p.y() = FOCAL_LENGTH_Y * tmp_p.y() / tmp_p.z() + ROW / 2.0;
            un_cur_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());                                  //记录归一化像素坐标

            m_camera->liftProjective(Eigen::Vector2d(forw_pts[i].x, forw_pts[i].y), tmp_p);     //基于相机模型和特征点坐标，逆投影得到新帧特征点对应路标点在相机坐标系中的坐标  
            tmp_p.x() = FOCAL_LENGTH_X * tmp_p.x() / tmp_p.z() + COL / 2.0;                     //转为归一化像素坐标
            tmp_p.y() = FOCAL_LENGTH_Y * tmp_p.y() / tmp_p.z() + ROW / 2.0;
            un_forw_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());                                 //记录归一化像素坐标
        }

        vector<uchar> status;                                                                           //RANSAC剔除外点后各匹配的状态标志位向量
        cv::findFundamentalMat(un_cur_pts, un_forw_pts, cv::FM_RANSAC, F_THRESHOLD, 0.99, status);      //调用cv::findFundamentalMat对un_cur_pts和un_forw_pts计算基础矩阵并进行外点剔除
        int size_a = cur_pts.size();                                                                    //剔除前特征点匹配的个数
        reduceVector(prev_pts, status);         //在最近结束的一次光流追踪特征点中剔除无效特征点
        reduceVector(cur_pts, status);          //在光流追踪旧帧特征点中剔除无效特征点
        reduceVector(forw_pts, status);         //在光流追踪新帧特征点中剔除无效特征点
        reduceVector(cur_un_pts, status);       //在光流追踪旧帧特征点归一化坐标集合中剔除无效特征点
        reduceVector(ids, status);              //在当前追踪器所含特征点ID集合中剔除无效特征点
        reduceVector(track_cnt, status);        //在记录当前包含的特征点被追踪次数的容器中剔除无效特征点
        ROS_DEBUG("FM ransac: %d -> %lu: %f", size_a, forw_pts.size(), 1.0 * forw_pts.size() / size_a);     //打印输出基于基础矩阵剔除前后特征点数量变化及比例
        ROS_DEBUG("FM ransac costs: %fms", t_f.toc());                                                      //打印RANSAC剔除的耗时
    }
}

bool FeatureTracker::updateID(unsigned int i)       //为新特征点分配ID的函数
{
    if (i < ids.size())                             //判断是否更新完毕
    {
        if (ids[i] == -1)                           //若对应位置的特征点是新特征点，则分配ID
            ids[i] = n_id++;
        return true;                                //返回ture表示更新成功
    }
    else                                            //返回false表示更新完毕
        return false;
}

void FeatureTracker::readIntrinsicParameter(const string &calib_file)                   //读取相机内参的函数
{
    ROS_INFO("reading paramerter of camera %s", calib_file.c_str());                    //打印读取相机内参的提示信息
    m_camera = CameraFactory::instance()->generateCameraFromYamlFile(calib_file);       //读取相机内参
}

void FeatureTracker::showUndistortion(const string &name)                           //显示去畸变后图像的函数
{
    cv::Mat undistortedImg(ROW + 600, COL + 600, CV_8UC1, cv::Scalar(0));           //畸变矫正后的图像
    vector<Eigen::Vector2d> distortedp, undistortedp;                               //原像素点的像素坐标、矫正后的归一化相机的坐标
    for (int i = 0; i < COL; i++)                                                   //遍历原图像的像素点
        for (int j = 0; j < ROW; j++)
        {
            Eigen::Vector2d a(i, j);                                                //原像素点坐标
            Eigen::Vector3d b;                                                      //逆投影点的三维坐标
            m_camera->liftProjective(a, b);                                         //根据相机模型得到逆投影点的三维坐标
            distortedp.push_back(a);                                                //记录像素点原始坐标
            undistortedp.push_back(Eigen::Vector2d(b.x() / b.z(), b.y() / b.z()));  //计算并记录去畸变后像素点对应的归一化相机坐标
            //printf("%f,%f->%f,%f,%f\n)\n", a.x(), a.y(), b.x(), b.y(), b.z());
        }

    for (int i = 0; i < int(undistortedp.size()); i++)      //遍历去畸变后的像素点
    {
        cv::Mat pp(3, 1, CV_32FC1);
        pp.at<float>(0, 0) = undistortedp[i].x() * FOCAL_LENGTH_X + COL / 2;      //计算去畸后的像素坐标
        pp.at<float>(1, 0) = undistortedp[i].y() * FOCAL_LENGTH_Y + ROW / 2;
        pp.at<float>(2, 0) = 1.0;
        //cout << trackerData[0].K << endl;
        //printf("%lf %lf\n", p.at<float>(1, 0), p.at<float>(0, 0));
        //printf("%lf %lf\n", pp.at<float>(1, 0), pp.at<float>(0, 0));
        if (pp.at<float>(1, 0) + 300 >= 0 && pp.at<float>(1, 0) + 300 < ROW + 600 && pp.at<float>(0, 0) + 300 >= 0 && pp.at<float>(0, 0) + 300 < COL + 600)     //若去畸变后的像素坐标在去畸图像的坐标范围中
        {
            undistortedImg.at<uchar>(pp.at<float>(1, 0) + 300, pp.at<float>(0, 0) + 300) = cur_img.at<uchar>(distortedp[i].y(), distortedp[i].x());             //将对应像素信息映射到去畸图像中
        }
        else
        {
            //ROS_ERROR("(%f %f) -> (%f %f)", distortedp[i].y, distortedp[i].x, pp.at<float>(1, 0), pp.at<float>(0, 0));
        }
    }
    cv::imshow(name, undistortedImg);                               //打印输出去畸后的图像并等待键盘输入以进行下一步操作
    cv::waitKey(0);
}

void FeatureTracker::undistortedPoints()        //计算下一次光流追踪时旧帧包含特征点对应的归一相机坐标信息的函数
{
    cur_un_pts.clear();                                             //清空下一次光流追踪时旧帧包含特征点的归一相机坐标信息容器
    cur_un_pts_map.clear();                                         //清空下一次光流追踪时旧帧包含特征点的归一相机坐标索引信息容器<特征点ID，特征点归一相机坐标>   
    //cv::undistortPoints(cur_pts, un_pts, K, cv::Mat());
    for (unsigned int i = 0; i < cur_pts.size(); i++)               //遍历下一次光流追踪时旧帧包含特征点
    {
        Eigen::Vector2d a(cur_pts[i].x, cur_pts[i].y);              //得到特征点像素坐标
        Eigen::Vector3d b;                                          //逆投影得到的路标点在相机坐标系中的三维坐标
        m_camera->liftProjective(a, b);                             //进行逆投影
        cur_un_pts.push_back(cv::Point2f(b.x() / b.z(), b.y() / b.z()));                            //记录该特征点的归一相机坐标
        cur_un_pts_map.insert(make_pair(ids[i], cv::Point2f(b.x() / b.z(), b.y() / b.z())));        //记录该特征点ID和归一相机坐标
        //printf("cur pts id %d %f %f", ids[i], cur_un_pts[i].x, cur_un_pts[i].y);
    }
    // caculate points velocity
    if (!prev_un_pts_map.empty())                                   //若上一次光流追踪时新帧包含特征点的归一相机坐标索引信息容器不为空
    {
        double dt = cur_time - prev_time;                           //计算前后两帧的时间差
        pts_velocity.clear();                                       //清空特征点像素速度容器
        for (unsigned int i = 0; i < cur_un_pts.size(); i++)        //遍历下一次光流追踪时旧帧包含特征点
        {
            if (ids[i] != -1)                                       //若对应特征点不是新添加的特征点（即在上一帧中已经观察到了）
            {
                std::map<int, cv::Point2f>::iterator it;        
                it = prev_un_pts_map.find(ids[i]);                  //在上一次光流追踪时新帧包含特征点的归一相机坐标索引信息容器中找到对应特征点ID的地址
                if (it != prev_un_pts_map.end())                    //若成功找到
                {
                    double v_x = (cur_un_pts[i].x - it->second.x) / dt;     //计算对应特征点速度及更新对应像素速度
                    double v_y = (cur_un_pts[i].y - it->second.y) / dt;
                    pts_velocity.push_back(cv::Point2f(v_x, v_y));
                }
                else                                                //若没有找到对应特征点ID的信息，则将特征点的速度置为0
                    pts_velocity.push_back(cv::Point2f(0, 0));
            }
            else                                                    //若该特征点是新添加的特征点，则将特征点的速度置为0（因为只观测到一次，没有相对位移）
            {
                pts_velocity.push_back(cv::Point2f(0, 0));
            }
        }
    }
    else                                                            //若上一次光流追踪时新帧包含特征点的归一相机坐标索引信息容器不为空，即本帧为第一帧
    {
        for (unsigned int i = 0; i < cur_pts.size(); i++)           //遍历下一次光流追踪时旧帧包含特征点
        {
            pts_velocity.push_back(cv::Point2f(0, 0));              //将特征点的速度置为0（因为这是第一帧，没有相对位移）
        }
    }
    prev_un_pts_map = cur_un_pts_map;                               //更新上一次光流追踪时新帧包含特征点的归一相机坐标索引信息容器
}


void FeatureTracker::RecordTrackNum(const sensor_msgs::ImageConstPtr &img_msg,int tracked_num)          //记录光流成功追踪的特征点个数（调试时使用）
{
    std::ofstream fout(OPTICAL_TRACK_SUCCESS_NUM_PATH, std::ios::app);                                  //打开对应输出文件
        fout.setf(ios::fixed, ios::floatfield);                                                         //设置输出格式
        fout.precision(0);                                                                              //固定0位小数点（即不要小数点）
        fout << img_msg->header.stamp.toSec() * 1e9 << ",";                                             //记录图像帧时间戳
        fout << img_msg->header.seq  << ","                                                             //记录图像帧ID
             << tracked_num <<","<< endl;                                                               //记录该帧与特征点管理器共有的特征点的个数（即成功连续追踪的特征点个数）
    fout.close();                                                                                       //关闭输出文件
}