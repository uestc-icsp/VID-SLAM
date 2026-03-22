#include "marginalization_factor.h"

void ResidualBlockInfo::Evaluate()                                                          //残差计算函数，计算得到残差大小及对应雅可比矩阵
{
    residuals.resize(cost_function->num_residuals());                                       //得到残差的维度并传给相关属性

    std::vector<int> block_sizes = cost_function->parameter_block_sizes();                  //得到变量参数数组的维度信息（即每个参数块的维度组成的向量）
    raw_jacobians = new double *[block_sizes.size()];                                       //按照变量参数的个数构造参数数组地址数组
    jacobians.resize(block_sizes.size());                                                   //按照变量参数个数调整雅可比向量大小

    for (int i = 0; i < static_cast<int>(block_sizes.size()); i++)                          //遍历变量参数块
    {
        jacobians[i].resize(cost_function->num_residuals(), block_sizes[i]);                //按照残差的维度和变量参数块的维度调整对应雅可比矩阵的维度
        raw_jacobians[i] = jacobians[i].data();                                             //将对应参数的雅可比矩阵的地址传给雅可比数组地址向量元素
        //dim += block_sizes[i] == 7 ? 6 : block_sizes[i];
    }
    cost_function->Evaluate(parameter_blocks.data(), residuals.data(), raw_jacobians);      //利用传入的代价函数对应的参数块和计算残差和雅可比的函数进行残差和雅可比的计算
 
    //std::vector<int> tmp_idx(block_sizes.size());
    //Eigen::MatrixXd tmp(dim, dim);
    //for (int i = 0; i < static_cast<int>(parameter_blocks.size()); i++)
    //{
    //    int size_i = localSize(block_sizes[i]);
    //    Eigen::MatrixXd jacobian_i = jacobians[i].leftCols(size_i);
    //    for (int j = 0, sub_idx = 0; j < static_cast<int>(parameter_blocks.size()); sub_idx += block_sizes[j] == 7 ? 6 : block_sizes[j], j++)
    //    {
    //        int size_j = localSize(block_sizes[j]);
    //        Eigen::MatrixXd jacobian_j = jacobians[j].leftCols(size_j);
    //        tmp_idx[j] = sub_idx;
    //        tmp.block(tmp_idx[i], tmp_idx[j], size_i, size_j) = jacobian_i.transpose() * jacobian_j;
    //    }
    //}
    //Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> saes(tmp);
    //std::cout << saes.eigenvalues() << std::endl;
    //ROS_ASSERT(saes.eigenvalues().minCoeff() >= -1e-6);

    if (loss_function)                                                                      //若损失函数不为空，按照损失函数对残差大小进行放缩
    {
        double residual_scaling_, alpha_sq_norm_;

        double sq_norm, rho[3];

        sq_norm = residuals.squaredNorm();
        loss_function->Evaluate(sq_norm, rho);
        //printf("sq_norm: %f, rho[0]: %f, rho[1]: %f, rho[2]: %f\n", sq_norm, rho[0], rho[1], rho[2]);

        double sqrt_rho1_ = sqrt(rho[1]);

        if ((sq_norm == 0.0) || (rho[2] <= 0.0))
        {
            residual_scaling_ = sqrt_rho1_;
            alpha_sq_norm_ = 0.0;
        }
        else
        {
            const double D = 1.0 + 2.0 * sq_norm * rho[2] / rho[1];
            const double alpha = 1.0 - sqrt(D);
            residual_scaling_ = sqrt_rho1_ / (1 - alpha);
            alpha_sq_norm_ = alpha / sq_norm;
        }

        for (int i = 0; i < static_cast<int>(parameter_blocks.size()); i++)
        {
            jacobians[i] = sqrt_rho1_ * (jacobians[i] - alpha_sq_norm_ * residuals * (residuals.transpose() * jacobians[i]));
        }

        residuals *= residual_scaling_;
    }
}

MarginalizationInfo::~MarginalizationInfo()                                                 //边缘化信息类的析构函数
{
    //ROS_WARN("release marginlizationinfo");
    
    for (auto it = parameter_block_data.begin(); it != parameter_block_data.end(); ++it)    //删除参数块和残差块的信息
        delete[] it->second;

    for (int i = 0; i < (int)factors.size(); i++)
    {

        delete[] factors[i]->raw_jacobians;
        
        delete factors[i]->cost_function;

        delete factors[i];
    }
}

void MarginalizationInfo::addResidualBlockInfo(ResidualBlockInfo *residual_block_info)      //添加残差块信息的函数
{
    factors.emplace_back(residual_block_info);                                              //向相关残差地址容器中插入残差信息地址

    std::vector<double *> &parameter_blocks = residual_block_info->parameter_blocks;                            //得到残差信息的参数块信息的引用
    std::vector<int> parameter_block_sizes = residual_block_info->cost_function->parameter_block_sizes();       //得到残差信息变量的维度

    for (int i = 0; i < static_cast<int>(residual_block_info->parameter_blocks.size()); i++)                    //遍历参数块
    {
        double *addr = parameter_blocks[i];                                                 //得到该参数块的地址
        int size = parameter_block_sizes[i];                                                //得到该参数块的维度
        parameter_block_size[reinterpret_cast<long>(addr)] = size;                          //在参数块的地址及维度索引容器中在对应地址位置上（已转换）插入相关信息
    }

    for (int i = 0; i < static_cast<int>(residual_block_info->drop_set.size()); i++)        //遍历需要边缘化的参数块下标容器
    {
        double *addr = parameter_blocks[residual_block_info->drop_set[i]];                  //得到需要边缘化的参数块的地址
        parameter_block_idx[reinterpret_cast<long>(addr)] = 0;                              //需要边缘化的参数块索引初始化设置为0（即此时只记录需要边缘化参数的地址，暂时不计算具体索引，待所有残差记录完成后再进行具体索引计算）
    }
}

void MarginalizationInfo::preMarginalize()
{
    for (auto it : factors)                                                                 //遍历残差块信息地址容器
    {
        it->Evaluate();                                                                     //求解对应参残差块的残差及雅可比矩阵

        std::vector<int> block_sizes = it->cost_function->parameter_block_sizes();          //得到对应残差块的参数的维度
        for (int i = 0; i < static_cast<int>(block_sizes.size()); i++)                      //遍历该残差块的参数块
        {
            long addr = reinterpret_cast<long>(it->parameter_blocks[i]);                    //得到对应参数块的地址
            int size = block_sizes[i];                                                      //得到对应参数块的维度
            if (parameter_block_data.find(addr) == parameter_block_data.end())              //若在已有参数块地址索引容器中没有找到该参数块
            {
                double *data = new double[size];                                            //新建一个参数块数组指针
                memcpy(data, it->parameter_blocks[i], sizeof(double) * size);               //将对应参数块地址的内容拷贝到新建的数组中
                parameter_block_data[addr] = data;                                          //在已有参数块地址索引容器中添加新建的参数数组地址
            }
        }
    }
}

int MarginalizationInfo::localSize(int size) const                                          //实际参数维度函数
{
    return size == 7 ? 6 : size;
}

int MarginalizationInfo::globalSize(int size) const                                         //传入参数维度（表面维度）函数
{
    return size == 6 ? 7 : size;
}

void* ThreadsConstructA(void* threadsstruct)                                                //线程函数
{
    ThreadsStruct* p = ((ThreadsStruct*)threadsstruct);                                     //得到该线程结构体的指针
    for (auto it : p->sub_factors)                                                          //遍历线程结构体中包含的残差信息
    {
        for (int i = 0; i < static_cast<int>(it->parameter_blocks.size()); i++)             //遍历该残差信息的参数块
        {
            int idx_i = p->parameter_block_idx[reinterpret_cast<long>(it->parameter_blocks[i])];            //得到该参数块在整体矩阵中的索引
            int size_i = p->parameter_block_size[reinterpret_cast<long>(it->parameter_blocks[i])];          //得到该参数的实际维度
            if (size_i == 7)
                size_i = 6;
            Eigen::MatrixXd jacobian_i = it->jacobians[i].leftCols(size_i);                                 //得到该参数对应的雅可比矩阵
            for (int j = i; j < static_cast<int>(it->parameter_blocks.size()); j++)                         //遍历该参数块及该参数后面的参数块
            {
                int idx_j = p->parameter_block_idx[reinterpret_cast<long>(it->parameter_blocks[j])];        //得到该参数块在整体矩阵中的索引
                int size_j = p->parameter_block_size[reinterpret_cast<long>(it->parameter_blocks[j])];      //得到该参数的实际维度
                if (size_j == 7)
                    size_j = 6;
                Eigen::MatrixXd jacobian_j = it->jacobians[j].leftCols(size_j);             //得到该参数对应的雅可比矩阵
                if (i == j)                                                                 //若为H矩阵对角线的元素
                    p->A.block(idx_i, idx_j, size_i, size_j) += jacobian_i.transpose() * jacobian_j;        //更新对角线位置的H矩阵的元素
                else                                                                        //若不为对角线上的元素
                {
                    p->A.block(idx_i, idx_j, size_i, size_j) += jacobian_i.transpose() * jacobian_j;        //计算并更新H矩阵对应位置上的元素
                    p->A.block(idx_j, idx_i, size_j, size_i) = p->A.block(idx_i, idx_j, size_i, size_j).transpose();
                }
            }
            p->b.segment(idx_i, size_i) += jacobian_i.transpose() * it->residuals;          //计算并记录对应位置的系数b
        }
    }
    return threadsstruct;                                                                   //返回线程结构体的指针（结构体中包含了计算完成的H矩阵及b矩阵）
}

void MarginalizationInfo::marginalize()
{
    int pos = 0;
    for (auto &it : parameter_block_idx)                                                    //遍历被边缘化参数块索引数组
    {
        it.second = pos;                                                                    //设置边缘化参数的索引
        pos += localSize(parameter_block_size[it.first]);                                   //计算下一个参数的索引
    }

    m = pos;                                                                                //被边缘化参数维度之和

    for (const auto &it : parameter_block_size)                                             //遍历边缘化参数大小数组
    {
        if (parameter_block_idx.find(it.first) == parameter_block_idx.end())                //若该参数不是被边缘化的参数
        {
            parameter_block_idx[it.first] = pos;                                            //记录其维度索引
            pos += localSize(it.second);                                                    //索引递增
        }
    }

    n = pos - m;                                                                            //未被边缘化的参数的维度和

    //ROS_DEBUG("marginalization, pos: %d, m: %d, n: %d, size: %d", pos, m, n, (int)parameter_block_idx.size());

    TicToc t_summing;                                                                       //开始计时，并按照所有参数的维度之和构造边缘化所需矩阵
    Eigen::MatrixXd A(pos, pos);
    Eigen::VectorXd b(pos);
    A.setZero();
    b.setZero();
    /*
    for (auto it : factors)
    {
        for (int i = 0; i < static_cast<int>(it->parameter_blocks.size()); i++)
        {
            int idx_i = parameter_block_idx[reinterpret_cast<long>(it->parameter_blocks[i])];
            int size_i = localSize(parameter_block_size[reinterpret_cast<long>(it->parameter_blocks[i])]);
            Eigen::MatrixXd jacobian_i = it->jacobians[i].leftCols(size_i);
            for (int j = i; j < static_cast<int>(it->parameter_blocks.size()); j++)
            {
                int idx_j = parameter_block_idx[reinterpret_cast<long>(it->parameter_blocks[j])];
                int size_j = localSize(parameter_block_size[reinterpret_cast<long>(it->parameter_blocks[j])]);
                Eigen::MatrixXd jacobian_j = it->jacobians[j].leftCols(size_j);
                if (i == j)
                    A.block(idx_i, idx_j, size_i, size_j) += jacobian_i.transpose() * jacobian_j;
                else
                {
                    A.block(idx_i, idx_j, size_i, size_j) += jacobian_i.transpose() * jacobian_j;
                    A.block(idx_j, idx_i, size_j, size_i) = A.block(idx_i, idx_j, size_i, size_j).transpose();
                }
            }
            b.segment(idx_i, size_i) += jacobian_i.transpose() * it->residuals;
        }
    }
    ROS_INFO("summing up costs %f ms", t_summing.toc());
    */
    //multi thread


    TicToc t_thread_summing;
    pthread_t tids[NUM_THREADS];                                                            //建立线程ID数组
    ThreadsStruct threadsstruct[NUM_THREADS];                                               //建立线程结构体
    int i = 0;
    for (auto it : factors)                                                                 //遍历边缘化信息中包含的残差信息
    {
        threadsstruct[i].sub_factors.push_back(it);                                         //将残差信息均匀分配到几个线程中
        i++;
        i = i % NUM_THREADS;
    }
    for (int i = 0; i < NUM_THREADS; i++)                                                   //遍历各个线程
    {
        TicToc zero_matrix;
        threadsstruct[i].A = Eigen::MatrixXd::Zero(pos,pos);                                //按整体矩阵大小构建A矩阵和b矩阵
        threadsstruct[i].b = Eigen::VectorXd::Zero(pos);
        threadsstruct[i].parameter_block_size = parameter_block_size;                       //将边缘化信息的参数块大小及索引信息复制给线程
        threadsstruct[i].parameter_block_idx = parameter_block_idx;
        int ret = pthread_create( &tids[i], NULL, ThreadsConstructA ,(void*)&(threadsstruct[i]));           //按照线程函数及参数创建线程
        if (ret != 0)                                                                       //若线程创建失败则打印输出提示信息
        {
            ROS_WARN("pthread_create error");
            ROS_BREAK();
        }
    }
    for( int i = NUM_THREADS - 1; i >= 0; i--)                                              //遍历线程
    {
        pthread_join( tids[i], NULL );                                                      //等待线程结束
        A += threadsstruct[i].A;                                                            //更新H矩阵及b矩阵
        b += threadsstruct[i].b;
    }
    //ROS_DEBUG("thread summing up costs %f ms", t_thread_summing.toc());
    //ROS_INFO("A diff %f , b diff %f ", (A - tmp_A).sum(), (b - tmp_b).sum());


    //TODO
    Eigen::MatrixXd Amm = 0.5 * (A.block(0, 0, m, m) + A.block(0, 0, m, m).transpose());    //计算得到边缘化变量的H矩阵的自伴随矩阵（这里进行1/2操作应该是保证矩阵的实对称）
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> saes(Amm);                               //进行特征值的求解

    //ROS_ASSERT_MSG(saes.eigenvalues().minCoeff() >= -1e-4, "min eigenvalue %f", saes.eigenvalues().minCoeff());

    Eigen::MatrixXd Amm_inv = saes.eigenvectors() * Eigen::VectorXd((saes.eigenvalues().array() > eps).select(saes.eigenvalues().array().inverse(), 0)).asDiagonal() * saes.eigenvectors().transpose();     //计算得到对应自伴随矩阵的逆矩阵
    //printf("error1: %f\n", (Amm * Amm_inv - Eigen::MatrixXd::Identity(m, m)).sum());

    Eigen::VectorXd bmm = b.segment(0, m);                                                  //对H矩阵进行分割，用于边缘化求解最优增量
    Eigen::MatrixXd Amr = A.block(0, m, m, n);
    Eigen::MatrixXd Arm = A.block(m, 0, n, m);
    Eigen::MatrixXd Arr = A.block(m, m, n, n);
    Eigen::VectorXd brr = b.segment(m, n);
    A = Arr - Arm * Amm_inv * Amr;                                                          //计算未被边缘化元素的最优解对应的方程系数：Ax=b
    b = brr - Arm * Amm_inv * bmm;

    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> saes2(A);                                //求解A的逆
    Eigen::VectorXd S = Eigen::VectorXd((saes2.eigenvalues().array() > eps).select(saes2.eigenvalues().array(), 0));                        //得到A矩阵对应的特征值组成的向量
    Eigen::VectorXd S_inv = Eigen::VectorXd((saes2.eigenvalues().array() > eps).select(saes2.eigenvalues().array().inverse(), 0));          //得到A矩阵对应的特征值的逆组成的向量

    Eigen::VectorXd S_sqrt = S.cwiseSqrt();                                                 //求解特征值向量和特征值逆向量各个元素开方后的向量
    Eigen::VectorXd S_inv_sqrt = S_inv.cwiseSqrt();

    linearized_jacobians = S_sqrt.asDiagonal() * saes2.eigenvectors().transpose();          //计算得到此时未被边缘化边缘元素对应的H的等效雅可比矩阵（H=JTJ）
    linearized_residuals = S_inv_sqrt.asDiagonal() * saes2.eigenvectors().transpose() * b;  //计算得到此时未被边缘化边缘元素对应的H的等效残差（e=(JT)-1*b）
    //std::cout << A << std::endl
    //          << std::endl;
    //std::cout << linearized_jacobians << std::endl;
    //printf("error2: %f %f\n", (linearized_jacobians.transpose() * linearized_jacobians - A).sum(),
    //      (linearized_jacobians.transpose() * linearized_residuals - b).sum());
}

std::vector<double *> MarginalizationInfo::getParameterBlocks(std::unordered_map<long, double *> &addr_shift)
{
    std::vector<double *> keep_block_addr;                                                  //下一次优化时边缘化因子优化参数地址容器
    keep_block_size.clear();                                                                //相关属性进行初始化
    keep_block_idx.clear();
    keep_block_data.clear();

    for (const auto &it : parameter_block_idx)                                              //遍历边缘化参数块的地址索引及索引号（按参数具体维度）容器
    {
        if (it.second >= m)                                                                 //若该参数不是被边缘化的参数
        {
            keep_block_size.push_back(parameter_block_size[it.first]);                      //将对应参数的维度大小，索引，参数的拷贝值地址添加到相关属性
            keep_block_idx.push_back(parameter_block_idx[it.first]);
            keep_block_data.push_back(parameter_block_data[it.first]);
            keep_block_addr.push_back(addr_shift[it.first]);                                //将该参数对应的上一帧的对应属性参数地址进行记录（窗口后续滑动后对应的位置前移）
        }
    }
    sum_block_size = std::accumulate(std::begin(keep_block_size), std::end(keep_block_size), 0);            //计算保留的参数的表面维度总和

    return keep_block_addr;                                                                 //返回需要保留的参数地址容器
}

MarginalizationFactor::MarginalizationFactor(MarginalizationInfo* _marginalization_info):marginalization_info(_marginalization_info)        //按边缘化信息构造边缘化因子的函数
{                                                                                           //首先将边缘化信息的地址传给该边缘化因子
    int cnt = 0;                                                                            //边缘化信息参数的参数维度总和
    for (auto it : marginalization_info->keep_block_size)                                   //遍历边缘化信息中的参数块维度容器
    {
        mutable_parameter_block_sizes()->push_back(it);                                     //在边缘化因子的代价函数中记录对应参数的维度
        cnt += it;
    }
    //printf("residual size: %d, %d\n", cnt, n);
    set_num_residuals(marginalization_info->n);                                             //设置残差个数
};

bool MarginalizationFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const          //边缘化因子的代价评估函数
{
    //printf("internal addr,%d, %d\n", (int)parameter_block_sizes().size(), num_residuals());
    //for (int i = 0; i < static_cast<int>(keep_block_size.size()); i++)
    //{
    //    //printf("unsigned %x\n", reinterpret_cast<unsigned long>(parameters[i]));
    //    //printf("signed %x\n", reinterpret_cast<long>(parameters[i]));
    //printf("jacobian %x\n", reinterpret_cast<long>(jacobians));
    //printf("residual %x\n", reinterpret_cast<long>(residuals));
    //}
    int n = marginalization_info->n;                                                        //得到未被边缘化参数的维度之和
    int m = marginalization_info->m;                                                        //被边缘化参数的维度之和
    Eigen::VectorXd dx(n);                                                                  //未被边缘化参数的最优增量
    for (int i = 0; i < static_cast<int>(marginalization_info->keep_block_size.size()); i++)                                //遍历边缘化信息中保留变量参数容器
    {
        int size = marginalization_info->keep_block_size[i];                                //得到对应参数的表面维度大小
        int idx = marginalization_info->keep_block_idx[i] - m;                              //得到其在新H矩阵中的索引
        Eigen::VectorXd x = Eigen::Map<const Eigen::VectorXd>(parameters[i], size);         //得到对应参数的引用
        Eigen::VectorXd x0 = Eigen::Map<const Eigen::VectorXd>(marginalization_info->keep_block_data[i], size);             //得到备份参数的引用
        if (size != 7)                                                                      //若不是位姿参数
            dx.segment(idx, size) = x - x0;                                                 //计算对应的扰动量
        else                                                                                //若是位姿参数
        {
            dx.segment<3>(idx + 0) = x.head<3>() - x0.head<3>();                            //计算得到位移残差
            dx.segment<3>(idx + 3) = 2.0 * Utility::positify(Eigen::Quaterniond(x0(6), x0(3), x0(4), x0(5)).inverse() * Eigen::Quaterniond(x(6), x(3), x(4), x(5))).vec();          //计算得到旋转对应的扰动量
            if (!((Eigen::Quaterniond(x0(6), x0(3), x0(4), x0(5)).inverse() * Eigen::Quaterniond(x(6), x(3), x(4), x(5))).w() >= 0))                                                //若四元数的实部不大于等于0，则换一种计算方式
            {
                dx.segment<3>(idx + 3) = 2.0 * -Utility::positify(Eigen::Quaterniond(x0(6), x0(3), x0(4), x0(5)).inverse() * Eigen::Quaterniond(x(6), x(3), x(4), x(5))).vec();
            }
        }
    }
    Eigen::Map<Eigen::VectorXd>(residuals, n) = marginalization_info->linearized_residuals + marginalization_info->linearized_jacobians * dx;       //计算残差
    if (jacobians)                                                                          //若雅可比矩阵不为空
    {

        for (int i = 0; i < static_cast<int>(marginalization_info->keep_block_size.size()); i++)                                //遍历边缘化信息中保留变量参数容器
        {
            if (jacobians[i])                                                               //若对应雅可比矩阵不为空（即需要优化）
            {
                int size = marginalization_info->keep_block_size[i], local_size = marginalization_info->localSize(size);        //得到对应参数的表面维度大小和实际维度大小
                int idx = marginalization_info->keep_block_idx[i] - m;                      //得到其对应参数在新H矩阵中的索引
                Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> jacobian(jacobians[i], n, size);         //得到对应雅可比矩阵的索引
                jacobian.setZero();                                                         //首先将雅可比矩阵进行初始化
                jacobian.leftCols(local_size) = marginalization_info->linearized_jacobians.middleCols(idx, local_size);         //将边缘化信息计算得到的等效雅可比矩阵对应位置的雅可比矩阵赋值给相关属性
            }
        }
    }
    return true;
}
