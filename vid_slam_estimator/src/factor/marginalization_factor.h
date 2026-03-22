#pragma once

#include <ros/ros.h>
#include <ros/console.h>
#include <cstdlib>
#include <pthread.h>
#include <ceres/ceres.h>
#include <unordered_map>

#include "../utility/utility.h"
#include "../utility/tic_toc.h"

const int NUM_THREADS = 4;                                                                  //线程数量

struct ResidualBlockInfo                                                                    //残差块信息类
{
    ResidualBlockInfo(ceres::CostFunction *_cost_function, ceres::LossFunction *_loss_function, std::vector<double *> _parameter_blocks, std::vector<int> _drop_set)
        : cost_function(_cost_function), loss_function(_loss_function), parameter_blocks(_parameter_blocks), drop_set(_drop_set) {}

    void Evaluate();                                                                        //残差计算函数，计算得到残差大小及对应雅可比矩阵

    ceres::CostFunction *cost_function;                                                     //代价函数地址
    ceres::LossFunction *loss_function;                                                     //损失函数
    std::vector<double *> parameter_blocks;                                                 //参数块地址
    std::vector<int> drop_set;                                                              //残差中参数块中需要边缘化的索引下标（对应残差块中变量参数的索引）

    double **raw_jacobians;                                                                 //该残差对应的雅可比矩阵的地址（传入代价函数的评估函数的雅可比地址）
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> jacobians;      //该残差对应的雅可比矩阵的地址（中间过渡作用）
    Eigen::VectorXd residuals;                                                              //残差向量

    int localSize(int size)
    {
        return size == 7 ? 6 : size;
    }
};

struct ThreadsStruct                                                                        //边缘化线程结构体
{
    std::vector<ResidualBlockInfo *> sub_factors;                                           //线程结构体包含的残差信息地址
    Eigen::MatrixXd A;                                                                      //矩阵A和b属性（边缘化对应的矩阵）
    Eigen::VectorXd b;
    std::unordered_map<long, int> parameter_block_size; //global size                       //包含的参数块地址及（表面）维度大小
    std::unordered_map<long, int> parameter_block_idx; //local size                         //包含的参数块在整体矩阵中的索引（按实际优化变量维度大小）
};

class MarginalizationInfo                                                                   //边缘化信息类
{
  public:
    ~MarginalizationInfo();                                                                 //边缘化信息类的析构函数
    int localSize(int size) const;                                                          //实际参数维度函数
    int globalSize(int size) const;                                                         //传入参数维度（表面维度）函数
    void addResidualBlockInfo(ResidualBlockInfo *residual_block_info);                      //添加残差块信息的函数
    void preMarginalize();                                                                  //更新边缘化信息中的残差块的残差以及雅可比矩阵，同时更新parameter_block_data容器中包含的参数块信息（即备份边缘化前的参数变量）
    void marginalize();                                                                     //边缘化函数：求解未被边缘化元素在边缘化约束下的等效雅可比矩阵和等效残差
    std::vector<double *> getParameterBlocks(std::unordered_map<long, double *> &addr_shift);           //计算需要保留的参数地址的函数（下一次边缘化的变量参数）

    std::vector<ResidualBlockInfo *> factors;                                               //存储残差块信息地址向量
    int m, n;                                                                               //被边缘化参数的维度之和；未被边缘化参数的维度之和
    std::unordered_map<long, int> parameter_block_size; //global size                       //参数块的地址索引及（表面）维度容器
    int sum_block_size;                                                                     //未被边缘化参数的表面维度总和
    std::unordered_map<long, int> parameter_block_idx; //local size                         //边缘化参数块的地址索引及在H矩阵中的索引号（按参数具体维度）容器
    std::unordered_map<long, double *> parameter_block_data;                                //边缘化信息中包含的所有参数块地址（已转换）及其拷贝数据数组指针

    std::vector<int> keep_block_size; //global size                                         //保留参数（未被边缘化）的参数维度（表面维度）
    std::vector<int> keep_block_idx;  //local size                                          //保留参数（未被边缘化）的参数在H矩阵中的索引（实际维度）
    std::vector<double *> keep_block_data;                                                  //保留参数（未被边缘化）的参数在的拷贝数据的地址容器

    Eigen::MatrixXd linearized_jacobians;                                                   //未被边缘化边缘元素对应的H的等效雅可比矩阵（H=JTJ）
    Eigen::VectorXd linearized_residuals;                                                   //未被边缘化边缘元素对应的H的等效残差（e=(JT)-1*b）
    const double eps = 1e-8;                                                                //数值稳定性门限

};

class MarginalizationFactor : public ceres::CostFunction                                    //非线性优化阶段边缘化信息因子
{
  public:
    MarginalizationFactor(MarginalizationInfo* _marginalization_info);                      //边缘化因子的构造函数
    virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const;        //边缘化因子的代价评估函数

    MarginalizationInfo* marginalization_info;                                              //该边缘化因子对应的边缘化信息类的地址
};
