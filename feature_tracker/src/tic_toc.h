#pragma once

#include <ctime>
#include <cstdlib>
#include <chrono>

class TicToc      //计时器
{
  public:
    TicToc()
    {
        tic();
    }

    void tic()      //记录开始时间（单位/秒）
    {
        start = std::chrono::system_clock::now();
    }

    double toc()    //记录结束时间并计算耗时
    {
        end = std::chrono::system_clock::now();
        std::chrono::duration<double> elapsed_seconds = end - start;
        return elapsed_seconds.count() * 1000;        //返回耗时（单位/毫秒）
    }

  private:
    std::chrono::time_point<std::chrono::system_clock> start, end;      //计时器记录的开始与结束时间
};
