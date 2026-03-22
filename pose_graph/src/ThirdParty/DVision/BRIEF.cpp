/**
 * File: BRIEF.cpp
 * Author: Dorian Galvez
 * Date: September 2010
 * Description: implementation of BRIEF (Binary Robust Independent 
 *   Elementary Features) descriptor by 
 *   Michael Calonder, Vincent Lepetitand Pascal Fua
 *   + close binary tests (by Dorian Galvez-Lopez)
 * License: see the LICENSE.txt file
 *
 */

#include "BRIEF.h"
#include "../DUtils/DUtils.h"
#include <boost/dynamic_bitset.hpp>
#include <vector>

using namespace std;
using namespace DVision;

// ----------------------------------------------------------------------------

BRIEF::BRIEF(int nbits, int patch_size, Type type):
  m_bit_length(nbits), m_patch_size(patch_size), m_type(type)
{
  assert(patch_size > 1);
  assert(nbits > 0);
  generateTestPoints();
}

// ----------------------------------------------------------------------------

BRIEF::~BRIEF()
{
}

// ---------------------------------------------------------------------------

void BRIEF::compute(const cv::Mat &image,         //计算图像描述子的函数
    const std::vector<cv::KeyPoint> &points,
    vector<bitset> &descriptors,
    bool treat_image) const
{
  const float sigma = 2.f;
  const cv::Size ksize(9, 9);
  
  cv::Mat im;
  if(treat_image)       //若需要转换图像格式
  {
    cv::Mat aux;
    if(image.depth() == 3)        //若传入图像是RGB格式
    {
      cv::cvtColor(image, aux, CV_RGB2GRAY);        //将图像转为灰度图
    }
    else      //若不为
    {
      aux = image;      //获取图像
    }

    cv::GaussianBlur(aux, im, ksize, sigma, sigma);     //将灰度图像进行高斯模糊
    
  }
  else      //若不需转换图像格式
  {
    im = image;     //获取图像
  }
  
  assert(im.type() == CV_8UC1);       //检查图像格式和是否连续
  assert(im.isContinuous());
  
  // use im now
  const int W = im.cols;      //得到图像的行列数
  const int H = im.rows;
  
  descriptors.resize(points.size());          //按照传入的角点数调整描述子向量大小
  std::vector<bitset>::iterator dit;      //得到描述子向量的指针

  std::vector<cv::KeyPoint>::const_iterator kit;      //角点指针
  
  int x1, y1, x2, y2;
  
  dit = descriptors.begin();        //描述子向量第一个元素地址
  for(kit = points.begin(); kit != points.end(); ++kit, ++dit)      //遍历角点向量
  {
    dit->resize(m_bit_length);        //调整描述子的长度并进行重置
    dit->reset();

    for(unsigned int i = 0; i < m_x1.size(); ++i)       //遍历预先设定的模式坐标
    {
      x1 = (int)(kit->pt.x + m_x1[i]);      //计算两个比较点的图像坐标
      y1 = (int)(kit->pt.y + m_y1[i]);
      x2 = (int)(kit->pt.x + m_x2[i]);
      y2 = (int)(kit->pt.y + m_y2[i]);
      
      if(x1 >= 0 && x1 < W && y1 >= 0 && y1 < H 
        && x2 >= 0 && x2 < W && y2 >= 0 && y2 < H)      //若两个比较点均在图像范围内
      {
        if( im.ptr<unsigned char>(y1)[x1] < im.ptr<unsigned char>(y2)[x2] )     //若第一个比较点的值小于第二个点的值
        {
          dit->set(i);      //在对应描述位置上将0置为1
        }        
      } // if (x,y)_1 and (x,y)_2 are in the image
            
    } // for each (x,y)
  } // for each keypoint
}

// ---------------------------------------------------------------------------

void BRIEF::generateTestPoints()
{  
  m_x1.resize(m_bit_length);
  m_y1.resize(m_bit_length);
  m_x2.resize(m_bit_length);
  m_y2.resize(m_bit_length);

  const float g_mean = 0.f;
  const float g_sigma = 0.2f * (float)m_patch_size;
  const float c_sigma = 0.08f * (float)m_patch_size;
  
  float sigma2;
  if(m_type == RANDOM)
    sigma2 = g_sigma;
  else
    sigma2 = c_sigma;
  
  const int max_v = m_patch_size / 2;
  
  DUtils::Random::SeedRandOnce();
  
  for(int i = 0; i < m_bit_length; ++i)
  {
    int x1, y1, x2, y2;
    
    do
    {
      x1 = DUtils::Random::RandomGaussianValue(g_mean, g_sigma);
    } while( x1 > max_v || x1 < -max_v);
    
    do
    {
      y1 = DUtils::Random::RandomGaussianValue(g_mean, g_sigma);
    } while( y1 > max_v || y1 < -max_v);
    
    float meanx, meany;
    if(m_type == RANDOM)
      meanx = meany = g_mean;
    else
    {
      meanx = x1;
      meany = y1;
    }
    
    do
    {
      x2 = DUtils::Random::RandomGaussianValue(meanx, sigma2);
    } while( x2 > max_v || x2 < -max_v);
    
    do
    {
      y2 = DUtils::Random::RandomGaussianValue(meany, sigma2);
    } while( y2 > max_v || y2 < -max_v);
    
    m_x1[i] = x1;
    m_y1[i] = y1;
    m_x2[i] = x2;
    m_y2[i] = y2;
  }

}

// ----------------------------------------------------------------------------


