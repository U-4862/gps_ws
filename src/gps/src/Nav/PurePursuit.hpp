#pragma once

#include <vector>
#include <algorithm>

#include "Map/map.h"
#include "Chassis/SerialChassis.hpp"


struct Command {
    radar_msg msg {};            // 车体系摇杆量，可直接发串口
    float lateral_err {0.0f};    // 横向偏差 (m)，做偏离保护用
    bool  arrived {false};       // 到终点
};

/// 当前位姿 (x, y, theta)，theta 为弧度
struct State
{
    float x {0.0f};
    float y {0.0f};
    float theta {0.0f};
};

/*
    用于插值
    什么时候插值？

*/
struct Lookahead
{
    Location target{}; // 插入的前视点 
    float s_proj{0};    //  车在折线上的投影弧长
    float s_total{0};   // 前视点弧长
    float lateral_err{0};  //到折线的垂距 vertical  distance 
    float dist_goal{0};
    bool valid{false};   
};  //你


/**
 * @brief 纯追踪 (Pure Pursuit) 路径跟踪器
 *
 * 输入当前位姿、路径点列表和当前线速度，输出跟踪路径所需的角速度 omega。
 * 但 串口全向轮底盘 接受的是 radar_msg 与 编码后的 
 * 【二、报文格式（30 字节，协议不能改，上位机照这个发）】

  偏移     长度   内容
  [0]       1     0xFF                     帧头
  [1..4]    4     x   (float, 小端)        → 底盘 Vx
  [5..8]    4     y   (float, 小端)        → 底盘 Vy
  [9..12]   4     z   (float, 小端)        → 底盘 Wz
  [13..16]  4     translation_distance (float, mm)  现在填 0
  [17..20]  4     high_err             (float, mm)  现在填 0
  [21..24]  4     front_err            (float, mm)  现在填 0
  [25]      1     route_flag                        填 0
  [26]      1     transmit_block_flag               填 0
  [27]      1     error_flag                        填 0（填 1 会点亮车上红灯/触发错误逻辑）
  [28]      1     校验和 = 第 [1]~[27] 字节逐个相加，取低 8 位
  [29]      1     0xFE                     帧尾
  
  因此需要在radar_msg 里赋值 

  现在是测试ver0.1 先写纯函数测试
 */


class PurePursuit
{
public:



    /**
     * @param Ld_min 最小前瞻距离 (m)
     * @param k      速度对前瞻距离的增益 (Ld = max(Ld_min, k * v))
     */  
    explicit PurePursuit(float Ld_min = 0.3f, float k = 1.0f , float Ld_max = 0.9f)
                        : Ld_min_(Ld_min), k_(k) , Ld_max_(Ld_max)  {} //有构造行为就要有函数体



    Command compute(const State& state,
                    const std::vector<Location>& path,
                    float v,
                    float arrive_tol = 0.15f) 
                    const;


    /**
     * @brief 计算跟踪路径所需的角速度  零个调用 暂时只是迁移的遗留问题 cpp 里的实现也不要管
     *
     * @param state 当前位姿
     * @param path  路径点列表 (至少 1 个点)
     * @param v     当前线速度
     * @return 角速度 omega (正=左转)；路径为空或已到达时返回 0
     */
    float computeOmega(const State& state,
                       const std::vector<Location>& path,
                       float v) const;

    /*
        修复用的look_ahead放下面
    */

    //先计算是否插值
    
    
    // 将算Ld封到类方法里   clamp(k*_v , min_ld , max_ld) 
    {
        return std::clamp( k_ * v ,  Ld_min_  , Ld_max_);
    }
 
    //进行差值  (给出插值点)
    static Location insertPoint(const std::vector<Location> & path , float s /*弧长*/);


private:

    struct Lookahead {
        Location target{};
        float s_proj{0.0f}, s_target{0.0f}, s_total{0.0f};
        float lateral_err{0.0f}, dist_goal{0.0f};
        bool  valid{false};
    };

    Lookahead findLookahead(const State& state , const std::vector<Location> & path , float Ld) const;
    float computeLd( float v ) const;

    /* 新增的弧长投影*/
    static bool  projectOnPolyline(const State& s, const std::vector<Location>& path,
                                   std::size_t& seg, float& t, float& lateral);
    static float segmentLength(const Location& a, const Location& b);
    static float polylineLength(const std::vector<Location>& path);
    static void  bodyFrame(const State& s, const Location& target, float& lx, float& ly);

    float Ld_min_;
    float k_;
    float Ld_max_;

};
