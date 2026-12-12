#pragma once

#include <cstdlib>

#include <vector>
#include <cstddef>

#include "Map/map.h"
#include "Chassis/SerialChassis.hpp"


struct Command {
    radar_msg msg {};            // 车体系摇杆量，可直接发串口
    float lateral_err {0.0f};    // 横向偏差 (m)，做偏离保护用
    bool  arrived {false};       // 到终点
};



// /*
//     用于插值
//     什么时候插值？

// */
// struct Lookahead
// {s
//     Location target{}; // 插入的前视点 
//     float s_proj{0};    //  车在折线上的投影弧长
//     float s_total{0};   // 前视点弧长
//     float lateral_err{0};  //到折线的垂距 vertical  distance 
//     float dist_goal{0};
//     bool valid{false};   
// };  //你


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
  
  因此需要在radar_msg 里赋值 0.15

  现在是测试ver0.1 先写纯函数测试
 */


class PurePursuit
{
public:
    /// 当前位姿 (x, y, theta)，theta 为弧度
    struct State
    {
        float x {0.0f};
        float y {0.0f};
        float theta {0.0f};
    };


    /**
     * @param Ld_min 最小前瞻距离 (m)
     * @param k      速度对前瞻距离的增益 (Ld = max(Ld_min, k * v))
     */  
    explicit PurePursuit(float Ld_min = 0.3f, float k = 1.0f , float Ld_max = 0.9f)
                        : Ld_min_(Ld_min), k_(k), Ld_max_(Ld_max < Ld_min ? Ld_min : Ld_max)
    {
        // 坐标系偏角注入（不改代码就能适配不同装配）：
        //   实测「底盘 +x 摇杆 → 世界系方向」用 scripts/axis-probe.py，结果约 +162°，
        //   也就是激光/IMU 相对机头装反了约 180°，导航必须把世界系速度反向旋转才对得上。
        //   2026-12-05 复现：不注入时车会朝目标反方向走，横向误差一路涨过 0.35 m，
        //   Gps_node.cpp 把摇杆量 ×0.3 → 落到死区 10.9 以下 → 车停住（表现像"链路不通"）。
        //   不设环境变量时 frame_delta_ 保持 0，行为与旧版完全一致。
        constexpr float kPi = 3.14159265358979323846f;
        if (const char* rad = std::getenv("GPS_FRAME_DELTA_RAD")) {
            frame_delta_ = static_cast<float>(std::atof(rad));
        }
        if (const char* deg = std::getenv("GPS_FRAME_DELTA_DEG")) {
            frame_delta_ = static_cast<float>(std::atof(deg)) * kPi / 180.0f;
        }
        // 装反的激光/IMU 让「底盘 +x 在世界系里的朝向」= 当前 odom 偏航 + 装配偏角。
        // 车一走就转，偏角不跟随机头就会越跑越歪，所以给个开关：
        //   GPS_FRAME_DELTA_FROM_YAW=1 → compute() 里 delta = frame_delta_ + state.theta
        if (const char* y = std::getenv("GPS_FRAME_DELTA_FROM_YAW")) {
            delta_follows_yaw_ = (std::atoi(y) != 0);
        }
    }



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

    float Ld_min_;
    float k_;
    float Ld_max_;
    // 底盘世界系相对 odom 世界系的偏航偏移（弧度）。
    // 默认 0（恒等，行为与旧版完全一致）。
    // 由外部调用 setFrameDelta() 注入实测标定值。
    float frame_delta_ = 0.0f;
    // true 时 delta = frame_delta_ + state.theta（机头一转偏角跟着转）。
    bool  delta_follows_yaw_ = false;

public:
    void setFrameDelta(float delta_rad) { frame_delta_ = delta_rad; }
    float frameDelta() const { return frame_delta_; }
};
