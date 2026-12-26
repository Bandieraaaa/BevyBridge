#pragma once

#include <cstdint>
#include <vector>

namespace BevySim
{

// 相机内参（与仿真器一致，无畸变）。
struct CameraCalibration
{
  uint32_t width{1440};
  uint32_t height{1080};
  double fx{2328.32};
  double fy{2328.32};
  double cx{720.0};
  double cy{540.0};
  double distortion[5]{0.0, 0.0, 0.0, 0.0, 0.0};
};

// 一帧彩色图像（RGB8，连续排布，长度 = width * height * 3）。
struct CameraFrame
{
  uint64_t seq{0};
  uint64_t timestamp_ns{0};
  uint32_t width{0};
  uint32_t height{0};
  CameraCalibration calibration{};
  std::vector<uint8_t> rgb;
};

using CameraFramePtr = const CameraFrame*;

// 同步的云台惯导数据（坐标系：x 前、y 左、z 上）。
struct ImuData
{
  uint64_t frame_seq{0};
  uint64_t timestamp_ns{0};
  float quat_wxyz[4]{1.0f, 0.0f, 0.0f, 0.0f};
  float gyro_radps[3]{0.0f, 0.0f, 0.0f};
  float accl_mps2[3]{0.0f, 0.0f, 9.81f};
};

// 云台控制与开火指令
// （坐标系：x 前、y 左、z 上；yaw 左转为正，pitch 抬头为负、低头为正）。
struct GimbalCommand
{
  float yaw_deg{0.0f};
  float pitch_deg{0.0f};
  bool tracking{false};     // true 表示目标有效、驱动云台；false 表示无目标、停止跟踪
  uint8_t fire_advice{0};   // 1 请求开火，0 保持停火
  float yaw_vel_radps{0.0f};
  float pitch_vel_radps{0.0f};
};

// 裁判与发射机构状态摘要（目标默认蓝方 2 号工程车）。
struct RefereeState
{
  uint64_t timestamp_ns{0};
  float bullet_speed_mps{22.0f};
  float current_heat{0.0f};
  float heat_limit{240.0f};
  float cooling_rate{40.0f};
  uint8_t can_fire{0};
  uint32_t shot_count{0};
  uint8_t target_color{1};   // 0 红方，1 蓝方
  uint8_t target_number{2};  // 目标装甲板数字
};

}  // namespace BevySim
