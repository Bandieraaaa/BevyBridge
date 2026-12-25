#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Bevy 仿真器共享内存桥接模块，发布图像、惯导和裁判状态话题并转发云台控制指令 / Bevy simulator shared-memory bridge publishing camera, IMU and referee topics and forwarding gimbal commands
depends: []
=== END MANIFEST === */
// clang-format on

#include <Eigen/Core>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "BevyTypes.hpp"
#include "TalosIpc.hpp"
#include "libxr.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "transform.hpp"

/**
 * @brief Bevy 仿真器桥接模块，仅依赖公开的 LibXR / Eigen 与本仓库的 TalosIpc.hpp。
 *
 * 启动后自动连接 Bevy 仿真器共享内存，在配置的 domain（默认 `bevy`）下发布：
 * - `gimbal_quat`   (`LibXR::Quaternion<float>`, x 前、y 左、z 上)
 * - `gimbal_gyro`   (`Eigen::Matrix<float, 3, 1>`, rad/s)
 * - `gimbal_accl`   (`Eigen::Matrix<float, 3, 1>`, m/s^2)
 * - `imu`           (`BevyBridge::ImuData`)
 * - `camera_frame`  (`BevyBridge::CameraFramePtr`, RGB8)
 * - `referee`       (`BevyBridge::RefereeState`)
 * 并订阅：
 * - `gimbal_cmd`    (`BevyBridge::GimbalCommand`)
 */
class BevyBridge
{
 public:
  using CameraCalibration = BevySim::CameraCalibration;
  using CameraFrame = BevySim::CameraFrame;
  using CameraFramePtr = BevySim::CameraFramePtr;
  using ImuData = BevySim::ImuData;
  using GimbalCommand = BevySim::GimbalCommand;
  using RefereeState = BevySim::RefereeState;
  using ImuVector = Eigen::Matrix<float, 3, 1>;
  using ImuQuaternion = LibXR::Quaternion<float>;

  struct Param
  {
    const char* meta_path;
    const char* image_pool_path;
    const char* domain;
    const char* quat_topic;
    const char* gyro_topic;
    const char* accl_topic;
    const char* imu_topic;
    const char* camera_topic;
    const char* referee_topic;
    const char* cmd_topic;
    uint32_t referee_period_ms;
  };

  explicit BevyBridge(const Param& param =
                          {
                              .meta_path = "/tmp/talos_ipc_meta",
                              .image_pool_path = "/tmp/talos_ipc_image_pool",
                              .domain = "bevy",
                              .quat_topic = "gimbal_quat",
                              .gyro_topic = "gimbal_gyro",
                              .accl_topic = "gimbal_accl",
                              .imu_topic = "imu",
                              .camera_topic = "camera_frame",
                              .referee_topic = "referee",
                              .cmd_topic = "gimbal_cmd",
                              .referee_period_ms = 50,
                          })
      : meta_path_(SafeStr(param.meta_path, TalosIpc::SHM_PATH_META)),
        image_pool_path_(SafeStr(param.image_pool_path, TalosIpc::SHM_PATH_IMAGE_POOL)),
        referee_period_ns_(static_cast<uint64_t>(param.referee_period_ms > 0
                                                     ? param.referee_period_ms
                                                     : 50U) *
                           1'000'000ULL),
        shm_(std::make_shared<TalosIpc::TalosShmClient>(meta_path_, image_pool_path_)),
        domain_(SafeStr(param.domain, "bevy")),
        quat_topic_(LibXR::Topic::CreateTopic<ImuQuaternion>(
            SafeStr(param.quat_topic, "gimbal_quat"), &domain_, true)),
        gyro_topic_(LibXR::Topic::CreateTopic<ImuVector>(
            SafeStr(param.gyro_topic, "gimbal_gyro"), &domain_, true)),
        accl_topic_(LibXR::Topic::CreateTopic<ImuVector>(
            SafeStr(param.accl_topic, "gimbal_accl"), &domain_, true)),
        imu_topic_(LibXR::Topic::CreateTopic<ImuData>(SafeStr(param.imu_topic, "imu"),
                                                      &domain_, true)),
        camera_topic_(LibXR::Topic::CreateTopic<CameraFramePtr>(
            SafeStr(param.camera_topic, "camera_frame"), &domain_, true)),
        referee_topic_(LibXR::Topic::CreateTopic<RefereeState>(
            SafeStr(param.referee_topic, "referee"), &domain_, true)),
        cmd_topic_(LibXR::Topic::CreateTopic<GimbalCommand>(
            SafeStr(param.cmd_topic, "gimbal_cmd"), &domain_, true))
  {
    auto cmd_cb = LibXR::Topic::Callback::Create(
        [](bool, BevyBridge* self, const LibXR::ConstRawData& data)
        {
          if (data.addr_ == nullptr || data.size_ != sizeof(GimbalCommand))
          {
            return;
          }
          GimbalCommand cmd{};
          std::memcpy(&cmd, data.addr_, sizeof(cmd));
          self->PublishGimbalCommand(cmd);
        },
        this);
    cmd_topic_.RegisterCallback(cmd_cb);

    running_.store(true);
    reader_thread_ = std::thread([this]() { ReaderLoop(); });
  }

  ~BevyBridge()
  {
    running_.store(false);
    if (reader_thread_.joinable())
    {
      reader_thread_.join();
    }
  }

  BevyBridge(const BevyBridge&) = delete;
  BevyBridge& operator=(const BevyBridge&) = delete;

  bool PublishGimbalCommand(const GimbalCommand& cmd)
  {
    if (!std::isfinite(cmd.yaw_deg) || !std::isfinite(cmd.pitch_deg) ||
        !std::isfinite(cmd.distance_m) || !std::isfinite(cmd.yaw_vel_radps) ||
        !std::isfinite(cmd.pitch_vel_radps))
    {
      nonfinite_count_.fetch_add(1, std::memory_order_relaxed);
      XR_LOG_WARN("BevyBridge ignored non-finite GimbalCommand");
      return false;
    }

    TalosIpc::GimbalCmd wire{};
    wire.timestamp_ns = TalosIpc::SystemNowNs();
    wire.yaw_deg = cmd.yaw_deg;
    wire.pitch_deg = cmd.pitch_deg;
    wire.distance_m = cmd.distance_m;
    wire.fire_advice = cmd.fire_advice != 0U ? 1U : 0U;
    wire.yaw_vel_radps = cmd.yaw_vel_radps;
    wire.pitch_vel_radps = cmd.pitch_vel_radps;
    const bool ok = shm_->PublishGimbalCmd(wire);
    if (ok)
    {
      cmd_count_.fetch_add(1, std::memory_order_relaxed);
    }
    return ok;
  }

  bool ReadCameraCalibration(CameraCalibration& out) const
  {
    std::lock_guard<std::mutex> lock(cal_mutex_);
    out = calibration_;
    return has_calibration_;
  }

  bool IsConnected() const { return shm_->IsConnected(); }

  std::shared_ptr<TalosIpc::TalosShmClient> Shm() const { return shm_; }

  void OnMonitor()
  {
    RefereeState ref{};
    {
      std::lock_guard<std::mutex> lock(ref_mutex_);
      ref = last_ref_;
    }
    XR_LOG_INFO(
        "BevyBridge: connected=%d frames=%u cmds=%u nonfinite=%u shots=%u heat=%.1f/%.1f",
        shm_->IsConnected() ? 1 : 0,
        static_cast<unsigned>(frame_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned>(cmd_count_.load(std::memory_order_relaxed)),
        static_cast<unsigned>(nonfinite_count_.load(std::memory_order_relaxed)),
        ref.shot_count, static_cast<double>(ref.current_heat),
        static_cast<double>(ref.heat_limit));
  }

 private:
  static const char* SafeStr(const char* value, const char* fallback)
  {
    return (value != nullptr && value[0] != '\0') ? value : fallback;
  }

  static ImuQuaternion NormalizeQuat(const float raw[4])
  {
    const float n =
        std::sqrt(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3]);
    if (!(n > 1e-6f) || !std::isfinite(n))
    {
      return ImuQuaternion(1.0f, 0.0f, 0.0f, 0.0f);
    }
    return ImuQuaternion(raw[0] / n, raw[1] / n, raw[2] / n, raw[3] / n);
  }

  static ImuVector EstimateBodyGyro(const ImuQuaternion& prev, const ImuQuaternion& curr,
                                    float dt_s)
  {
    if (!(dt_s > 1e-6f) || !std::isfinite(dt_s))
    {
      return ImuVector::Zero();
    }
    float dw = prev.w() * curr.w() + prev.x() * curr.x() + prev.y() * curr.y() +
               prev.z() * curr.z();
    float dx = prev.w() * curr.x() - prev.x() * curr.w() - prev.y() * curr.z() +
               prev.z() * curr.y();
    float dy = prev.w() * curr.y() + prev.x() * curr.z() - prev.y() * curr.w() -
               prev.z() * curr.x();
    float dz = prev.w() * curr.z() - prev.x() * curr.y() + prev.y() * curr.x() -
               prev.z() * curr.w();
    if (dw < 0.0f)
    {
      dw = -dw;
      dx = -dx;
      dy = -dy;
      dz = -dz;
    }
    const float sin_half = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (sin_half < 1e-6f)
    {
      return ImuVector(2.0f * dx / dt_s, 2.0f * dy / dt_s, 2.0f * dz / dt_s);
    }
    const float angle = 2.0f * std::atan2(sin_half, dw);
    const float scale = angle / (sin_half * dt_s);
    return ImuVector(dx * scale, dy * scale, dz * scale);
  }

  static ImuVector GravityInBodyFrame(const ImuQuaternion& q)
  {
    const float qw = q.w(), qx = q.x(), qy = q.y(), qz = q.z();
    return ImuVector(9.81f * 2.0f * (qx * qz - qw * qy),
                     9.81f * 2.0f * (qy * qz + qw * qx),
                     9.81f * (1.0f - 2.0f * (qx * qx + qy * qy)));
  }

  void UpdateCalibrationFromShm()
  {
    TalosIpc::CameraInfo info{};
    if (!shm_->ReadCameraInfo(info))
    {
      return;
    }
    CameraCalibration cal{};
    cal.width = info.width;
    cal.height = info.height;
    cal.fx = info.fx;
    cal.fy = info.fy;
    cal.cx = info.cx;
    cal.cy = info.cy;
    for (int i = 0; i < 5; ++i)
    {
      cal.distortion[i] = info.distortion[i];
    }
    std::lock_guard<std::mutex> lock(cal_mutex_);
    calibration_ = cal;
    has_calibration_ = true;
  }

  void MaybePublishReferee(uint64_t sim_ns, uint64_t& last_ref_ns, uint32_t& last_shots)
  {
    TalosIpc::RuntimeState rt{};
    if (!shm_->ReadRuntimeState(rt))
    {
      return;
    }
    const bool shot_changed = rt.shot_count != last_shots;
    const bool due = (last_ref_ns == 0) || (sim_ns >= last_ref_ns + referee_period_ns_);
    if (!shot_changed && !due)
    {
      return;
    }
    RefereeState ref{};
    ref.timestamp_ns = rt.timestamp_ns != 0 ? rt.timestamp_ns : sim_ns;
    ref.bullet_speed_mps = rt.bullet_speed_mps > 0.0f ? rt.bullet_speed_mps : 22.0f;
    ref.current_heat = rt.current_heat;
    ref.heat_limit = rt.heat_limit;
    ref.cooling_rate = rt.cooling_rate;
    ref.can_fire = rt.can_fire;
    ref.shot_count = rt.shot_count;
    ref.target_color = 1;
    ref.target_number = 2;
    {
      std::lock_guard<std::mutex> lock(ref_mutex_);
      last_ref_ = ref;
    }
    last_ref_ns = sim_ns;
    last_shots = rt.shot_count;
    referee_topic_.Publish(ref, LibXR::MicrosecondTimestamp(ref.timestamp_ns / 1000ULL));
  }

  void ReaderLoop()
  {
    bool logged_waiting = false;
    bool have_prev_quat = false;
    uint64_t prev_imu_ns = 0;
    ImuQuaternion prev_quat(1.0f, 0.0f, 0.0f, 0.0f);
    uint64_t last_ref_ns = 0;
    uint32_t last_shots = 0;

    while (running_.load(std::memory_order_relaxed))
    {
      if (!shm_->IsConnected())
      {
        if (shm_->TryConnect())
        {
          logged_waiting = false;
          have_prev_quat = false;
          last_ref_ns = 0;
          last_shots = 0;
          UpdateCalibrationFromShm();
          XR_LOG_INFO("BevyBridge: connected to Bevy simulator shared memory");
        }
        else
        {
          if (!logged_waiting)
          {
            XR_LOG_INFO("BevyBridge: waiting for Bevy simulator (%s)...",
                        meta_path_.c_str());
            logged_waiting = true;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
          continue;
        }
      }

      TalosIpc::ImageMeta img{};
      TalosIpc::PoseMeta poses[4]{};
      const uint8_t* rgb_ptr = nullptr;
      if (!shm_->TryReadSynchronizedFrame(img, poses, rgb_ptr))
      {
        if (!shm_->IsAlive())
        {
          XR_LOG_WARN("BevyBridge: simulator session ended, waiting to reconnect");
          shm_->Disconnect();
          continue;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(250));
        continue;
      }

      if (img.width == 0 || img.height == 0 || rgb_ptr == nullptr)
      {
        continue;
      }

      CameraCalibration cal{};
      if (!ReadCameraCalibration(cal))
      {
        UpdateCalibrationFromShm();
        ReadCameraCalibration(cal);
      }

      const auto& gimbal_pose =
          poses[static_cast<std::size_t>(TalosIpc::PoseIndex::Gimbal)];
      const uint64_t imu_ns =
          gimbal_pose.timestamp_ns != 0 ? gimbal_pose.timestamp_ns : img.timestamp_ns;
      ImuQuaternion quat = NormalizeQuat(gimbal_pose.quaternion);
      const float dt_s = (have_prev_quat && imu_ns > prev_imu_ns)
                             ? static_cast<float>(imu_ns - prev_imu_ns) * 1e-9f
                             : 0.0f;
      ImuVector gyro =
          have_prev_quat ? EstimateBodyGyro(prev_quat, quat, dt_s) : ImuVector::Zero();
      ImuVector accl = GravityInBodyFrame(quat);
      prev_quat = quat;
      prev_imu_ns = imu_ns;
      have_prev_quat = true;

      ImuData imu{};
      imu.frame_seq = img.seq;
      imu.timestamp_ns = imu_ns;
      imu.quat_wxyz[0] = quat.w();
      imu.quat_wxyz[1] = quat.x();
      imu.quat_wxyz[2] = quat.y();
      imu.quat_wxyz[3] = quat.z();
      imu.gyro_radps[0] = gyro.x();
      imu.gyro_radps[1] = gyro.y();
      imu.gyro_radps[2] = gyro.z();
      imu.accl_mps2[0] = accl.x();
      imu.accl_mps2[1] = accl.y();
      imu.accl_mps2[2] = accl.z();

      // 先发布同步惯导，再发布图像帧。
      const LibXR::MicrosecondTimestamp ts(img.timestamp_ns / 1000ULL);
      quat_topic_.Publish(quat, ts);
      gyro_topic_.Publish(gyro, ts);
      accl_topic_.Publish(accl, ts);
      imu_topic_.Publish(imu, ts);

      // LibXR Topic 要求载荷可平凡析构，使用固定环形缓冲发布只读指针避免每帧堆分配。
      CameraFrame& slot = frame_ring_[frame_ring_idx_];
      frame_ring_idx_ = (frame_ring_idx_ + 1U) % kFrameRingSize;
      slot.seq = img.seq;
      slot.timestamp_ns = img.timestamp_ns;
      slot.width = img.width;
      slot.height = img.height;
      slot.calibration = cal;
      const std::size_t bytes =
          static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height) * 3U;
      slot.rgb.resize(bytes);
      std::memcpy(slot.rgb.data(), rgb_ptr, bytes);
      CameraFramePtr frame_ptr = &slot;
      camera_topic_.Publish(frame_ptr, ts);

      MaybePublishReferee(img.timestamp_ns, last_ref_ns, last_shots);
      frame_count_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  std::string meta_path_;
  std::string image_pool_path_;
  uint64_t referee_period_ns_{50'000'000ULL};
  std::shared_ptr<TalosIpc::TalosShmClient> shm_;
  LibXR::Topic::Domain domain_;
  LibXR::Topic quat_topic_;
  LibXR::Topic gyro_topic_;
  LibXR::Topic accl_topic_;
  LibXR::Topic imu_topic_;
  LibXR::Topic camera_topic_;
  LibXR::Topic referee_topic_;
  LibXR::Topic cmd_topic_;

  mutable std::mutex cal_mutex_;
  bool has_calibration_{false};
  CameraCalibration calibration_{};

  mutable std::mutex ref_mutex_;
  RefereeState last_ref_{};

  static constexpr std::size_t kFrameRingSize = 4;
  std::array<CameraFrame, kFrameRingSize> frame_ring_{};
  std::size_t frame_ring_idx_{0};

  std::atomic<bool> running_{false};
  std::atomic<uint64_t> frame_count_{0};
  std::atomic<uint64_t> cmd_count_{0};
  std::atomic<uint64_t> nonfinite_count_{0};
  std::thread reader_thread_;
};
