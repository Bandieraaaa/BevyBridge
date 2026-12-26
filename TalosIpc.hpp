#pragma once

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

/**
 * @brief Exact C++20 mirror of bevy_robomaster_simulator/crates/talos-ipc/src/layout.rs
 *        plus lock-free triple-buffer helpers and POSIX mmap client.
 */
namespace TalosIpc
{
inline constexpr uint32_t IMAGE_WIDTH = 1440;
inline constexpr uint32_t IMAGE_HEIGHT = 1080;
inline constexpr uint32_t IMAGE_CHANNELS = 3;
inline constexpr std::size_t IMAGE_SIZE =
    static_cast<std::size_t>(IMAGE_WIDTH) * IMAGE_HEIGHT * IMAGE_CHANNELS;
inline constexpr std::size_t IMAGE_POOL_SIZE = IMAGE_SIZE * 3;

inline constexpr uint32_t SHM_MAGIC = 0x54414C05U;
inline constexpr uint32_t SHM_VERSION = 3U;

inline constexpr const char* SHM_PATH_META = "/tmp/talos_ipc_meta";
inline constexpr const char* SHM_PATH_IMAGE_POOL = "/tmp/talos_ipc_image_pool";

inline constexpr uint8_t FLAG_NEW = 0x80U;
inline constexpr uint8_t INDEX_MASK = 0x03U;

inline constexpr std::size_t GROUND_TRUTH_MAX_TARGETS = 16;
inline constexpr std::size_t GROUND_TRUTH_MAX_RUNES = 4;

enum class PoseIndex : uint8_t
{
  Gimbal = 0,
  Odom = 1,
  Muzzle = 2,
  Camera = 3,
  ChassisObservation = 4,
};

struct alignas(32) ImageMeta
{
  uint64_t seq{0};
  uint64_t timestamp_ns{0};
  uint32_t width{0};
  uint32_t height{0};
  uint8_t buffer_id{0};
  uint8_t format{0};
  uint8_t _pad[6]{};
};
static_assert(sizeof(ImageMeta) == 32);

struct alignas(64) PoseMeta
{
  uint64_t frame_seq{0};
  float position[3]{};
  float quaternion[4]{};  // [w, x, y, z] in ROS FLU
  uint64_t timestamp_ns{0};
  uint8_t _pad[16]{};
};
static_assert(sizeof(PoseMeta) == 64);

struct alignas(32) GimbalCmd
{
  uint64_t timestamp_ns{0};
  float yaw_deg{0.0f};
  float pitch_deg{0.0f};
  uint8_t tracking{0};     // 1 表示目标有效、驱动云台；0 表示无目标、停止跟踪
  uint8_t fire_advice{0};  // 1 请求开火，0 保持停火
  uint8_t _pad0[6]{};
  float yaw_vel_radps{0.0f};
  float pitch_vel_radps{0.0f};
};
static_assert(sizeof(GimbalCmd) == 32);
static_assert(offsetof(GimbalCmd, tracking) == 16);
static_assert(offsetof(GimbalCmd, fire_advice) == 17);
static_assert(offsetof(GimbalCmd, yaw_vel_radps) == 24);
static_assert(offsetof(GimbalCmd, pitch_vel_radps) == 28);

struct alignas(64) CameraInfo
{
  uint64_t timestamp_ns{0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  double distortion[5]{};
  uint32_t width{0};
  uint32_t height{0};
  uint8_t _pad[24]{};
};
static_assert(sizeof(CameraInfo) == 128);

struct alignas(64) ChassisObservation
{
  uint64_t frame_seq{0};
  uint64_t timestamp_ns{0};
  float dt_s{0.0f};
  float v_body[2]{};
  float wz_radps{0.0f};
  float wheel_linear_mps[4]{};
  float wheel_angular_radps[4]{};
  float a_body[2]{};
  float alpha_z_radps2{0.0f};
  float rpy_rad[3]{};
  float gyro_xyz_radps[3]{};
  float accel_xyz_mps2[3]{};
  uint8_t _pad[16]{};
};
static_assert(sizeof(ChassisObservation) == 128);

struct alignas(64) ImageTripleBuffer
{
  uint8_t state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  ImageMeta slots[3];
};
static_assert(sizeof(ImageTripleBuffer) == 192);

struct alignas(64) PoseTripleBuffer
{
  uint8_t state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  PoseMeta slots[3];
};
static_assert(sizeof(PoseTripleBuffer) == 256);

struct alignas(64) GimbalTripleBuffer
{
  uint8_t state;
  uint8_t write_idx;
  uint8_t read_idx;
  uint8_t _pad1[61];
  GimbalCmd slots[3];
};
static_assert(sizeof(GimbalTripleBuffer) == 192);

struct alignas(64) ShmHeader
{
  uint32_t magic{SHM_MAGIC};
  uint32_t version{SHM_VERSION};
  uint64_t created_ns{0};
  uint64_t heartbeat_ns{0};
  uint32_t image_width{IMAGE_WIDTH};
  uint32_t image_height{IMAGE_HEIGHT};
  uint8_t _pad[32]{};
};
static_assert(sizeof(ShmHeader) == 64);

struct alignas(32) GroundTruthTarget
{
  uint64_t frame_seq{0};
  uint64_t timestamp_ns{0};
  uint8_t team{0};
  uint8_t armor_label{0};
  uint8_t is_outpost{0};
  uint8_t _pad1{0};
  float position[3]{};
  float vyaw{0.0f};
  float yaw{0.0f};
  uint8_t _pad[24]{};
};
static_assert(sizeof(GroundTruthTarget) == 64);

struct alignas(64) GroundTruthRune
{
  uint64_t frame_seq{0};
  uint64_t timestamp_ns{0};
  uint8_t team{0};
  uint8_t rune_mode{0};
  uint8_t mechanism_state{0};
  uint8_t _pad1{0};
  float r_center_odom[3]{};
  float radius{0.0f};
  float current_angle{0.0f};
  float v_roll{0.0f};
  int32_t direction{0};
  float sin_amplitude{0.0f};
  float sin_omega{0.0f};
  float sin_phase{0.0f};
  float sin_offset{0.0f};
  float relative_time{0.0f};
  int32_t blade_id{-1};
  uint8_t target_activations[5]{};
  uint8_t _pad[20]{};
};
static_assert(sizeof(GroundTruthRune) == 128);

struct alignas(64) GroundTruthBatch
{
  uint64_t frame_seq{0};
  uint64_t timestamp_ns{0};
  uint32_t target_count{0};
  uint32_t rune_count{0};
  GroundTruthTarget targets[GROUND_TRUTH_MAX_TARGETS];
  GroundTruthRune runes[GROUND_TRUTH_MAX_RUNES];
  uint8_t _pad[64]{};
};
static_assert(sizeof(GroundTruthBatch) == 1664);

struct alignas(64) RuntimeState
{
  uint64_t timestamp_ns{0};
  uint8_t following{0};
  uint8_t launcher_enabled{0};
  uint8_t can_fire{0};
  uint8_t last_reject_reason{0};
  uint32_t shot_count{0};
  float current_heat{0.0f};
  float heat_limit{0.0f};
  float cooling_rate{0.0f};
  float bullet_speed_mps{0.0f};
  uint64_t last_fire_time_ns{0};
  uint32_t last_shot_interval_us{0};
  uint8_t _pad[20]{};
};
static_assert(sizeof(RuntimeState) == 64);
static_assert(offsetof(RuntimeState, shot_count) == 12);
static_assert(offsetof(RuntimeState, current_heat) == 16);
static_assert(offsetof(RuntimeState, last_fire_time_ns) == 32);
static_assert(offsetof(RuntimeState, last_shot_interval_us) == 40);

struct ShmMetaRegion
{
  ShmHeader header;
  ImageTripleBuffer image;
  PoseTripleBuffer poses[5];
  GimbalTripleBuffer gimbal_cmd;
  CameraInfo camera_info;
  ChassisObservation chassis_observation;
  GroundTruthBatch ground_truth;
  RuntimeState runtime_state;
};
static_assert(sizeof(ShmMetaRegion) == 3712);
static_assert(offsetof(ShmMetaRegion, camera_info) == 1728);
static_assert(offsetof(ShmMetaRegion, chassis_observation) == 1856);
static_assert(offsetof(ShmMetaRegion, ground_truth) == 1984);
static_assert(offsetof(ShmMetaRegion, runtime_state) == 3648);

template <typename Buffer, typename Slot>
inline void InitTripleBuffer(Buffer& buf)
{
  std::atomic_ref<uint8_t>(buf.state).store(1U, std::memory_order_release);
  buf.write_idx = 0U;
  buf.read_idx = 2U;
  std::memset(buf._pad1, 0, sizeof(buf._pad1));
  for (std::size_t i = 0; i < 3; ++i)
  {
    buf.slots[i] = Slot{};
  }
}

template <typename Buffer, typename Slot>
inline bool TripleBufferConsume(Buffer& buf, Slot& out)
{
  std::atomic_ref<uint8_t> state(buf.state);
  uint8_t expected = state.load(std::memory_order_acquire);
  if ((expected & FLAG_NEW) == 0U)
  {
    return false;
  }

  for (int attempt = 0; attempt < 2; ++attempt)
  {
    if ((expected & FLAG_NEW) == 0U)
    {
      return false;
    }
    const uint8_t ready_idx = expected & INDEX_MASK;
    const uint8_t desired = buf.read_idx;
    if (ready_idx >= 3U || desired >= 3U)
    {
      return false;
    }
    const auto fail_order =
        attempt == 0 ? std::memory_order_acquire : std::memory_order_relaxed;
    if (state.compare_exchange_weak(expected, desired, std::memory_order_acq_rel,
                                    fail_order))
    {
      buf.read_idx = ready_idx;
      out = buf.slots[ready_idx];
      return true;
    }
  }
  return false;
}

template <typename Buffer, typename Slot>
inline void TripleBufferProduce(Buffer& buf, const Slot& value)
{
  const uint8_t w = buf.write_idx;
  if (w >= 3U)
  {
    return;
  }
  buf.slots[w] = value;
  std::atomic_ref<uint8_t> state(buf.state);
  const uint8_t old = state.exchange(static_cast<uint8_t>(w | FLAG_NEW),
                                     std::memory_order_acq_rel);
  buf.write_idx = static_cast<uint8_t>(old & INDEX_MASK);
}

template <typename Buffer>
inline bool TripleBufferHasNew(const Buffer& buf)
{
  return (std::atomic_ref<const uint8_t>(buf.state).load(std::memory_order_acquire) &
          FLAG_NEW) != 0U;
}

inline uint64_t SystemNowNs()
{
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

/**
 * @brief Thread-safe mmap client for talos-ipc shared memory files.
 */
class TalosShmClient
{
 public:
  explicit TalosShmClient(std::string meta_path = SHM_PATH_META,
                          std::string image_pool_path = SHM_PATH_IMAGE_POOL)
      : meta_path_(std::move(meta_path)), image_pool_path_(std::move(image_pool_path))
  {
  }

  ~TalosShmClient() { Disconnect(); }

  TalosShmClient(const TalosShmClient&) = delete;
  TalosShmClient& operator=(const TalosShmClient&) = delete;

  bool IsConnected() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return meta_ != nullptr && image_pool_ != nullptr;
  }

  bool TryConnect()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ != nullptr && image_pool_ != nullptr)
    {
      return true;
    }
    return ConnectLocked();
  }

  void Disconnect()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    DisconnectLocked();
  }

  bool ReadCameraInfo(CameraInfo& out) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      return false;
    }
    out = meta_->camera_info;
    return out.width > 0 && out.height > 0;
  }

  bool IsAlive() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      return false;
    }
    return meta_->header.magic == SHM_MAGIC && meta_->header.version == SHM_VERSION &&
           meta_->header.created_ns == created_ns_;
  }

  /// Consume a synchronized (image, poses[0..3]) bundle when a new image is ready.
  /// Always consumes all 4 pose buffers alongside the image so Bevy's
  /// synchronized_frame_consumed() handshake never stalls.
  bool TryReadSynchronizedFrame(ImageMeta& img_out, PoseMeta poses_out[4],
                                const uint8_t*& rgb_ptr)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr || image_pool_ == nullptr)
    {
      return false;
    }
    if (meta_->header.created_ns != created_ns_)
    {
      DisconnectLocked();
      return false;
    }
    if (!TripleBufferHasNew(meta_->image))
    {
      return false;
    }

    for (std::size_t i = 0; i < 4; ++i)
    {
      PoseMeta p{};
      if (TripleBufferConsume(meta_->poses[i], p))
      {
        last_poses_[i] = p;
      }
      poses_out[i] = last_poses_[i];
    }

    if (!TripleBufferConsume(meta_->image, img_out))
    {
      return false;
    }
    if (img_out.buffer_id >= 3U)
    {
      return false;
    }
    rgb_ptr = image_pool_ + static_cast<std::size_t>(img_out.buffer_id) * IMAGE_SIZE;
    return true;
  }

  bool PublishGimbalCmd(const GimbalCmd& cmd)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      return false;
    }
    TripleBufferProduce(meta_->gimbal_cmd, cmd);
    return true;
  }

  bool IsGimbalCmdConsumed() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      return true;
    }
    return !TripleBufferHasNew(meta_->gimbal_cmd);
  }

  bool ReadRuntimeState(RuntimeState& out) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      out = RuntimeState{};
      return false;
    }
    out = meta_->runtime_state;
    return true;
  }

  bool ReadChassisObservation(ChassisObservation& out) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      out = ChassisObservation{};
      return false;
    }
    out = meta_->chassis_observation;
    return true;
  }

  bool ReadGroundTruthCounts(uint32_t& target_count, uint32_t& rune_count) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (meta_ == nullptr)
    {
      target_count = 0;
      rune_count = 0;
      return false;
    }
    target_count = meta_->ground_truth.target_count;
    rune_count = meta_->ground_truth.rune_count;
    return true;
  }

 private:
  bool ConnectLocked()
  {
    int meta_fd = ::open(meta_path_.c_str(), O_RDWR);
    if (meta_fd < 0)
    {
      return false;
    }
    struct stat meta_st{};
    if (::fstat(meta_fd, &meta_st) != 0 ||
        static_cast<std::size_t>(meta_st.st_size) < sizeof(ShmMetaRegion))
    {
      ::close(meta_fd);
      return false;
    }

    int img_fd = ::open(image_pool_path_.c_str(), O_RDWR);
    if (img_fd < 0)
    {
      ::close(meta_fd);
      return false;
    }
    struct stat img_st{};
    if (::fstat(img_fd, &img_st) != 0 ||
        static_cast<std::size_t>(img_st.st_size) < IMAGE_POOL_SIZE)
    {
      ::close(img_fd);
      ::close(meta_fd);
      return false;
    }

    void* meta_map = ::mmap(nullptr, sizeof(ShmMetaRegion), PROT_READ | PROT_WRITE,
                            MAP_SHARED, meta_fd, 0);
    ::close(meta_fd);
    if (meta_map == MAP_FAILED)
    {
      ::close(img_fd);
      return false;
    }

    void* img_map = ::mmap(nullptr, IMAGE_POOL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
                           img_fd, 0);
    ::close(img_fd);
    if (img_map == MAP_FAILED)
    {
      ::munmap(meta_map, sizeof(ShmMetaRegion));
      return false;
    }

    auto* meta = static_cast<ShmMetaRegion*>(meta_map);
    if (meta->header.magic != SHM_MAGIC || meta->header.version != SHM_VERSION)
    {
      ::munmap(img_map, IMAGE_POOL_SIZE);
      ::munmap(meta_map, sizeof(ShmMetaRegion));
      return false;
    }

    meta_ = meta;
    image_pool_ = static_cast<uint8_t*>(img_map);
    created_ns_ = meta->header.created_ns;
    for (std::size_t i = 0; i < 4; ++i)
    {
      last_poses_[i] = PoseMeta{};
    }
    return true;
  }

  void DisconnectLocked()
  {
    if (image_pool_ != nullptr)
    {
      ::munmap(image_pool_, IMAGE_POOL_SIZE);
      image_pool_ = nullptr;
    }
    if (meta_ != nullptr)
    {
      ::munmap(meta_, sizeof(ShmMetaRegion));
      meta_ = nullptr;
    }
    created_ns_ = 0;
  }

  std::string meta_path_;
  std::string image_pool_path_;
  mutable std::mutex mutex_;
  ShmMetaRegion* meta_{nullptr};
  uint8_t* image_pool_{nullptr};
  uint64_t created_ns_{0};
  PoseMeta last_poses_[4]{};
};

}  // namespace TalosIpc
