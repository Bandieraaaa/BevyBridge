#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/mman.h>
#include <unistd.h>

#include "TalosIpc.hpp"

namespace
{
int failures = 0;

void Check(bool cond, const char* msg)
{
  if (!cond)
  {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    ++failures;
  }
}

void TestTripleBufferAndHandshake()
{
  const std::string meta_path = "/tmp/talos_ipc_test_meta";
  const std::string pool_path = "/tmp/talos_ipc_test_pool";
  ::unlink(meta_path.c_str());
  ::unlink(pool_path.c_str());

  int meta_fd = ::open(meta_path.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
  int pool_fd = ::open(pool_path.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
  Check(meta_fd >= 0 && pool_fd >= 0, "open temp shm files");
  Check(::ftruncate(meta_fd, sizeof(TalosIpc::ShmMetaRegion)) == 0, "size meta");
  Check(::ftruncate(pool_fd, TalosIpc::IMAGE_POOL_SIZE) == 0, "size pool");

  auto* meta = static_cast<TalosIpc::ShmMetaRegion*>(
      ::mmap(nullptr, sizeof(TalosIpc::ShmMetaRegion), PROT_READ | PROT_WRITE, MAP_SHARED,
             meta_fd, 0));
  auto* pool = static_cast<uint8_t*>(
      ::mmap(nullptr, TalosIpc::IMAGE_POOL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
             pool_fd, 0));
  ::close(meta_fd);
  ::close(pool_fd);
  Check(meta != MAP_FAILED && pool != MAP_FAILED, "mmap temp shm");

  std::memset(static_cast<void*>(meta), 0, sizeof(TalosIpc::ShmMetaRegion));
  meta->header.magic = TalosIpc::SHM_MAGIC;
  meta->header.version = TalosIpc::SHM_VERSION;
  meta->header.created_ns = 12345;
  meta->header.image_width = TalosIpc::IMAGE_WIDTH;
  meta->header.image_height = TalosIpc::IMAGE_HEIGHT;
  TalosIpc::InitTripleBuffer<TalosIpc::ImageTripleBuffer, TalosIpc::ImageMeta>(meta->image);
  for (int i = 0; i < 5; ++i)
  {
    TalosIpc::InitTripleBuffer<TalosIpc::PoseTripleBuffer, TalosIpc::PoseMeta>(
        meta->poses[i]);
  }
  TalosIpc::InitTripleBuffer<TalosIpc::GimbalTripleBuffer, TalosIpc::GimbalCmd>(
      meta->gimbal_cmd);

  meta->camera_info.width = 1440;
  meta->camera_info.height = 1080;
  meta->camera_info.fx = 2328.32;
  meta->camera_info.fy = 2328.32;

  TalosIpc::TalosShmClient client(meta_path, pool_path);
  Check(client.TryConnect(), "client connects");
  Check(client.IsAlive(), "client alive");

  TalosIpc::CameraInfo info{};
  Check(client.ReadCameraInfo(info) && std::abs(info.fx - 2328.32) < 1e-3,
        "read camera info");

  // Publish one synchronized image + 4 pose buffers.
  pool[0] = 42;
  for (int i = 0; i < 4; ++i)
  {
    TalosIpc::PoseMeta p{};
    p.frame_seq = 7;
    p.timestamp_ns = 9000000;
    p.quaternion[0] = 1.0f;
    p.position[0] = static_cast<float>(i);
    TalosIpc::TripleBufferProduce(meta->poses[i], p);
  }
  TalosIpc::ImageMeta im{};
  im.seq = 7;
  im.timestamp_ns = 9000000;
  im.width = TalosIpc::IMAGE_WIDTH;
  im.height = TalosIpc::IMAGE_HEIGHT;
  im.buffer_id = 0;
  TalosIpc::TripleBufferProduce(meta->image, im);

  TalosIpc::ImageMeta out_im{};
  TalosIpc::PoseMeta out_poses[4]{};
  const uint8_t* rgb_ptr = nullptr;
  Check(client.TryReadSynchronizedFrame(out_im, out_poses, rgb_ptr), "read sync frame");
  Check(out_im.seq == 7 && rgb_ptr != nullptr && rgb_ptr[0] == 42, "image content");
  Check(out_poses[0].frame_seq == 7 && out_poses[3].position[0] == 3.0f, "poses content");
  Check(!TalosIpc::TripleBufferHasNew(meta->image), "image consumed");
  for (int i = 0; i < 4; ++i)
  {
    Check(!TalosIpc::TripleBufferHasNew(meta->poses[i]), "pose buffer consumed");
  }

  // Publish gimbal cmd (including feedforward angular velocities) and verify Bevy-side consumption.
  TalosIpc::GimbalCmd cmd{};
  cmd.timestamp_ns = 123;
  cmd.yaw_deg = 12.5f;
  cmd.pitch_deg = -4.25f;
  cmd.tracking = 1U;
  cmd.fire_advice = 1U;
  cmd.yaw_vel_radps = 1.75f;
  cmd.pitch_vel_radps = -0.625f;
  Check(client.PublishGimbalCmd(cmd), "publish gimbal cmd");
  Check(!client.IsGimbalCmdConsumed(), "cmd pending before consume");

  TalosIpc::GimbalCmd got{};
  Check(TalosIpc::TripleBufferConsume(meta->gimbal_cmd, got), "consume gimbal cmd");
  Check(std::abs(got.yaw_deg - 12.5f) < 1e-5f && std::abs(got.pitch_deg + 4.25f) < 1e-5f &&
            got.tracking == 1U && got.fire_advice == 1U &&
            std::abs(got.yaw_vel_radps - 1.75f) < 1e-5f &&
            std::abs(got.pitch_vel_radps + 0.625f) < 1e-5f,
        "gimbal cmd roundtrip values");
  Check(client.IsGimbalCmdConsumed(), "cmd marked consumed");

  uint32_t gt_t = 99, gt_r = 99;
  Check(client.ReadGroundTruthCounts(gt_t, gt_r) && gt_t == 0 && gt_r == 0,
        "ground truth counts initially zero");

  // Verify RuntimeState telemetry roundtrip.
  meta->runtime_state.timestamp_ns = 999000000ULL;
  meta->runtime_state.following = 1U;
  meta->runtime_state.launcher_enabled = 1U;
  meta->runtime_state.can_fire = 1U;
  meta->runtime_state.last_reject_reason = 2U;
  meta->runtime_state.shot_count = 7U;
  meta->runtime_state.current_heat = 45.5f;
  meta->runtime_state.heat_limit = 240.0f;
  meta->runtime_state.cooling_rate = 40.0f;
  meta->runtime_state.bullet_speed_mps = 22.0f;
  meta->runtime_state.last_fire_time_ns = 888000000ULL;
  meta->runtime_state.last_shot_interval_us = 52000U;
  TalosIpc::RuntimeState rt_out{};
  Check(client.ReadRuntimeState(rt_out) && rt_out.launcher_enabled == 1U &&
            rt_out.can_fire == 1U && rt_out.last_reject_reason == 2U &&
            rt_out.shot_count == 7U && std::abs(rt_out.current_heat - 45.5f) < 1e-4f &&
            std::abs(rt_out.heat_limit - 240.0f) < 1e-4f &&
            std::abs(rt_out.cooling_rate - 40.0f) < 1e-4f &&
            std::abs(rt_out.bullet_speed_mps - 22.0f) < 1e-4f &&
            rt_out.last_fire_time_ns == 888000000ULL &&
            rt_out.last_shot_interval_us == 52000U,
        "runtime state telemetry roundtrip");

  // Verify ChassisObservation roundtrip.
  meta->chassis_observation.frame_seq = 9U;
  meta->chassis_observation.timestamp_ns = 123456789ULL;
  meta->chassis_observation.wz_radps = -1.25f;
  meta->chassis_observation.accel_xyz_mps2[2] = 9.81f;
  TalosIpc::ChassisObservation ch_out{};
  Check(client.ReadChassisObservation(ch_out) && ch_out.frame_seq == 9U &&
            ch_out.timestamp_ns == 123456789ULL &&
            std::abs(ch_out.wz_radps + 1.25f) < 1e-5f &&
            std::abs(ch_out.accel_xyz_mps2[2] - 9.81f) < 1e-4f,
        "chassis observation roundtrip");

  ::munmap(pool, TalosIpc::IMAGE_POOL_SIZE);
  ::munmap(meta, sizeof(TalosIpc::ShmMetaRegion));
  ::unlink(meta_path.c_str());
  ::unlink(pool_path.c_str());
}

}  // namespace

int main()
{
  TestTripleBufferAndHandshake();
  if (failures != 0)
  {
    std::fprintf(stderr, "FAIL: %d checks failed\n", failures);
    return 1;
  }
  std::printf("PASS: all talos_ipc_test checks passed\n");
  return 0;
}
