/*
 * LidarLockstep — holds the simulation until the controller has the latest LiDAR scan.
 *
 * Gazebo renders the gpu_lidar asynchronously while physics keeps stepping, so the
 * sim time that passes between a scan and its arrival at the controller depends on
 * the render, transport and encoding load of the machine. With this system the
 * simulation never runs more than one scan period past the last scan acknowledged
 * by the controller: the step after a scan is triggered blocks until that scan is
 * acknowledged, so every scan reaches the controller at the sim time it was taken,
 * whatever the load.
 *
 * Inert unless the environment variable RMF_LIDAR_LOCKSTEP=1 is set (only
 * run_ablation_parallel.py sets it), so the sequential drivers keep the free-running
 * behaviour. Acknowledgements are gz.msgs.Clock messages carrying the scan stamp in
 * `sim` (bridged from /rmf/lidar/ack, published by the nCBF3D safety filter nodes).
 * Gating starts with the first acknowledgement, so the simulation runs freely while
 * the controller starts up.
 *
 * SDF parameters (all optional):
 *   <ack_topic>  gz topic of the acknowledgements, default /model/<model>/lidar/ack
 *   <timeout>    wall-clock seconds to wait for one scan before giving up on it, default 2.0
 */
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <string>

#include <gz/msgs/clock.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/transport/Node.hh>

namespace rmf_gz
{
using Duration = std::chrono::steady_clock::duration;

class LidarLockstep : public gz::sim::System,
                      public gz::sim::ISystemConfigure,
                      public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    const char *env = std::getenv("RMF_LIDAR_LOCKSTEP");
    this->enabled = env != nullptr && std::string(env) == "1";
    if (!this->enabled)
      return;

    this->model = _entity;
    std::string topic = "/model/" + gz::sim::Model(_entity).Name(_ecm) + "/lidar/ack";
    if (_sdf->HasElement("ack_topic"))
      topic = _sdf->Get<std::string>("ack_topic");
    if (_sdf->HasElement("timeout"))
      this->timeout = std::chrono::duration_cast<Duration>(
          std::chrono::duration<double>(_sdf->Get<double>("timeout")));

    this->node.Subscribe(topic, &LidarLockstep::OnAck, this);
    std::cerr << "[LidarLockstep] enabled, acknowledgements on " << topic << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->enabled || _info.paused)
      return;
    if (this->period == Duration::zero() && !this->FindLidarPeriod(_ecm))
      return;

    std::unique_lock<std::mutex> lock(this->mutex);
    this->step = _info.dt;
    if (!this->armed)
      return;

    // the scan stamped lastAck + period was triggered at the end of the previous step
    auto released = [&] { return _info.simTime <= this->lastAck + this->period; };
    if (released())
      return;
    if (!this->cv.wait_for(lock, this->timeout, released))
    {
      // lost scan: give up on it rather than stall the run
      this->lastAck += this->period;
      std::cerr << "[LidarLockstep] no acknowledgement within the timeout at sim time "
                << std::chrono::duration<double>(_info.simTime).count()
                << " s, released (" << ++this->timeouts << " so far)" << std::endl;
    }
  }

private:
  bool FindLidarPeriod(const gz::sim::EntityComponentManager &_ecm)
  {
    _ecm.Each<gz::sim::components::GpuLidar>(
        [&](const gz::sim::Entity &_e, const gz::sim::components::GpuLidar *_lidar)
        {
          if (gz::sim::topLevelModel(_e, _ecm) != this->model || _lidar->Data().UpdateRate() <= 0)
            return true;
          this->period = std::chrono::duration_cast<Duration>(
              std::chrono::duration<double>(1.0 / _lidar->Data().UpdateRate()));
          return false;
        });
    return this->period != Duration::zero();
  }

  void OnAck(const gz::msgs::Clock &_msg)
  {
    Duration stamp = std::chrono::seconds(_msg.sim().sec()) + std::chrono::nanoseconds(_msg.sim().nsec());
    std::lock_guard<std::mutex> lock(this->mutex);
    // the controller may round the stamp (float32), snap it back onto the step grid
    if (this->step > Duration::zero())
      stamp = this->step * ((stamp + this->step / 2) / this->step);
    this->lastAck = std::max(this->lastAck, stamp);
    this->armed = true;
    this->cv.notify_all();
  }

  bool enabled{false};
  gz::sim::Entity model{gz::sim::kNullEntity};
  Duration period{Duration::zero()};
  Duration timeout{std::chrono::seconds(2)};

  std::mutex mutex;
  std::condition_variable cv;
  Duration step{Duration::zero()};
  Duration lastAck{Duration::zero()};
  bool armed{false};
  int timeouts{0};

  gz::transport::Node node;
};
}  // namespace rmf_gz

GZ_ADD_PLUGIN(rmf_gz::LidarLockstep,
              gz::sim::System,
              rmf_gz::LidarLockstep::ISystemConfigure,
              rmf_gz::LidarLockstep::ISystemPreUpdate)
