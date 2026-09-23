#ifndef GST_PIPELINE_PLUGINS__FPS_OBSERVER_H_
#define GST_PIPELINE_PLUGINS__FPS_OBSERVER_H_

#include <gst_pipeline/plugin_base.h>

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace gst_pipeline_plugins
{
/*
 * Publishes the observed buffer rate as std_msgs/msg/Float32 without mapping,
 * copying or publishing image data. Use a pad carrying one decoded frame per
 * buffer; observing encoded packets instead would measure packets, not frames.
 *
 * The timer reports zero during stalls; it does not perform health checks/restarts.
 *
 * Parameters are read-only. Defaults: element_name="mysrc", pad_name="src",
 * fps_topic="/<plugin name>/fps", period=1.0 seconds. The named pad must already
 * exist when plugins are initialized; dynamically created pads are not watched.
 */
class fps_observer : public gst_pipeline::plugin_base
{
public:
  fps_observer() = default;
  ~fps_observer() override;

  fps_observer(const fps_observer &) = delete;
  fps_observer & operator=(const fps_observer &) = delete;

  void initialise(
    std::string name,
    std::shared_ptr<gst_bridge::node_interface_collection> node_if,
    GstPipeline * pipeline) override;

private:
  struct observation_state;

  static GstPadProbeReturn gst_pad_probe_cb(
    GstPad * pad, GstPadProbeInfo * info, gpointer user_data);

  void stop_observation();

  // Own the pad reference so the probe can also be removed after pipeline teardown.
  GstPad * pad_ = nullptr;
  gulong probe_id_ = 0;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace gst_pipeline_plugins

#endif  // GST_PIPELINE_PLUGINS__FPS_OBSERVER_H_
