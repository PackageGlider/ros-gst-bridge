#include <fps_observer.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include <rclcpp/create_timer.hpp>
#include <std_msgs/msg/float32.hpp>

namespace gst_pipeline_plugins
{
struct fps_observer::observation_state
{
  std::atomic<std::uint64_t> frame_count{0};
  std::chrono::steady_clock::time_point last_report;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher;
};

fps_observer::~fps_observer()
{
  stop_observation();
}

void fps_observer::initialise(
  std::string name,
  std::shared_ptr<gst_bridge::node_interface_collection> node_if,
  GstPipeline * pipeline)
{
  if (pad_ || timer_) {
    throw std::logic_error("fps_observer '" + name + "' is already initialised");
  }
  if (!node_if || !GST_IS_PIPELINE(pipeline)) {
    throw std::invalid_argument(
      "fps_observer '" + name + "' requires node interfaces and a valid pipeline");
  }

  name_ = name;
  node_if_ = node_if;
  pipeline_ = pipeline;

  const auto element_name = node_if_->parameters->declare_parameter(
    name_ + ".element_name", rclcpp::ParameterValue("mysrc"),
    descr("the element whose buffer rate is observed", true)).get<std::string>();
  const auto pad_name = node_if_->parameters->declare_parameter(
    name_ + ".pad_name", rclcpp::ParameterValue("src"),
    descr("an existing pad on the observed element (e.g. src or sink)", true))
    .get<std::string>();
  const auto topic_name = node_if_->parameters->declare_parameter(
    name_ + ".fps_topic", rclcpp::ParameterValue("/" + name_ + "/fps"),
    descr("the Float32 topic for observed frames per second", true)).get<std::string>();
  const auto period = node_if_->parameters->declare_parameter(
    name_ + ".period", rclcpp::ParameterValue(1.0),
    descr("the reporting interval in steady-clock seconds", true)).get<double>();

  // Validate before converting to integer nanoseconds: NaN, infinity and overflow
  // must not turn a misconfigured health observer into a busy or silent timer.
  const double period_ns = period * 1e9;
  if (!std::isfinite(period_ns) || period_ns < 1e6 ||
    period_ns >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
  {
    throw std::invalid_argument(
      "fps_observer '" + name_ + "': period must be finite, at least 1 ms and "
      "representable as signed 64-bit nanoseconds");
  }

  GstElement * element = gst_bin_get_by_name(GST_BIN_CAST(pipeline_), element_name.c_str());
  if (!element) {
    throw std::runtime_error(
      "fps_observer '" + name_ + "': element '" + element_name + "' not found");
  }
  pad_ = gst_element_get_static_pad(element, pad_name.c_str());
  gst_object_unref(element);
  if (!pad_) {
    throw std::runtime_error(
      "fps_observer '" + name_ + "': pad '" + pad_name + "' not found on element '" +
      element_name + "'");
  }

  try {
    auto state = std::make_shared<observation_state>();
    // Reliable scalar telemetry is compatible with ordinary ROS subscribers;
    // volatile depth one avoids retaining old measurements for late subscribers.
    state->publisher = rclcpp::create_publisher<std_msgs::msg::Float32>(
      node_if_->parameters, node_if_->topics, topic_name,
      rclcpp::QoS(1).reliable().durability_volatile());
    state->last_report = std::chrono::steady_clock::now();

    // Neither callback captures this. Shared state remains alive for callbacks
    // already in flight when the plugin is destroyed. GStreamer owns its state
    // handle after registration and releases it when the probe is removed.
    auto probe_state = std::make_unique<std::shared_ptr<observation_state>>(state);
    probe_id_ = gst_pad_add_probe(
      pad_, static_cast<GstPadProbeType>(GST_PAD_PROBE_TYPE_BUFFER | GST_PAD_PROBE_TYPE_BUFFER_LIST),
      &fps_observer::gst_pad_probe_cb, probe_state.get(),
      [](gpointer data) { delete static_cast<std::shared_ptr<observation_state> *>(data); });
    if (!probe_id_) {
      throw std::runtime_error("fps_observer '" + name_ + "': failed to attach pad probe");
    }
    probe_state.release();

    // A separate steady clock keeps reporting even when /clock or the camera
    // stops. Buffer PTS and nominal caps framerate do not measure arrival rate.
    timer_ = rclcpp::create_timer(
      node_if_->base, node_if_->timers,
      std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
      rclcpp::Duration::from_nanoseconds(static_cast<std::int64_t>(period_ns)),
      [state]() {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - state->last_report).count();
        if (elapsed <= 0.0) {
          return;
        }
        // Only the timer accesses last_report. The default mutually exclusive
        // callback group prevents concurrent timer invocations.
        const auto frames = state->frame_count.exchange(0, std::memory_order_relaxed);
        state->last_report = now;

        std_msgs::msg::Float32 msg;
        msg.data = static_cast<float>(static_cast<double>(frames) / elapsed);
        // Publish even if frames == 0 so a stalled source cannot leave a stale
        // positive value behind. A dead node still needs an external watchdog.
        state->publisher->publish(msg);
      },
      nullptr);
  } catch (...) {
    stop_observation();
    throw;
  }

  RCLCPP_INFO(
    node_if_->logging->get_logger(),
    "plugin fps_observer '%s' observing '%s:%s', publishing to '%s' every %.3f seconds",
    name_.c_str(), element_name.c_str(), pad_name.c_str(), topic_name.c_str(), period);
}

GstPadProbeReturn fps_observer::gst_pad_probe_cb(
  GstPad * /*pad*/, GstPadProbeInfo * info, gpointer user_data)
{
  const auto & state = *static_cast<std::shared_ptr<observation_state> *>(user_data);
  std::uint64_t frames = 0;
  if (GST_PAD_PROBE_INFO_TYPE(info) & GST_PAD_PROBE_TYPE_BUFFER) {
    frames = GST_PAD_PROBE_INFO_BUFFER(info) ? 1 : 0;
  } else if (GST_PAD_PROBE_INFO_TYPE(info) & GST_PAD_PROBE_TYPE_BUFFER_LIST) {
    GstBufferList * buffers = GST_PAD_PROBE_INFO_BUFFER_LIST(info);
    frames = buffers ? gst_buffer_list_length(buffers) : 0;
  }

  // The streaming thread only updates a counter; it never maps a buffer or calls
  // ROS. Relaxed ordering is sufficient because no other data travels with it.
  state->frame_count.fetch_add(frames, std::memory_order_relaxed);
  return GST_PAD_PROBE_OK;
}

void fps_observer::stop_observation()
{
  if (timer_) {
    try {
      timer_->cancel();
    } catch (const std::exception & error) {
      // Cancellation failure during shutdown must not escape the destructor.
      RCLCPP_WARN(
        node_if_->logging->get_logger(), "fps_observer '%s': could not cancel timer: %s",
        name_.c_str(), error.what());
    }
    timer_.reset();
  }
  if (pad_) {
    if (probe_id_) {
      gst_pad_remove_probe(pad_, probe_id_);
      probe_id_ = 0;
    }
    gst_object_unref(pad_);
    pad_ = nullptr;
  }
}

}  // namespace gst_pipeline_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(gst_pipeline_plugins::fps_observer, gst_pipeline::plugin_base)
