#include "vixel_genicam/GenicamConfig.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace vixel_genicam
{
namespace
{
template<typename T>
T read_or(const YAML::Node & node, const char * key, T fallback)
{
  return node && node[key] ? node[key].as<T>() : fallback;
}

bool required_boolean(
  const YAML::Node & node, const char * key, const std::string & context)
{
  const auto value = node[key];
  // yaml-cpp marks quoted scalars with the non-specific "!" tag. Reject those
  // before conversion so values such as approved: "false" cannot become truthy
  // in another configuration consumer.
  if (!value || !value.IsScalar() || value.Tag() == "!") {
    throw std::runtime_error(context + "." + key + " must be an explicit boolean");
  }
  try {
    return value.as<bool>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error(context + "." + key + " must be an explicit boolean");
  }
}
}  // namespace

GenicamConfig load_genicam_config(const std::string & path)
{
  GenicamConfig config;
  const auto root = YAML::LoadFile(path);
  const auto defaults = root["defaults"];
  config.preview_width = read_or(defaults, "preview_width", config.preview_width);
  config.preview_format = read_or(defaults, "preview_format", config.preview_format);
  std::transform(
    config.preview_format.begin(), config.preview_format.end(), config.preview_format.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  if (config.preview_format == "jpg") {
    config.preview_format = "jpeg";
  }
  if (config.preview_format != "png" && config.preview_format != "jpeg") {
    throw std::runtime_error(
            "defaults.preview_format must be either 'png' or 'jpeg'");
  }
  config.png_compression = std::clamp(
    read_or(defaults, "png_compression", config.png_compression), 0, 9);
  config.jpeg_quality = read_or(defaults, "jpeg_quality", config.jpeg_quality);
  config.jpeg_quality = std::clamp(config.jpeg_quality, 1, 100);

  for (const auto & item : root["managed_networks"]) {
    NetworkConfig network;
    network.id = item.first.as<std::string>();
    const auto value = item.second;
    network.interface = value["interface"].as<std::string>();
    network.host_cidr = value["host_cidr"].as<std::string>();
    network.approved = required_boolean(
      value, "approved", "managed_networks." + network.id);
    network.gateway = read_or(value, "gateway", network.gateway);
    network.mtu = read_or(value, "mtu", network.mtu);
    network.packet_size = read_or(
      value, "packet_size", std::min<std::int64_t>(network.mtu, 9000));
    if (network.packet_size > network.mtu) {
      throw std::runtime_error(
              "managed_networks." + network.id + ".packet_size " +
              std::to_string(network.packet_size) + " exceeds its mtu " +
              std::to_string(network.mtu));
    }
    network.packet_delay = read_or(value, "packet_delay", network.packet_delay);
    network.transfer_slot_ms = read_or(
      value, "transfer_slot_ms", network.transfer_slot_ms);
    if (network.transfer_slot_ms < 0) {
      throw std::runtime_error(
              "managed_networks." + network.id + ".transfer_slot_ms cannot be negative");
    }
    config.networks[network.id] = network;
  }

  const auto providers = root["providers"];
  if (!providers || !providers.IsMap()) {
    throw std::runtime_error(
            "machine configuration is missing providers.genicam; "
            "migrate configuration from the removed providers.lucid backend");
  }
  YAML::Node genicam_provider;
  YAML::Node legacy_provider;
  for (const auto & item : providers) {
    const auto name = item.first.as<std::string>();
    if (name == "genicam") {
      genicam_provider = item.second;
    } else if (name == "lucid") {
      legacy_provider = item.second;
    }
  }
  // Backward-compatible, in-memory migration. The generic defaults cover
  // settings that did not exist in the Arena-backed configuration.
  const bool migrating_legacy = !genicam_provider.IsMap() && legacy_provider.IsMap();
  const auto provider = migrating_legacy ? legacy_provider : genicam_provider;
  if (!provider.IsMap()) {
    throw std::runtime_error(
            "machine configuration is missing providers.genicam; "
            "migrate configuration from the removed providers.lucid backend");
  }
  config.vendor_allowlist = read_or(
    provider, "vendor_allowlist", std::vector<std::string>{});
  config.discovery_period_ms = read_or(
    provider, "discovery_period_ms", config.discovery_period_ms);
  config.image_timeout_ms = read_or(provider, "image_timeout_ms", config.image_timeout_ms);
  if (migrating_legacy) {
    config.image_timeout_ms = std::min(config.image_timeout_ms, 1000);
  }
  config.frame_retention_ms = read_or(
    provider, "frame_retention_ms", std::max(250, config.image_timeout_ms - 100));
  if (config.image_timeout_ms < 250 || config.image_timeout_ms > 60000 ||
    config.frame_retention_ms < 100 ||
    config.frame_retention_ms >= config.image_timeout_ms)
  {
    throw std::runtime_error(
            "providers.genicam image_timeout_ms must be between 250 and 60000 and "
            "frame_retention_ms must be at least 100 and smaller than image_timeout_ms");
  }
  config.buffer_count = std::max(4, read_or(provider, "buffer_count", config.buffer_count));
  config.socket_buffer_bytes = read_or(
    provider, "socket_buffer_bytes", config.socket_buffer_bytes);
  config.stream_restart_error_threshold = read_or(
    provider, "stream_restart_error_threshold", config.stream_restart_error_threshold);
  config.stream_restart_window_ms = read_or(
    provider, "stream_restart_window_ms", config.stream_restart_window_ms);
  config.stream_restart_backoff_ms = read_or(
    provider, "stream_restart_backoff_ms", config.stream_restart_backoff_ms);
  config.stream_health_log_period_ms = read_or(
    provider, "stream_health_log_period_ms", config.stream_health_log_period_ms);
  if (config.stream_restart_error_threshold < 1 ||
    config.stream_restart_error_threshold > 1000 ||
    config.stream_restart_window_ms < 1000 ||
    config.stream_restart_window_ms > 3600000 ||
    config.stream_restart_backoff_ms < 1000 ||
    config.stream_restart_backoff_ms > 3600000 ||
    config.stream_health_log_period_ms < 1000 ||
    config.stream_health_log_period_ms > 3600000)
  {
    throw std::runtime_error("providers.genicam stream recovery configuration is invalid");
  }
  config.encode_queue_depth = read_or(
    provider, "encode_queue_depth", config.encode_queue_depth);
  if (config.encode_queue_depth < 1 || config.encode_queue_depth > 64) {
    throw std::runtime_error("providers.genicam.encode_queue_depth must be between 1 and 64");
  }
  config.capture_png_compression = read_or(
    provider, "capture_png_compression", config.capture_png_compression);
  if (config.capture_png_compression < 0 || config.capture_png_compression > 9) {
    throw std::runtime_error(
            "providers.genicam.capture_png_compression must be between 0 and 9");
  }
  config.cadence_safety_margin_ms = read_or(
    provider, "cadence_safety_margin_ms", config.cadence_safety_margin_ms);
  if (config.cadence_safety_margin_ms < 0 || config.cadence_safety_margin_ms > 100) {
    throw std::runtime_error(
            "providers.genicam.cadence_safety_margin_ms must be between 0 and 100");
  }
  config.software_trigger_lead_time_ms = read_or(
    provider, "software_trigger_lead_time_ms", config.software_trigger_lead_time_ms);
  if (config.software_trigger_lead_time_ms < 1 ||
    config.software_trigger_lead_time_ms > 100)
  {
    throw std::runtime_error(
            "providers.genicam.software_trigger_lead_time_ms must be between 1 and 100");
  }
  const auto ptp = provider["ptp"];
  config.ptp_action_lead_time_ms = read_or(
    ptp, "action_lead_time_ms", config.ptp_action_lead_time_ms);
  config.ptp_tolerance_ns = read_or(
    ptp, "tolerance_ns", config.ptp_tolerance_ns);
  config.action_device_key = read_or(
    ptp, "action_device_key", config.action_device_key);
  if (config.ptp_action_lead_time_ms < 20 ||
    config.ptp_action_lead_time_ms > 2000 ||
    config.ptp_tolerance_ns < 1000 ||
    config.action_device_key == 0)
  {
    throw std::runtime_error("providers.genicam.ptp configuration is invalid");
  }
  const auto imaging = provider["imaging"];
  config.imaging.pixel_format = read_or(imaging, "pixel_format", config.imaging.pixel_format);
  config.imaging.use_max_width = read_or(
    imaging, "use_max_width", config.imaging.use_max_width);
  config.imaging.use_max_height = read_or(
    imaging, "use_max_height", config.imaging.use_max_height);
  config.imaging.exposure_auto = read_or(
    imaging, "exposure_auto", config.imaging.exposure_auto);
  config.imaging.exposure_time_us = read_or(
    imaging, "exposure_time_us", config.imaging.exposure_time_us);
  config.imaging.gain_auto = read_or(imaging, "gain_auto", config.imaging.gain_auto);
  config.imaging.gain_db = read_or(imaging, "gain_db", config.imaging.gain_db);
  config.imaging.frame_rate_hz = read_or(
    imaging, "frame_rate_hz", config.imaging.frame_rate_hz);
  return config;
}

}  // namespace vixel_genicam
