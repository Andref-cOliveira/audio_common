// MIT License
//
// Copyright (c) 2024 Miguel Ángel González Santamarta
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#ifndef AUDIO_COMMON__AUDIO_CAPTURER_NODE
#define AUDIO_COMMON__AUDIO_CAPTURER_NODE

#include <atomic>
#include <memory>
#include <mutex>
#include <portaudio.h>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "audio_common_msgs/srv/mic_control.hpp"

namespace audio_common {

/**
 * @brief ROS 2 node that captures audio from a microphone via PortAudio and
 *        publishes it as stamped audio messages.
 *
 * The node can open a PortAudio input stream on construction (if autostart=true)
 * or later via the mic_control service. Then it publishes captured frames
 * continuously inside work().
 *
 * @par ROS 2 Parameters
 * - `format`   (int, default paInt16): PortAudio sample format constant.
 * - `channels` (int, default 1): Number of input audio channels.
 * - `rate`     (int, default 16000): Sample rate in Hz.
 * - `chunk`    (int, default 512): Number of frames per read operation.
 * - `device`   (int, default -1): PortAudio input device index.
 *              -1 selects the system default input device.
 * - `frame_id` (string, default ""): TF frame ID attached to published
 *              message headers.
 * - `autostart` (bool, default true): If true, start capture immediately.
 *
 * @par Services
 * - `mic_control` (audio_common_msgs/srv/MicControl): Start/stop audio capture.
 *
 * @par Publications
 * - `audio` (audio_common_msgs/msg/AudioStamped, SensorDataQoS)
 */
class AudioCapturerNode : public rclcpp::Node {
public:
  /**
   * @brief Construct the node, declare/read parameters.
   *        If autostart=true, opens and starts the PortAudio stream.
   * @throws std::runtime_error if autostart=true and PortAudio stream
   *         open/start fails.
   */
  AudioCapturerNode();

  /**
   * @brief Destructor – stops and closes the PortAudio input stream, then
   *        calls Pa_Terminate().
   */
  ~AudioCapturerNode() override;

  /**
   * @brief Blocking capture loop – reads audio chunks from PortAudio and
   *        publishes them until `rclcpp::ok()` returns false.
   *
   * This method should be called from the node's main thread after
   * construction. It only reads audio when capturing_ is true.
   */
  void work();

  /**
   * @brief Service callback to start or stop audio capture.
   */
  void mic_control_callback(
      const std::shared_ptr<audio_common_msgs::srv::MicControl::Request> req,
      std::shared_ptr<audio_common_msgs::srv::MicControl::Response> res);

private:
  /// @brief Active PortAudio input stream handle.
  PaStream *stream_ = nullptr;

  /// @brief PortAudio sample format (e.g. paInt16, paFloat32).
  int format_;
  /// @brief Number of input audio channels.
  int channels_;
  /// @brief Sample rate in Hz.
  int rate_;
  /// @brief Number of frames captured per read call.
  int chunk_;
  /// @brief TF frame ID used in published message headers.
  std::string frame_id_;

  /// @brief Publisher for captured audio data.
  rclcpp::Publisher<audio_common_msgs::msg::AudioStamped>::SharedPtr audio_pub_;
  /// @brief Service server for mic start/stop.
  rclcpp::Service<audio_common_msgs::srv::MicControl>::SharedPtr mic_srv_;

  /// @brief Whether autostart is enabled.
  bool autostart_;
  /// @brief Current capturing state (atomic for thread safety).
  std::atomic<bool> capturing_;
  /// @brief Mutex for protecting stream operations.
  std::mutex stream_mutex_;

  /// @brief Open and start the PortAudio stream (must hold stream_mutex_).
  void open_stream();
  /// @brief Stop and close the PortAudio stream (must hold stream_mutex_).
  void close_stream();

  /**
   * @brief Read a parameter as a bool, tolerating bool/string/integer types.
   *
   * Launch files often deliver parameter overrides as strings, so a plain
   * ``as_bool()`` can throw. This helper accepts PARAMETER_BOOL,
   * PARAMETER_STRING and PARAMETER_INTEGER and falls back to a default.
   *
   * @param name Parameter name (must already be declared).
   * @param fallback Value returned when the parameter is unset/invalid.
   * @return The resolved boolean value.
   */
  bool read_bool_param(const std::string &name, bool fallback);

  /**
   * @brief Read one chunk of audio samples from the PortAudio stream.
   *
   * @tparam T Sample type that matches the configured PortAudio format
   *           (e.g. @c float, @c int16_t, @c int8_t, @c uint8_t).
   * @param[out] data Vector resized to and filled with @c chunk_ × @c channels_
   *                  samples. Cleared on read failure.
   * @return @c true on success, @c false if PortAudio reported an error.
   */
  template <typename T> bool read_data(std::vector<T> &data);
};

} // namespace audio_common

#endif
