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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <portaudio.h>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "audio_common/audio_capturer_node.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "audio_common_msgs/srv/mic_control.hpp"

using namespace audio_common;
using std::placeholders::_1;
using std::placeholders::_2;

AudioCapturerNode::AudioCapturerNode() : Node("audio_capturer_node"), capturing_(false) {

  // Declare parameters with default values
  this->declare_parameter<int>("format", paInt16);
  this->declare_parameter<int>("channels", 1);
  this->declare_parameter<int>("rate", 16000);
  this->declare_parameter<int>("chunk", 512);
  this->declare_parameter<int>("device", -1);
  this->declare_parameter<std::string>("frame_id", "");
  this->declare_parameter<bool>("autostart", true);

  // Get parameters
  this->format_ = this->get_parameter("format").as_int();
  this->channels_ = this->get_parameter("channels").as_int();
  this->rate_ = this->get_parameter("rate").as_int();
  this->chunk_ = this->get_parameter("chunk").as_int();
  int device = this->get_parameter("device").as_int();
  this->frame_id_ = this->get_parameter("frame_id").as_string();
  this->autostart_ = this->read_bool_param("autostart", true);

  // Initialize PortAudio
  PaError err = Pa_Initialize();
  if (err != paNoError) {
    RCLCPP_ERROR(this->get_logger(), "PortAudio error: %s",
                 Pa_GetErrorText(err));
    throw std::runtime_error("Failed to initialize PortAudio");
  }

  if (this->channels_ <= 0 || this->rate_ <= 0 || this->chunk_ <= 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "Invalid capture parameters: channels=%d, rate=%d, chunk=%d",
                 this->channels_, this->rate_, this->chunk_);
    throw std::runtime_error("Invalid capture parameters");
  }

  PaStreamParameters inputParameters;
  inputParameters.device = (device >= 0) ? device : Pa_GetDefaultInputDevice();

  if (inputParameters.device == paNoDevice) {
    RCLCPP_ERROR(this->get_logger(), "No PortAudio input device available");
    throw std::runtime_error("No PortAudio input device available");
  }

  const PaDeviceInfo *device_info = Pa_GetDeviceInfo(inputParameters.device);
  if (device_info == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Invalid PortAudio input device: %d",
                 inputParameters.device);
    throw std::runtime_error("Invalid PortAudio input device");
  }

  inputParameters.channelCount = this->channels_;
  inputParameters.sampleFormat = this->format_;
  inputParameters.suggestedLatency = device_info->defaultLowInputLatency;
  inputParameters.hostApiSpecificStreamInfo = nullptr;

  // Open and start the stream only if autostart is enabled
  if (this->autostart_) {
    std::lock_guard<std::mutex> lock(this->stream_mutex_);
    PaError open_err = Pa_OpenStream(&this->stream_, &inputParameters,
                                      nullptr, // output parameters (not used)
                                      this->rate_, this->chunk_, paClipOff,
                                      nullptr, nullptr);

    if (open_err != paNoError) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open audio stream: %s",
                   Pa_GetErrorText(open_err));
      throw std::runtime_error("Failed to open PortAudio stream");
    }

    open_err = Pa_StartStream(this->stream_);
    if (open_err != paNoError) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start audio stream: %s",
                   Pa_GetErrorText(open_err));
      Pa_CloseStream(this->stream_);
      this->stream_ = nullptr;
      throw std::runtime_error("Failed to start PortAudio stream");
    }
    this->capturing_ = true;
  }

  this->audio_pub_ =
      this->create_publisher<audio_common_msgs::msg::AudioStamped>(
          "audio", rclcpp::SensorDataQoS());

  // Service to start/stop capture on demand
  this->mic_srv_ = this->create_service<audio_common_msgs::srv::MicControl>(
      "mic_control",
      std::bind(&AudioCapturerNode::mic_control_callback, this, _1, _2));

  RCLCPP_INFO(this->get_logger(), "AudioCapturer node started (autostart=%s)",
              this->autostart_ ? "true" : "false");
}

AudioCapturerNode::~AudioCapturerNode() {
  {
    std::lock_guard<std::mutex> lock(this->stream_mutex_);
    if (this->stream_ != nullptr) {
      Pa_StopStream(this->stream_);
      Pa_CloseStream(this->stream_);
      this->stream_ = nullptr;
    }
  }
  this->capturing_ = false;
  Pa_Terminate();
}

void AudioCapturerNode::open_stream() {
  // Caller must hold stream_mutex_
  if (this->stream_ != nullptr) {
    return;
  }

  int device = this->get_parameter("device").as_int();
  PaStreamParameters inputParameters;
  inputParameters.device = (device >= 0) ? device : Pa_GetDefaultInputDevice();

  if (inputParameters.device == paNoDevice) {
    RCLCPP_ERROR(this->get_logger(), "No PortAudio input device available");
    return;
  }

  const PaDeviceInfo *device_info = Pa_GetDeviceInfo(inputParameters.device);
  if (device_info == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Invalid PortAudio input device: %d",
                 inputParameters.device);
    return;
  }

  inputParameters.channelCount = this->channels_;
  inputParameters.sampleFormat = this->format_;
  inputParameters.suggestedLatency = device_info->defaultLowInputLatency;
  inputParameters.hostApiSpecificStreamInfo = nullptr;

  PaError err = Pa_OpenStream(&this->stream_, &inputParameters,
                              nullptr, // output parameters (not used)
                              this->rate_, this->chunk_, paClipOff, nullptr,
                              nullptr);

  if (err != paNoError) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open audio stream: %s",
                 Pa_GetErrorText(err));
    this->stream_ = nullptr;
    return;
  }

  err = Pa_StartStream(this->stream_);
  if (err != paNoError) {
    RCLCPP_ERROR(this->get_logger(), "Failed to start audio stream: %s",
                 Pa_GetErrorText(err));
    Pa_CloseStream(this->stream_);
    this->stream_ = nullptr;
    return;
  }

  this->capturing_ = true;
}

void AudioCapturerNode::close_stream() {
  // Caller must hold stream_mutex_
  if (this->stream_ != nullptr) {
    Pa_StopStream(this->stream_);
    Pa_CloseStream(this->stream_);
    this->stream_ = nullptr;
  }
  this->capturing_ = false;
}

bool AudioCapturerNode::read_bool_param(const std::string &name,
                                        bool fallback) {
  try {
    auto pv = this->get_parameter(name);
    auto type = pv.get_type();
    if (type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
      return pv.as_bool();
    } else if (type ==
               rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
      std::string s = pv.as_string();
      std::transform(s.begin(), s.end(), s.begin(), ::tolower);
      return (s == "true" || s == "1" || s == "yes" || s == "on");
    } else if (type ==
               rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
      return pv.as_int() != 0;
    }
  } catch (const std::exception &e) {
    RCLCPP_WARN(this->get_logger(),
                "Parameter '%s' not readable as bool (%s); using default '%s'",
                name.c_str(), e.what(), fallback ? "true" : "false");
  }
  return fallback;
}

void AudioCapturerNode::mic_control_callback(
    const std::shared_ptr<audio_common_msgs::srv::MicControl::Request> req,
    std::shared_ptr<audio_common_msgs::srv::MicControl::Response> res) {
  std::lock_guard<std::mutex> lock(this->stream_mutex_);

  try {
    if (req->start) {
      if (this->stream_ == nullptr) {
        this->open_stream();
      }
      if (this->stream_ != nullptr) {
        this->capturing_ = true;
        res->success = true;
        res->message = "Capture started";
        RCLCPP_INFO(this->get_logger(), "Microphone capture started");
      } else {
        res->success = false;
        res->message = "Failed to start capture (no input device or "
                       "PortAudio error)";
        RCLCPP_ERROR(this->get_logger(), "Failed to start microphone capture");
      }
    } else {
      this->close_stream();
      res->success = true;
      res->message = "Capture stopped";
      RCLCPP_INFO(this->get_logger(), "Microphone capture stopped");
    }
  } catch (const std::exception &e) {
    res->success = false;
    res->message = std::string("Exception: ") + e.what();
    RCLCPP_ERROR(this->get_logger(), "mic_control service error: %s",
                 e.what());
  }
}

void AudioCapturerNode::work() {
  while (rclcpp::ok()) {

    // Only read audio while capturing; otherwise idle cheaply
    if (!this->capturing_.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    auto msg = audio_common_msgs::msg::AudioStamped();
    msg.header.frame_id = this->frame_id_;
    msg.header.stamp = this->get_clock()->now();

    bool read_ok = false;
    {
      // Hold the stream mutex while reading so a concurrent mic_control
      // service call cannot close the stream mid-read.
      std::lock_guard<std::mutex> lock(this->stream_mutex_);
      if (this->stream_ == nullptr) {
        // Stream was closed between the check above and acquiring the lock.
        continue;
      }
      switch (this->format_) {
      case paFloat32:
        read_ok = this->read_data<float>(msg.audio.audio_data.float32_data);
        break;
      case paInt32:
        read_ok = this->read_data<int32_t>(msg.audio.audio_data.int32_data);
        break;
      case paInt16:
        read_ok = this->read_data<int16_t>(msg.audio.audio_data.int16_data);
        break;
      case paInt8:
        read_ok = this->read_data<int8_t>(msg.audio.audio_data.int8_data);
        break;
      case paUInt8:
        read_ok = this->read_data<uint8_t>(msg.audio.audio_data.uint8_data);
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Unsupported format");
        continue;
      }
    }

    if (!read_ok) {
      continue;
    }

    msg.audio.info.format = this->format_;
    msg.audio.info.channels = this->channels_;
    msg.audio.info.chunk = this->chunk_;
    msg.audio.info.rate = this->rate_;

    this->audio_pub_->publish(msg);
  }
}

template <typename T> bool AudioCapturerNode::read_data(std::vector<T> &data) {
  data.resize(this->chunk_ * this->channels_);
  PaError err = Pa_ReadStream(this->stream_, data.data(), this->chunk_);

  if (err == paInputOverflowed) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "PortAudio input overflow detected");
  } else if (err != paNoError) {
    RCLCPP_ERROR(this->get_logger(), "PortAudio read error: %s",
                 Pa_GetErrorText(err));
    data.clear();
    return false;
  }

  return true;
}

} // namespace audio_common
