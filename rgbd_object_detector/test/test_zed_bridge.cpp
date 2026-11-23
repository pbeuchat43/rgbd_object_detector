// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include <rgbd_camera_interfaces/zed_detection.hpp>
#include <rgbd_object_detector_interfaces/msg/capture_detections.hpp>
#include <rclcpp/rclcpp.hpp>

#include "rgbd_object_detector/model_profile.hpp"

#include <stdexcept>

extern "C" rgbd_camera::ZedDetectionBridge* rgbd_create_zed_detection_bridge_v1(
    rclcpp::Node&, const rgbd_camera::ZedDetectionSettings&);

namespace {
using CaptureDetections = rgbd_object_detector_interfaces::msg::CaptureDetections;
using rgbd_camera::ZedDetectionFrame;

void require(bool test, const char* reason) {
  if (!test) throw std::runtime_error(reason);
}

CaptureDetections detection(const ZedDetectionFrame& frame, const rgbd_object_detector::ModelProfile& profile) {
  CaptureDetections result;
  result.capture = frame.capture;
  result.calibration_id = frame.calibration_id;
  result.source_width = frame.width;
  result.source_height = frame.height;
  result.model_id = profile.model_id;
  result.model_sha256 = profile.onnx_sha256;
  result.model_profile_sha256 = profile.profile_sha256;
  result.engine_sha256 = std::string(64, 'a');
  result.inference_backend = "test_tensorrt";
  result.detections.header = frame.header;
  return result;
}

void test(const char* profile_path) {
  auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
  auto node = std::make_shared<rclcpp::Node>("test_zed_bridge", options);
  auto boxes = node->create_publisher<CaptureDetections>("boxes", rclcpp::SensorDataQoS().keep_last(1));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  rgbd_camera::ZedDetectionSettings settings;
  settings.mode = "lucid_tracking";
  settings.wait_ms = 100;
  settings.model_profiles = {profile_path};
  settings.box_topics = {"boxes"};
  settings.track_topics = {"tracks"};
  std::unique_ptr<rgbd_camera::ZedDetectionBridge> bridge(rgbd_create_zed_detection_bridge_v1(*node, settings));
  require(boxes->get_intra_process_subscription_count() == 1, "bridge must subscribe to the composed detector");
  const auto profile = rgbd_object_detector::load_model_profile(profile_path);

  ZedDetectionFrame frame;
  frame.capture.source_id = "test_source";
  frame.capture.generation = "test_generation";
  frame.capture.stream_id = "rgbd";
  frame.capture.sequence = 42;
  frame.capture.acquisition_ns = 1;
  frame.capture.received_ns = 2;
  frame.header.frame_id = "left_optical";
  frame.calibration_id = "test_calibration";
  frame.width = 1280;
  frame.height = 720;
  auto delayed = detection(frame, profile);
  bridge->arm(frame);
  auto timeout = bridge->await_boxes();
  require(timeout.size() == 1 && !timeout.front(), "missing result must time out");

  ++frame.capture.sequence;
  ++frame.capture.acquisition_ns;
  ++frame.capture.received_ns;
  bridge->arm(frame);
  boxes->publish(delayed);
  executor.spin_some();
  auto wrong_capture_time = detection(frame, profile);
  ++wrong_capture_time.capture.received_ns;
  boxes->publish(wrong_capture_time);
  executor.spin_some();
  auto next_result = bridge->await_boxes();
  require(next_result.size() == 1 && !next_result.front(), "late or mismatched capture must not satisfy next grab");

  frame.capture.generation = "new_generation";
  ++frame.capture.acquisition_ns;
  ++frame.capture.received_ns;
  bridge->arm(frame);
  auto empty = detection(frame, profile);
  boxes->publish(empty);
  executor.spin_some();
  auto success = bridge->await_boxes();
  require(success.size() == 1 && success.front() && success.front()->boxes.empty(), "exact empty detection is successful");

  ++frame.capture.sequence;
  ++frame.capture.acquisition_ns;
  ++frame.capture.received_ns;
  bridge->arm(frame);
  auto visible = detection(frame, profile);
  vision_msgs::msg::Detection2D box;
  box.header = frame.header;
  box.bbox.center.position.x = 20;
  box.bbox.center.position.y = 30;
  box.bbox.size_x = 10;
  box.bbox.size_y = 20;
  box.results.resize(1);
  box.results.front().hypothesis.class_id = profile.classes.back();
  box.results.front().hypothesis.score = 0.75;
  visible.detections.detections.push_back(box);
  boxes->publish(visible);
  executor.spin_some();
  success = bridge->await_boxes();
  require(success.front() && success.front()->boxes.size() == 1, "exact visible detection is successful");
  const auto& result = success.front()->boxes.front();
  require(result.x1 == 15 && result.x2 == 25 && result.y1 == 20 && result.y2 == 40 && result.score == 0.75 &&
          result.label == int(profile.classes.size() - 1), "bridge must retain native source box and model class index");
  bridge->cancel();
  bridge->arm(frame);
  require(!bridge->await_boxes().front(), "shutdown must close the handoff");
}
}  // namespace

int main(int argc, char** argv) {
  require(argc == 2, "model profile required");
  rclcpp::init(0, nullptr);
  test(argv[1]);
  rclcpp::shutdown();
}
