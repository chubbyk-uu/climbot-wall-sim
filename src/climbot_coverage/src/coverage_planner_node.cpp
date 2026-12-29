// Copyright 2026 jerry
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "climbot_coverage/coverage_geometry.hpp"
#include "climbot_interfaces/msg/coverage_config.hpp"
#include "climbot_interfaces/msg/coverage_task.hpp"
#include "climbot_interfaces/srv/configure_coverage.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace climbot_coverage
{
namespace
{

geometry_msgs::msg::Point markerPoint(const Point2 & point, double height)
{
  geometry_msgs::msg::Point output;
  output.x = point.x;
  output.y = point.y;
  output.z = height;
  return output;
}

geometry_msgs::msg::Point32 polygonPoint(const Point2 & point)
{
  geometry_msgs::msg::Point32 output;
  output.x = static_cast<float>(point.x);
  output.y = static_cast<float>(point.y);
  return output;
}

geometry_msgs::msg::Quaternion yawQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion output;
  output.z = std::sin(0.5 * yaw);
  output.w = std::cos(0.5 * yaw);
  return output;
}

visualization_msgs::msg::Marker lineMarker(
  const Polygon & polygon, const std_msgs::msg::Header & header, int id,
  const std::string & marker_namespace, float red, float green, float blue,
  double height)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = marker_namespace;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.035;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 1.0F;
  for (const auto & point : polygon) {
    marker.points.push_back(markerPoint(point, height));
  }
  if (!polygon.empty()) {
    marker.points.push_back(markerPoint(polygon.front(), height));
  }
  return marker;
}

visualization_msgs::msg::Marker dashedLineMarker(
  const Polygon & polygon, const std_msgs::msg::Header & header, int id,
  const std::string & marker_namespace, float red, float green, float blue,
  double height)
{
  auto marker = lineMarker(
    {}, header, id, marker_namespace, red, green, blue, height);
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  // RViz has no dashed LINE_STRIP type.  Emit short line pairs instead so the
  // physical boundary remains visibly distinct from the operator's solid
  // coverage boundary at every zoom level.
  constexpr double dash_length = 0.12;
  constexpr double gap_length = 0.08;
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const auto & first = polygon[index];
    const auto & second = polygon[(index + 1U) % polygon.size()];
    const double dx = second.x - first.x;
    const double dy = second.y - first.y;
    const double length = std::hypot(dx, dy);
    for (std::size_t dash_index = 0U;; ++dash_index) {
      const double start = static_cast<double>(dash_index) * (dash_length + gap_length);
      if (start >= length) {
        break;
      }
      const double end = std::min(length, start + dash_length);
      marker.points.push_back(markerPoint(
          {first.x + dx * start / length, first.y + dy * start / length}, height));
      marker.points.push_back(markerPoint(
          {first.x + dx * end / length, first.y + dy * end / length}, height));
    }
  }
  return marker;
}

visualization_msgs::msg::Marker cameraCoverageMarker(
  const std::vector<Point2> & path, const std_msgs::msg::Header & header,
  double detection_width, double detection_length, double forward_offset,
  double height)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = "camera_coverage";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = marker.scale.y = marker.scale.z = 1.0;
  marker.color.r = 1.0F;
  marker.color.g = 0.82F;
  marker.color.b = 0.05F;
  marker.color.a = 0.20F;
  for (std::size_t index = 0; index + 1U < path.size(); index += 2U) {
    const auto & first = path[index];
    const auto & second = path[index + 1U];
    const double dx = second.x - first.x;
    const double dy = second.y - first.y;
    const double length = std::hypot(dx, dy);
    if (length <= 1e-9) {
      continue;
    }
    const Point2 tangent{dx / length, dy / length};
    const Point2 normal{-tangent.y, tangent.x};
    const Point2 sensor_first{
      first.x + forward_offset * tangent.x,
      first.y + forward_offset * tangent.y};
    const Point2 sensor_second{
      second.x + forward_offset * tangent.x,
      second.y + forward_offset * tangent.y};
    const Point2 corners[4]{
      {sensor_first.x - 0.5 * detection_length * tangent.x +
        0.5 * detection_width * normal.x,
        sensor_first.y - 0.5 * detection_length * tangent.y +
        0.5 * detection_width * normal.y},
      {sensor_first.x - 0.5 * detection_length * tangent.x -
        0.5 * detection_width * normal.x,
        sensor_first.y - 0.5 * detection_length * tangent.y -
        0.5 * detection_width * normal.y},
      {sensor_second.x + 0.5 * detection_length * tangent.x -
        0.5 * detection_width * normal.x,
        sensor_second.y + 0.5 * detection_length * tangent.y -
        0.5 * detection_width * normal.y},
      {sensor_second.x + 0.5 * detection_length * tangent.x +
        0.5 * detection_width * normal.x,
        sensor_second.y + 0.5 * detection_length * tangent.y +
        0.5 * detection_width * normal.y}};
    for (const int corner : {0, 1, 2, 0, 2, 3}) {
      marker.points.push_back(markerPoint(corners[corner], height));
    }
  }
  return marker;
}

}  // namespace

class CoveragePlannerNode : public rclcpp::Node
{
public:
  CoveragePlannerNode()
  : Node("coverage_planner")
  {
    frame_id_ = declare_parameter("frame_id", "odom");
    region_type_ = declare_parameter("region_type", "rectangle");
    input_mode_ = declare_parameter("input_mode", "parameters");
    sweep_direction_ = declare_parameter("sweep_direction", "horizontal");
    start_corner_ = declare_parameter("start_corner", "lower_left");
    lower_left_ = pointParameter("lower_left", {-3.0, 0.5});
    upper_right_ = pointParameter("upper_right", {3.0, 6.5});
    lower_right_ = pointParameter("lower_right", {3.0, 0.5});
    task_id_ = declare_parameter("task_id", "coverage-task");
    detection_width_ = declare_parameter("detection_width", 0.50);
    detection_length_ = declare_parameter("detection_length", 0.01);
    detection_forward_offset_ = declare_parameter("detection_forward_offset", 0.0);
    detection_edge_overlap_ = declare_parameter("detection_edge_overlap", 0.0);
    overlap_ratio_ = declare_parameter("overlap_ratio", 0.20);
    // The execution controller can move briefly along gravity both while a
    // scan-end turn settles (down) and while it pre-compensates the next turn
    // (up).  This is a route-planning envelope, not an extra wall clearance:
    // it only changes a selected region where that envelope reaches the hard
    // wall-safe boundary.  0.10 m covers the calibrated 73.8 mm 180 degree
    // turn drop, the 20 mm runtime boundary tolerance, and measurement room.
    maneuver_boundary_margin_ = declare_parameter("maneuver_boundary_margin_m", 0.10);
    maneuver_drift_direction_ = pointParameter("maneuver_drift_direction", {0.0, -1.0});
    const auto robot_geometry = declare_parameter("robot_geometry", std::string("vacuum_chassis"));
    if (robot_geometry != "vacuum_chassis") {
      throw std::invalid_argument("robot_geometry must be vacuum_chassis");
    }
    robot_length_ = declare_parameter("robot_length", -1.0);
    robot_width_ = declare_parameter("robot_width", -1.0);
    edge_clearance_ = declare_parameter("edge_clearance", -1.0);
    wall_width_ = declare_parameter("wall_width", -1.0);
    wall_height_ = declare_parameter("wall_height", -1.0);
    // Pitch of the reference grid drawn over the wall in RViz, matching the
    // one painted on the wall face in Gazebo. The launch injects it from the
    // wall description and not from the wall_grid_spacing launch argument:
    // that argument is for keeping the painted grid out of photographs, and
    // this overlay is never photographed. Unticking the display is its switch.
    // 0 publishes nothing, which is what a wall description with no grid asks
    // for.
    wall_grid_spacing_ = declare_parameter("wall_grid_spacing", 1.0);
    path_height_ = declare_parameter("path_height", 0.06);
    bottom_warning_tolerance_ = declare_parameter("bottom_warning_tolerance", 0.05);
    // Zero means report the predicted coverage without rejecting a safe route.
    // A deployment that has a contractual coverage floor can set a positive
    // value, but the default workflow prioritises the operator's drive limit.
    minimum_nominal_coverage_ratio_ = declare_parameter(
      "minimum_nominal_coverage_ratio", 0.0);
    top_edge_scan_ = declare_parameter("top_edge_scan", "never");
    validatePhysicalParameters();
    row_spacing_ = detection_width_ * (1.0 - overlap_ratio_);
    // The robot turns in place at waypoints, so the inset must contain its
    // footprint at every yaw, not only while aligned with a scan line.
    safety_margin_ = 0.5 * std::hypot(robot_length_, robot_width_) + edge_clearance_;

    path_publisher_ = create_publisher<nav_msgs::msg::Path>(
      "/coverage/path", rclcpp::QoS(1).reliable().transient_local());
    task_publisher_ = create_publisher<climbot_interfaces::msg::CoverageTask>(
      "/coverage/task", rclcpp::QoS(1).reliable().transient_local());
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/coverage/markers", rclcpp::QoS(1).transient_local());
    // Its own topic rather than another namespace inside /coverage/markers:
    // the grid is scenery an operator turns on and off while looking at a
    // plan, and a display can only be ticked off as a whole.
    grid_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/coverage/wall_grid", rclcpp::QoS(1).transient_local());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "/coverage/status", rclcpp::QoS(1).transient_local());
    config_publisher_ = create_publisher<climbot_interfaces::msg::CoverageConfig>(
      "/coverage/config", rclcpp::QoS(1).reliable().transient_local());
    clicked_point_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/clicked_point", 10,
      std::bind(&CoveragePlannerNode::clickedPointCallback, this, std::placeholders::_1));
    clear_service_ = create_service<std_srvs::srv::Trigger>(
      "/coverage/clear_points",
      std::bind(
        &CoveragePlannerNode::clearPoints, this, std::placeholders::_1,
        std::placeholders::_2));
    replan_service_ = create_service<std_srvs::srv::Trigger>(
      "/coverage/replan",
      std::bind(
        &CoveragePlannerNode::replan, this, std::placeholders::_1,
        std::placeholders::_2));
    configure_service_ = create_service<climbot_interfaces::srv::ConfigureCoverage>(
      "/coverage/configure",
      std::bind(
        &CoveragePlannerNode::configure, this, std::placeholders::_1,
        std::placeholders::_2));
    publishConfig();
    publishWallGrid();

    if (input_mode_ == "parameters") {
      planFromPoints();
    } else {
      publishStatus("Waiting for RViz points: A=lower-left, B=upper-right" +
        std::string(region_type_ == "trapezoid" ? ", C=lower-right." : "."));
      publishTask(emptyTask());
      publishMarkers({}, {});
    }
    // RViz clears its displays on a clock rollback or manual Reset, while
    // its subscriptions remain connected. Transient-local history is therefore
    // insufficient. Refresh cached visuals only, never the executable task.
    visual_refresh_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {refreshVisuals();});
  }

private:
  /// Reject a number that is not a number, before anything compares it.
  ///
  /// NaN fails every comparison rather than any of them, so `value <= 0.0` and
  /// `value >= 1.0` are both false for it and a bad parameter walks straight
  /// through validation. Measured with detection_width:=nan: the planner
  /// starts, plans nothing, publishes an empty task and reports 0% coverage.
  /// It fails closed, which is the right direction, but it presents as a
  /// planning fault and sends whoever is looking at the geometry instead of at
  /// the number they typed.
  static void requireFinite(const char * name, double value)
  {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(std::string(name) + " must be a finite number.");
    }
  }

  void validatePhysicalParameters() const
  {
    if (task_id_.empty()) {
      throw std::invalid_argument("task_id cannot be empty.");
    }
    requireFinite("detection_width", detection_width_);
    requireFinite("detection_length", detection_length_);
    requireFinite("detection_forward_offset", detection_forward_offset_);
    requireFinite("detection_edge_overlap", detection_edge_overlap_);
    requireFinite("overlap_ratio", overlap_ratio_);
    requireFinite("maneuver_boundary_margin_m", maneuver_boundary_margin_);
    requireFinite("maneuver_drift_direction.x", maneuver_drift_direction_.x);
    requireFinite("maneuver_drift_direction.y", maneuver_drift_direction_.y);
    requireFinite("minimum_nominal_coverage_ratio", minimum_nominal_coverage_ratio_);
    requireFinite("robot_length", robot_length_);
    requireFinite("robot_width", robot_width_);
    requireFinite("edge_clearance", edge_clearance_);
    requireFinite("wall_width", wall_width_);
    requireFinite("wall_height", wall_height_);
    requireFinite("wall_grid_spacing", wall_grid_spacing_);
    if (detection_width_ <= 0.0 || detection_length_ <= 0.0) {
      throw std::invalid_argument("Detection footprint dimensions must be positive.");
    }
    if (detection_forward_offset_ < 0.0) {
      throw std::invalid_argument("detection_forward_offset must be non-negative.");
    }
    if (detection_edge_overlap_ < 0.0) {
      throw std::invalid_argument("detection_edge_overlap must be non-negative.");
    }
    if (overlap_ratio_ < 0.0 || overlap_ratio_ >= 1.0) {
      throw std::invalid_argument("overlap_ratio must be within [0, 1).");
    }
    if (maneuver_boundary_margin_ < 0.0) {
      throw std::invalid_argument("maneuver_boundary_margin_m must be non-negative.");
    }
    if (maneuver_boundary_margin_ > 0.0 &&
      std::hypot(maneuver_drift_direction_.x, maneuver_drift_direction_.y) <= 1e-9)
    {
      throw std::invalid_argument(
              "maneuver_drift_direction must be non-zero when maneuver_boundary_margin_m is positive.");
    }
    if (minimum_nominal_coverage_ratio_ < 0.0 ||
      minimum_nominal_coverage_ratio_ > 1.0)
    {
      throw std::invalid_argument(
              "minimum_nominal_coverage_ratio must be within [0, 1].");
    }
    if (top_edge_scan_ != "auto" && top_edge_scan_ != "always" &&
      top_edge_scan_ != "never")
    {
      throw std::invalid_argument("top_edge_scan must be auto, always, or never.");
    }
    if (robot_length_ <= 0.0 || robot_width_ <= 0.0 || edge_clearance_ < 0.0) {
      throw std::invalid_argument(
              "Robot dimensions must be positive and edge_clearance non-negative.");
    }
    if (wall_width_ <= 0.0 || wall_height_ <= 0.0) {
      throw std::invalid_argument("Wall dimensions must be positive.");
    }
    if (sweep_direction_ != "horizontal" && sweep_direction_ != "vertical") {
      throw std::invalid_argument("Sweep direction must be horizontal or vertical.");
    }
  }

  Point2 pointParameter(const std::string & name, const std::vector<double> & default_value)
  {
    const auto values = declare_parameter(name, default_value);
    if (values.size() != 2) {
      throw std::invalid_argument(name + " must contain exactly two coordinates.");
    }
    requireFinite(name.c_str(), values[0]);
    requireFinite(name.c_str(), values[1]);
    return {values[0], values[1]};
  }

  void publishStatus(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    status_publisher_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr message)
  {
    if (input_mode_ != "rviz") {
      return;
    }
    if (message->header.frame_id != frame_id_) {
      publishStatus(
        "Rejected clicked point: expected frame " + frame_id_ + ", received " +
        message->header.frame_id + ".");
      return;
    }
    const Polygon clicked{{message->point.x, message->point.y}};
    if (!containsConvexPolygon(wallSafeRegion(), clicked)) {
      publishStatus(
        "Rejected clicked point: it lies outside the green wall-safe region.");
      return;
    }
    const std::size_t required_points = requiredPoints();
    if (clicked_points_.size() >= required_points) {
      clicked_points_.clear();
    }
    clicked_points_.push_back({message->point.x, message->point.y});
    publishTask(emptyTask());
    publishMarkers({}, {});
    // The coordinates are logged so a mirrored or rotated RViz camera is
    // visible immediately instead of surfacing later as a geometry error.
    const std::vector<std::string> roles{"A lower-left", "B upper-right", "C lower-right"};
    // requiredPoints() returns 2 or 3 today, so the index is always in range;
    // at() rather than [] so that a fourth shape needing a fourth point fails
    // where it is introduced instead of reading past this vector.
    const std::size_t role = clicked_points_.size() - 1U;
    std::ostringstream accepted;
    accepted << "Accepted point " << clicked_points_.size() << " of " << required_points <<
      " (" << (role < roles.size() ? roles.at(role) : std::string("unnamed")) <<
      ") at " << frame_id_ << " (" <<
      message->point.x << ", " << message->point.y << ").";
    publishStatus(accepted.str());
    if (clicked_points_.size() == required_points) {
      applySelectedPoints();
      planFromPoints();
    }
    publishConfig();
  }

  std::size_t requiredPoints() const
  {
    return region_type_ == "trapezoid" ? 3U : 2U;
  }

  // The single place that decides whether a replan can be accepted, so the
  // panel's greying, the service response and the replan guard can never
  // disagree with each other.
  std::string planBlockedReason() const
  {
    if (input_mode_ != "rviz") {
      return {};
    }
    const std::size_t required = requiredPoints();
    if (clicked_points_.size() < required) {
      std::ostringstream reason;
      reason << "Select " << (required - clicked_points_.size()) << " more point" <<
        (required - clicked_points_.size() == 1U ? "" : "s") << " for a " <<
        region_type_ << " (" << clicked_points_.size() << " of " << required << ").";
      return reason.str();
    }
    return {};
  }

  climbot_interfaces::msg::CoverageConfig currentConfig(const std::string & note) const
  {
    climbot_interfaces::msg::CoverageConfig config;
    config.header.stamp = now();
    config.header.frame_id = frame_id_;
    config.region_type = region_type_;
    config.sweep_direction = sweep_direction_;
    config.input_mode = input_mode_;
    config.required_points = static_cast<uint8_t>(requiredPoints());
    config.selected_points = static_cast<uint8_t>(
      std::min<std::size_t>(clicked_points_.size(), 255U));
    const std::string blocked = planBlockedReason();
    config.can_plan = blocked.empty();
    config.message = note.empty() ? blocked : note;
    return config;
  }

  void publishConfig(const std::string & note = {})
  {
    config_publisher_->publish(currentConfig(note));
  }

  void configure(
    const std::shared_ptr<climbot_interfaces::srv::ConfigureCoverage::Request> request,
    std::shared_ptr<climbot_interfaces::srv::ConfigureCoverage::Response> response)
  {
    // An empty field means "leave this one alone", so a panel changing only the
    // sweep direction cannot clobber a shape someone else just set.
    const std::string region = request->region_type.empty() ?
      region_type_ : request->region_type;
    const std::string sweep = request->sweep_direction.empty() ?
      sweep_direction_ : request->sweep_direction;
    if (region != "rectangle" && region != "trapezoid") {
      response->success = false;
      response->message = "region_type must be rectangle or trapezoid, received '" +
        region + "'.";
      response->config = currentConfig(response->message);
      return;
    }
    if (sweep != "horizontal" && sweep != "vertical") {
      response->success = false;
      response->message = "sweep_direction must be horizontal or vertical, received '" +
        sweep + "'.";
      response->config = currentConfig(response->message);
      return;
    }
    const bool unchanged = region == region_type_ && sweep == sweep_direction_;
    const bool shape_changed = region != region_type_;
    region_type_ = region;
    sweep_direction_ = sweep;
    // Refresh the persistent safety boundary and selected point markers while
    // the operator is midway through configuring a task.
    publishMarkers({}, {});

    std::ostringstream note;
    note << (unchanged ? "Configuration unchanged: " : "Configuration set to ") <<
      sweep << " " << region << ".";
    // A shape change keeps the points; see the withdrawal below for why.
    const std::string blocked = planBlockedReason();
    if (!blocked.empty()) {
      note << " " << blocked;
      response->success = true;
      response->message = note.str();
      response->config = currentConfig(response->message);
      publishConfig(response->message);
      publishStatus(response->message);
      return;
    }
    // A shape change never builds a preview on its own, even when the points
    // already in hand would be enough for the new shape. Going from trapezoid
    // to rectangle silently reinterpreted three clicks as two and drew a
    // different trajectory, which reads as the drop-down having planned
    // something nobody asked for. The points survive - clearing them would
    // punish a mis-click on a drop-down, and A and B mean the same corner in
    // both shapes - but the trajectory is withdrawn until the operator either
    // finishes selecting or asks for a replan.
    if (shape_changed && input_mode_ == "rviz") {
      publishTask(emptyTask());
      publishMarkers({}, {});
      last_error_.clear();
      note << " Preview withdrawn: press Replan to rebuild it from the " <<
        clicked_points_.size() << " selected point" <<
        (clicked_points_.size() == 1U ? "" : "s") <<
        ", or clear them and select again.";
      response->success = true;
      response->message = note.str();
      response->config = currentConfig(response->message);
      publishConfig(response->message);
      publishStatus(response->message);
      return;
    }
    if (input_mode_ == "rviz" && clicked_points_.size() > requiredPoints()) {
      note << " Using the first " << requiredPoints() << " of " <<
        clicked_points_.size() << " selected points.";
    }
    if (!unchanged || input_mode_ != "rviz") {
      applySelectedPoints();
      planFromPoints();
    }
    response->success = true;
    response->message = note.str() + " " + (last_error_.empty() ?
      std::string("Preview regenerated.") : "Planning failed: " + last_error_);
    response->config = currentConfig(response->message);
    publishConfig(response->message);
  }

  void applySelectedPoints()
  {
    if (input_mode_ != "rviz" || clicked_points_.size() < requiredPoints()) {
      return;
    }
    lower_left_ = clicked_points_[0];
    upper_right_ = clicked_points_[1];
    if (requiredPoints() == 3U) {
      lower_right_ = clicked_points_[2];
    }
  }

  void clearPoints(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    clicked_points_.clear();
    publishTask(emptyTask());
    publishMarkers({}, {});
    response->success = true;
    response->message = "Clicked points cleared.";
    publishStatus(response->message);
    publishConfig();
  }

  void replan(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    // The corners keep their configured values in rviz mode until enough
    // points are clicked, and clearing the selection does not reset them.
    // Replanning from those would hand the operator a startable task over a
    // region nobody selected.
    const std::string blocked = planBlockedReason();
    if (!blocked.empty()) {
      response->success = false;
      response->message = blocked;
      publishStatus(response->message);
      publishConfig(response->message);
      return;
    }
    // A shape change can leave the newest clicks unapplied, so adopt them here
    // rather than replanning the region a previous shape happened to store.
    applySelectedPoints();
    response->success = planFromPoints();
    response->message = response->success ? "Coverage path regenerated." : last_error_;
    publishConfig();
  }

  bool planFromPoints()
  {
    try {
      RegionResult region;
      if (region_type_ == "rectangle") {
        region = makeRectangle(lower_left_, upper_right_);
      } else if (region_type_ == "trapezoid") {
        region = makeIsoscelesTrapezoid(lower_left_, upper_right_, lower_right_);
      } else {
        throw std::invalid_argument("region_type must be rectangle or trapezoid.");
      }
      const auto wall_safe = wallSafeRegion();
      if (!containsConvexPolygon(wall_safe, region.polygon)) {
        throw std::invalid_argument(
                "Requested robot drive region lies outside the green wall-safe region.");
      }
      const double drift_norm = std::hypot(
        maneuver_drift_direction_.x, maneuver_drift_direction_.y);
      const Point2 envelope_translation = maneuver_boundary_margin_ <= 0.0 ?
        Point2{} : Point2{
        maneuver_boundary_margin_ * maneuver_drift_direction_.x / drift_norm,
        maneuver_boundary_margin_ * maneuver_drift_direction_.y / drift_norm};
      const Polygon maneuver_safe = insetConvexPolygonForSymmetricTranslation(
        wall_safe, envelope_translation);
      const Polygon route_region = intersectConvexPolygons(region.polygon, maneuver_safe);
      auto path = generateFootprintAwareBoustrophedonPath(
        route_region, route_region, detection_width_, row_spacing_,
        sweep_direction_, start_corner_);
      double coverage_ratio = sampledCoverageRatio(
        region.polygon, path, detection_width_, detection_length_, 300,
        detection_forward_offset_);
      const std::string finishing_scan =
        appendTopEdgeFinishingScan(route_region, route_region, path, coverage_ratio);
      if (minimum_nominal_coverage_ratio_ > 0.0 &&
        coverage_ratio < minimum_nominal_coverage_ratio_)
      {
        std::ostringstream reason;
        reason << "Maneuver-safe route's nominal detection footprint covers " <<
          coverage_ratio * 100.0 <<
          " percent, below the required " << minimum_nominal_coverage_ratio_ * 100.0 <<
          " percent after reserving " << maneuver_boundary_margin_ * 1000.0 <<
          " mm for turn motion near the hard boundary. Shrink the selected region, "
          "expand motion_region, or use a compatible sweep direction.";
        throw std::invalid_argument(reason.str());
      }
      publishTask(makeTask(region.polygon, wall_safe, path));
      publishMarkers(region.polygon, path);
      std::ostringstream status;
      status << "Generated " << sweep_direction_ << " " << region_type_ <<
        " coverage path with " << path.size() << " waypoints; row spacing <= " <<
        row_spacing_ << " m, selected-drive-region camera coverage " <<
        coverage_ratio * 100.0 << "% and wall safety margin " << safety_margin_ << " m.";
      const double route_area_change = std::abs(polygonArea(region.polygon)) -
        std::abs(polygonArea(route_region));
      if (route_area_change > 1e-8) {
        status << " Reserved a " << maneuver_boundary_margin_ * 1000.0 <<
          " mm bidirectional maneuver envelope along drift direction (" <<
          maneuver_drift_direction_.x << ", " << maneuver_drift_direction_.y <<
          "); scan endpoints near the hard boundary were moved inward.";
      }
      if (!finishing_scan.empty()) {
        status << " " << finishing_scan;
      }
      if (region.bottom_height_correction > bottom_warning_tolerance_) {
        status << " Bottom clicks differed by " << region.bottom_height_correction <<
          " m and were corrected to their mean height.";
      }
      last_error_.clear();
      publishStatus(status.str());
      return true;
    } catch (const std::exception & exception) {
      last_error_ = exception.what();
      publishTask(emptyTask());
      publishMarkers({}, {});
      publishStatus("Planning failed: " + last_error_);
      return false;
    }
  }

  // Appends the finishing scan when the mode asks for it, updating the path and
  // the predicted coverage in place.  Returns what to tell the operator, or an
  // empty string when nothing was added.
  std::string appendTopEdgeFinishingScan(
    const Polygon & coverage_region, const Polygon & motion,
    std::vector<Point2> & path, double & coverage_ratio)
  {
    if (top_edge_scan_ == "never" || path.empty()) {
      return {};
    }
    // A horizontal sweep places its topmost line half a footprint below the top
    // edge already, so a finishing line there would duplicate it exactly.
    if (sweep_direction_ != "vertical") {
      return top_edge_scan_ == "always" ?
             "Top-edge scan skipped: a horizontal sweep already tops out on the edge." :
             std::string{};
    }
    if (top_edge_scan_ == "auto" && coverage_ratio >= minimum_nominal_coverage_ratio_) {
      return {};
    }
    const auto finishing = makeTopEdgeFinishingScan(
      coverage_region, motion, path.back());
    if (finishing.empty()) {
      return "Top-edge scan skipped: the finishing line does not fit in motion_region.";
    }
    const double before = coverage_ratio;
    std::vector<Point2> extended = path;
    extended.insert(extended.end(), finishing.begin(), finishing.end());
    const double after = sampledCoverageRatio(
      coverage_region, extended, detection_width_, detection_length_, 300,
      detection_forward_offset_);
    path = std::move(extended);
    coverage_ratio = after;
    std::ostringstream note;
    note << "Added a top-edge finishing scan: nominal coverage " << before * 100.0 <<
      "% -> " << after * 100.0 << "%.";
    return note.str();
  }

  climbot_interfaces::msg::CoverageTask emptyTask()
  {
    climbot_interfaces::msg::CoverageTask task;
    task.header.stamp = now();
    task.header.frame_id = frame_id_;
    task.task_id = task_id_;
    task.revision = ++revision_;
    task.sweep_direction = sweep_direction_ == "horizontal" ?
      climbot_interfaces::msg::CoverageTask::SWEEP_HORIZONTAL :
      climbot_interfaces::msg::CoverageTask::SWEEP_VERTICAL;
    task.detection_width = detection_width_;
    task.detection_length = detection_length_;
    task.detection_forward_offset = detection_forward_offset_;
    return task;
  }

  geometry_msgs::msg::Polygon polygonMessage(const Polygon & polygon) const
  {
    geometry_msgs::msg::Polygon message;
    for (const auto & point : polygon) {
      message.points.push_back(polygonPoint(point));
    }
    return message;
  }

  Polygon wallSafeRegion() const
  {
    // The work frame's origin is the wall's lower-left corner, so the surface
    // is the first quadrant and no region coordinate is ever negative.
    const RegionResult wall = makeRectangle(
      {0.0, 0.0}, {wall_width_, wall_height_});
    return insetConvexPolygon(wall.polygon, safety_margin_);
  }

  climbot_interfaces::msg::CoverageTask makeTask(
    const Polygon & original, const Polygon & effective,
    const std::vector<Point2> & points)
  {
    auto task = emptyTask();
    task.coverage_region = polygonMessage(original);
    task.motion_region = polygonMessage(effective);
    for (std::size_t index = 0; index < points.size(); ++index) {
      const auto & point = points[index];
      geometry_msgs::msg::Pose pose;
      pose.position.x = point.x;
      pose.position.y = point.y;
      if (points.size() > 1U) {
        const std::size_t other = index + 1U < points.size() ? index + 1U : index - 1U;
        const double direction = index + 1U < points.size() ? 1.0 : -1.0;
        const double delta_x = direction * (points[other].x - point.x);
        const double delta_y = direction * (points[other].y - point.y);
        pose.orientation = yawQuaternion(std::atan2(delta_y, delta_x));
      } else {
        pose.orientation.w = 1.0;
      }
      task.waypoints.push_back(pose);
      if (index + 1U < points.size()) {
        task.segment_types.push_back(index % 2U == 0U ?
          climbot_interfaces::msg::CoverageTask::SEGMENT_SCAN :
          climbot_interfaces::msg::CoverageTask::SEGMENT_TRANSITION);
      }
    }
    return task;
  }

  void publishTask(const climbot_interfaces::msg::CoverageTask & task)
  {
    nav_msgs::msg::Path path;
    path.header = task.header;
    for (const auto & waypoint : task.waypoints) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose = waypoint;
      pose.pose.position.z = path_height_;
      path.poses.push_back(pose);
    }
    task_publisher_->publish(task);
    cached_path_ = path;
    path_publisher_->publish(path);
  }

  /// Build the wall reference grid on its own display topic.
  ///
  /// Same pitch and the same lines as the grid painted on the wall face in
  /// Gazebo, so a coordinate read off one view is the coordinate in the other.
  /// It is drawn whatever the painted grid is doing, which is the point: a
  /// photography run takes the grid off the wall and the operator watching it
  /// still has one to plan against. Cache its geometry for inexpensive display
  /// recovery; the heartbeat neither replans nor publishes another task.
  void publishWallGrid()
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    if (wall_grid_spacing_ > 0.0) {
      std_msgs::msg::Header header;
      header.stamp = now();
      header.frame_id = frame_id_;
      visualization_msgs::msg::Marker grid;
      grid.header = header;
      grid.ns = "wall_grid";
      grid.id = 0;
      grid.type = visualization_msgs::msg::Marker::LINE_LIST;
      grid.action = visualization_msgs::msg::Marker::ADD;
      grid.pose.orientation.w = 1.0;
      grid.scale.x = 0.015;
      grid.color.r = 0.55F;
      grid.color.g = 0.58F;
      grid.color.b = 0.62F;
      grid.color.a = 0.9F;
      // Clear of the translucent wall slab below and of the region outlines
      // above, so it never fights either for the same pixels.
      const double height = 0.004;
      // The rule the wall face is painted with, in climbot_wall.sdf.xacro:
      // lines at whole multiples of the spacing measured from the work frame's
      // origin, which is the wall's lower-left corner, and only the interior
      // ones. The epsilon keeps a line off the far edge when the span divides
      // exactly, which is the ordinary case - 10 m at 1 m pitch is nine lines.
      const auto interior = [this](double span) {
          return static_cast<int>((span - 1e-9) / wall_grid_spacing_);
        };
      for (int index = 1; index <= interior(wall_width_); ++index) {
        const double x = index * wall_grid_spacing_;
        grid.points.push_back(markerPoint(Point2{x, 0.0}, height));
        grid.points.push_back(markerPoint(Point2{x, wall_height_}, height));
      }
      for (int index = 1; index <= interior(wall_height_); ++index) {
        const double y = index * wall_grid_spacing_;
        grid.points.push_back(markerPoint(Point2{0.0, y}, height));
        grid.points.push_back(markerPoint(Point2{wall_width_, y}, height));
      }
      markers.markers.push_back(grid);
    }
    cached_grid_ = markers;
    grid_publisher_->publish(markers);
  }

  /// The green dashed wall-safe boundary is visible before clicking.  Orange
  /// is the selected robot drive region, blue is the base_link route inside
  /// it, and the yellow translucent strips are derived camera coverage.
  void publishMarkers(
    const Polygon & original,
    const std::vector<Point2> & path)
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id_;

    visualization_msgs::msg::Marker wall;
    wall.header = header;
    wall.ns = "wall";
    wall.id = 0;
    wall.type = visualization_msgs::msg::Marker::CUBE;
    wall.action = visualization_msgs::msg::Marker::ADD;
    // Centre of a surface that now runs from the origin, not across it.
    wall.pose.position.x = 0.5 * wall_width_;
    wall.pose.position.y = 0.5 * wall_height_;
    wall.pose.position.z = -0.02;
    wall.pose.orientation.w = 1.0;
    wall.scale.x = wall_width_;
    wall.scale.y = wall_height_;
    wall.scale.z = 0.02;
    wall.color.r = 0.45F;
    wall.color.g = 0.48F;
    wall.color.b = 0.52F;
    wall.color.a = 0.35F;
    markers.markers.push_back(wall);

    if (!original.empty()) {
      markers.markers.push_back(lineMarker(original, header, 0, "original", 1.0F, 0.45F, 0.05F,
          0.03));
      // A rectangle and a trapezoid both come out of the planner with four
      // vertices, so this covers every shape there is; the bound stops a fifth
      // one from labelling itself out of range rather than assuming there
      // will never be one.
      const std::vector<std::string> labels{"A", "C", "B", "D"};
      for (std::size_t index = 0; index < std::min(original.size(), labels.size());
        ++index)
      {
        visualization_msgs::msg::Marker label;
        label.header = header;
        label.ns = "vertex_labels";
        label.id = static_cast<int>(index);
        label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        label.action = visualization_msgs::msg::Marker::ADD;
        label.pose.position = markerPoint(original[index], 0.12);
        label.pose.orientation.w = 1.0;
        label.scale.z = 0.22;
        label.color.r = 1.0F;
        label.color.g = 0.9F;
        label.color.b = 0.15F;
        label.color.a = 1.0F;
        label.text = labels[index];
        markers.markers.push_back(label);
      }
    }
    const auto motion = wallSafeRegion();
    if (!motion.empty()) {
      markers.markers.push_back(dashedLineMarker(
          motion, header, 0, "effective", 0.1F, 1.0F, 0.3F, 0.04));
    }
    if (!path.empty()) {
      markers.markers.push_back(cameraCoverageMarker(
          path, header, detection_width_, detection_length_,
          detection_forward_offset_, 0.025));
      visualization_msgs::msg::Marker path_marker;
      path_marker.header = header;
      path_marker.ns = "coverage_path";
      path_marker.id = 0;
      path_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      path_marker.action = visualization_msgs::msg::Marker::ADD;
      path_marker.pose.orientation.w = 1.0;
      path_marker.scale.x = 0.055;
      path_marker.color.r = 0.1F;
      path_marker.color.g = 0.55F;
      path_marker.color.b = 1.0F;
      path_marker.color.a = 1.0F;
      for (const auto & point : path) {
        path_marker.points.push_back(markerPoint(point, path_height_));
      }
      markers.markers.push_back(path_marker);
      for (std::size_t index = 0; index + 1 < path.size(); ++index) {
        visualization_msgs::msg::Marker arrow;
        arrow.header = header;
        arrow.ns = "path_direction";
        arrow.id = static_cast<int>(index);
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        arrow.pose.orientation.w = 1.0;
        arrow.scale.x = 0.025;
        arrow.scale.y = 0.07;
        arrow.scale.z = 0.10;
        arrow.color.r = 0.15F;
        arrow.color.g = 0.85F;
        arrow.color.b = 1.0F;
        arrow.color.a = 0.75F;
        arrow.points.push_back(markerPoint(path[index], path_height_ + 0.01));
        arrow.points.push_back(markerPoint(path[index + 1], path_height_ + 0.01));
        markers.markers.push_back(arrow);
      }
    }

    int point_id = 0;
    for (const auto & point : clicked_points_) {
      visualization_msgs::msg::Marker sphere;
      sphere.header = header;
      sphere.ns = "clicked_points";
      sphere.id = point_id++;
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position = markerPoint(point, 0.08);
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.12;
      sphere.color.r = 1.0F;
      sphere.color.g = 0.1F;
      sphere.color.b = 0.9F;
      sphere.color.a = 1.0F;
      markers.markers.push_back(sphere);
    }
    cached_markers_ = markers;
    marker_publisher_->publish(markers);
  }

  void refreshVisuals()
  {
    const auto stamp = now();
    for (auto * array : {&cached_grid_, &cached_markers_}) {
      for (auto & marker : array->markers) {
        marker.header.stamp = stamp;
      }
    }
    cached_path_.header.stamp = stamp;
    for (auto & pose : cached_path_.poses) {
      pose.header.stamp = stamp;
    }
    grid_publisher_->publish(cached_grid_);
    marker_publisher_->publish(cached_markers_);
    path_publisher_->publish(cached_path_);
  }

  visualization_msgs::msg::MarkerArray cached_grid_;
  visualization_msgs::msg::MarkerArray cached_markers_;
  nav_msgs::msg::Path cached_path_;
  rclcpp::TimerBase::SharedPtr visual_refresh_timer_;

  std::string frame_id_;
  std::string task_id_;
  std::string region_type_;
  rclcpp::Publisher<climbot_interfaces::msg::CoverageConfig>::SharedPtr config_publisher_;
  rclcpp::Service<climbot_interfaces::srv::ConfigureCoverage>::SharedPtr configure_service_;
  std::string input_mode_;
  std::string sweep_direction_;
  std::string start_corner_;
  Point2 lower_left_;
  Point2 upper_right_;
  Point2 lower_right_;
  double detection_width_;
  double detection_length_;
  double detection_forward_offset_;
  double detection_edge_overlap_;
  double overlap_ratio_;
  double maneuver_boundary_margin_;
  Point2 maneuver_drift_direction_;
  double minimum_nominal_coverage_ratio_;
  std::string top_edge_scan_;
  double robot_length_;
  double robot_width_;
  double edge_clearance_;
  double wall_width_;
  double wall_height_;
  double wall_grid_spacing_;
  double safety_margin_;
  double row_spacing_;
  double path_height_;
  double bottom_warning_tolerance_;
  std::uint32_t revision_{0U};
  std::string last_error_;
  std::vector<Point2> clicked_points_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<climbot_interfaces::msg::CoverageTask>::SharedPtr task_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr grid_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_service_;
};

}  // namespace climbot_coverage

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<climbot_coverage::CoveragePlannerNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(
      rclcpp::get_logger("coverage_planner"), "Failed to start: %s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
