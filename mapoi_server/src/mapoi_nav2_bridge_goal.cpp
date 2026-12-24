// mapoi_nav2_bridge の責務分割 第 1 弾 (#345): goal 走行 (単発 Go / NavigateToPose) の
// メソッド定義を translation unit として分離する。
//
// これは TU 分割 (方式 b) であり、クラス構造・状態所有権は一切変更しない
// (MapoiNav2Bridge は単一クラスのまま、メソッド定義の物理配置のみを移す
// behavior-preserving refactor)。ntp_goal_response_callback / ntp_result_callback は
// NavigateToPose action の callback という点で GOAL 走行と対称だが、mapoi 主導 route
// (waypoint_arrival_mode_=="mapoi") も同じ action / 同じ current_ntp_goal_handle_ を
// 使って waypoint を進めるため、ntp_result_callback 内には route 側への分岐
// (on_waypoint_reached_() 呼び出し、mapoi_nav2_bridge_route.cpp 側で定義) が残る。
// この共有 (nav_to_pose_client_ / current_ntp_goal_handle_ / paused_goal_pose_ /
// current_target_name_ を GOAL と ROUTE-mapoi driven の両方が使う) が component
// class 化を見送った理由。詳細は PR 本文参照。
#include "mapoi_server/mapoi_nav2_bridge.hpp"

#include <chrono>

using namespace std::chrono_literals;

void MapoiNav2Bridge::mapoi_goal_pose_poi_cb(const std_msgs::msg::String::SharedPtr msg)
{
  discard_pending_lookups_();
  std::string poi_name = msg->data;
  RCLCPP_INFO(this->get_logger(), "Received POI name for goal pose: %s", poi_name.c_str());
  // #220 で RESUMED event は撤去 (resume は client request + status topic で観測可能)。
  // poi_paused_published_ flag は ENTER → EXIT の lifecycle で reset される (EXIT 時 clear)。
  // target は send_goal_options に lambda capture で bind し、callback 側で
  // goal 固有の target を使って publish_nav_status する (#104 race fix)。
  // current_target_name_ は acceptance 時 (goal_response_callback) に更新され、
  // pause / resume 用の active target として参照される。

  // Fetch POI list asynchronously, then navigate in the callback
  if (!this->pois_info_client_->wait_for_service(2s)) {
    RCLCPP_ERROR(this->get_logger(), "mapoi/get_pois_info service not available");
    publish_rejected_status(poi_name);
    return;
  }
  auto request = std::make_shared<mapoi_interfaces::srv::GetPoisInfo::Request>();
  const auto lookup = pois_info_client_->async_send_request(
    request, [this, poi_name](rclcpp::Client<mapoi_interfaces::srv::GetPoisInfo>::SharedFuture future) {
      pending_goal_lookup_.reset();
      auto result = future.get();
      if (!result) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get POI info for goal navigation.");
        return;
      }
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        pois_list_ = result->pois_list;
      }
      rebuild_event_pois();

      for (const auto &poi : result->pois_list) {
        if (poi.name == poi_name) {
          // landmark POI は Nav2 navigation goal にできない reference 専用 (#85)。
          // goal+landmark 併用も同様に弾く。
          if (has_landmark_tag(poi)) {
            RCLCPP_ERROR(this->get_logger(),
              "POI '%s' has 'landmark' tag; cannot be set as Nav2 goal.",
              poi_name.c_str());
            publish_rejected_status(poi_name);
            return;
          }
          geometry_msgs::msg::PoseStamped goal_pose;
          goal_pose.header.frame_id = "map";
          goal_pose.header.stamp = this->now();
          goal_pose.pose = poi.pose;

          if (waypoint_arrival_mode_ == "mapoi") {
            stop_and_reset_mapoi_nav_();
            mapoi_target_name_ = poi_name;
          } else {
            std::lock_guard<std::mutex> lock(data_mutex_);
            current_route_poi_names_.clear();
          }
          paused_goal_pose_ = goal_pose;
          nav_mode_ = NavMode::GOAL;
          is_paused_ = false;
          send_ntp_goal_(poi_name, true);
          return;
        }
      }
      RCLCPP_WARN(this->get_logger(), "POI named '%s' not found!", poi_name.c_str());
      publish_rejected_status(poi_name);
    });
  pending_goal_lookup_ = lookup.request_id;
}

bool MapoiNav2Bridge::has_landmark_tag(const mapoi_interfaces::msg::PointOfInterest & poi)
{
  for (const auto & tag : poi.tags) {
    if (tag == "landmark") {
      return true;
    }
  }
  return false;
}

void MapoiNav2Bridge::send_ntp_goal_(const std::string & target, bool allow_topic_fallback)
{
  // 旧 goal が終端に達したら finish_stopped_mapoi_goal_ が最新の指示だけを送る。
  if (mapoi_goal_generation_) {
    return;
  }

  // topic fallback も含めて旧 callback を無効にする (#147)。
  const auto generation = ++nav_attempt_generation_;
  if (!nav_to_pose_client_->action_server_is_ready()) {
    if (allow_topic_fallback && nav2_goal_pose_pub_->get_subscription_count() > 0) {
      RCLCPP_WARN(this->get_logger(), "NavigateToPose action not available, falling back to topic");
      nav2_goal_pose_pub_->publish(paused_goal_pose_);
    } else {
      RCLCPP_ERROR(this->get_logger(),
        "NavigateToPose action server not available for '%s'.", target.c_str());
      publish_nav_status("backend_unavailable", target);
      reset_nav_state();
    }
    return;
  }

  if (waypoint_arrival_mode_ == "mapoi") {
    mapoi_goal_generation_ = generation;
  }
  auto goal = NavigateToPose::Goal();
  goal.pose = paused_goal_pose_;
  goal.pose.header.stamp = this->now();
  auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  options.goal_response_callback =
    [this, target, generation](const GoalHandleNavigateToPose::SharedPtr & h) {
      ntp_goal_response_callback(target, generation, h);
    };
  options.result_callback =
    [this, target, generation](const GoalHandleNavigateToPose::WrappedResult & r) {
      ntp_result_callback(target, generation, r);
    };
  nav_to_pose_client_->async_send_goal(goal, options);
}

void MapoiNav2Bridge::stop_and_reset_mapoi_nav_()
{
  // 直接切替・cancel 直後の再投入でも旧 goal の終了待ちだけは引き継ぐ (#470)。
  stop_mapoi_goal_();
  const auto stopping_goal = mapoi_goal_generation_;
  reset_nav_state();
  mapoi_goal_generation_ = stopping_goal;
}

rclcpp_action::Client<MapoiNav2Bridge::NavigateToPose>::CancelCallback
MapoiNav2Bridge::mapoi_cancel_callback_(size_t generation)
{
  return [this, generation](const auto & response) {
    // 短い Nav2 再起動では readiness の変化を観測できず、旧 goal の結果も届かない。
    if (response->return_code == response->ERROR_UNKNOWN_GOAL_ID) {
      mapoi_goal_unavailable_(generation);
    }
  };
}

void MapoiNav2Bridge::mapoi_goal_unavailable_(size_t generation)
{
  if (mapoi_goal_generation_ != generation) {
    return;  // 正規の result が先着し、既に次の goal へ進んだ。
  }
  // 旧 callback を無効化し、復旧後も明示的な再指示まで自動で走行を始めない。
  discard_pending_lookups_();
  ++nav_attempt_generation_;
  current_ntp_goal_handle_.reset();
  if (!mapoi_target_name_.empty()) {
    publish_nav_status("backend_unavailable", mapoi_target_name_);
  }
  reset_nav_state();
}

void MapoiNav2Bridge::on_goal_radius_arrival_()
{
  // #261: 単発 Go の到達は即時通知。旧 goal が終了するまで次の送信は保留する。
  const std::string target = current_target_name_;
  stop_and_reset_mapoi_nav_();
  publish_nav_status("succeeded", target);
  RCLCPP_INFO(this->get_logger(),
    "GOAL '%s' reached by tolerance.xy + yaw (mapoi-driven); completed.", target.c_str());
}

void MapoiNav2Bridge::ntp_goal_response_callback(std::string target, size_t nav_generation,
                                                  const GoalHandleNavigateToPose::SharedPtr & goal_handle)
{
  // stale check (Codex review #147 round 2 high): GOAL A の goal_response が新 navigation
  // 受理後に届く race を防ぐ。
  if (nav_generation != nav_attempt_generation_) {
    RCLCPP_INFO(this->get_logger(),
      "Stale NavigateToPose goal response for '%s' (gen=%zu, current=%zu).",
      target.c_str(), nav_generation, nav_attempt_generation_);
    if (goal_handle && waypoint_arrival_mode_ == "mapoi") {
      // 停止時には未受理だった goal が遅れて走り出さないようにする (#470)。
      nav_to_pose_client_->async_cancel_goal(goal_handle, mapoi_cancel_callback_(nav_generation));
    } else if (mapoi_goal_generation_ == nav_generation) {
      // 拒否には result が来ない。ここは rclcpp_action の goal_requests_mutex 内なので、
      // 後続 goal の送信を伴う終了処理は次の timer callback に渡す (#470)。
      rejected_goal_generation_ = nav_generation;
    }
    return;
  }
  if (!goal_handle) {
    RCLCPP_ERROR(this->get_logger(), "NavigateToPose goal was rejected by server");
    if (mapoi_goal_generation_ == nav_generation) {
      reset_nav_state();
      publish_nav_status("aborted", target);
    }
  } else {
    current_ntp_goal_handle_ = goal_handle;
    // Acceptance 確定時に current_target_name_ を更新 (pause / resume 用)。
    current_target_name_ = target;
    publish_nav_status("navigating", target);
    RCLCPP_INFO(this->get_logger(), "NavigateToPose goal accepted, waiting for result");
  }
}

void MapoiNav2Bridge::ntp_result_callback(std::string target, size_t nav_generation,
                                            const GoalHandleNavigateToPose::WrappedResult & result)
{
  if (mapoi_goal_generation_ == nav_generation &&
      result.code == rclcpp_action::ResultCode::UNKNOWN) {
    // サーバーが goal を認識できず終了を確認できない。後続は送らない (#470)。
    discard_pending_lookups_();
    RCLCPP_ERROR(this->get_logger(),
      "Unknown NavigateToPose result for '%s'; aborting navigation '%s'.",
      target.c_str(), mapoi_target_name_.c_str());
    current_ntp_goal_handle_.reset();
    if (!mapoi_target_name_.empty()) {
      publish_nav_status("aborted", mapoi_target_name_);
    }
    reset_nav_state();
    return;
  }
  // stale check (Codex review #147 round 2 high): GOAL A の result が新 navigation 受理後に
  // 届くと、新 nav の current_route_poi_names_ / current_ntp_goal_handle_ が消える race を防ぐ。
  if (nav_generation != nav_attempt_generation_) {
    RCLCPP_INFO(this->get_logger(),
      "Stale NavigateToPose result for '%s' (gen=%zu, current=%zu).",
      target.c_str(), nav_generation, nav_attempt_generation_);
    finish_stopped_mapoi_goal_(nav_generation);
    return;
  }
  current_ntp_goal_handle_.reset();
  mapoi_goal_generation_.reset();
  // bound target を使う (#104 race fix)。
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      if (nav_mode_ == NavMode::ROUTE && waypoint_arrival_mode_ == "mapoi") {
        // mapoi 主導 route (#243): Nav2 が現 waypoint に到達 (OR トリガ b)。次 waypoint へ
        // 進む。最終 goal の場合は on_waypoint_reached_ → send_current_waypoint_goal_ が
        // index 末尾検出で route succeeded を publish する。
        RCLCPP_INFO(this->get_logger(),
          "NavigateToPose SUCCEEDED at route waypoint[%u] (mapoi-driven).",
          current_waypoint_index_);
        on_waypoint_reached_();
      } else {
        reset_nav_state();
        publish_nav_status("succeeded", target);
        RCLCPP_INFO(this->get_logger(), "NavigateToPose SUCCEEDED!");
        // #220 で Nav2 SUCCEEDED hook 経由の event publish は撤去。
      }
      break;
    case rclcpp_action::ResultCode::ABORTED:
      reset_nav_state();
      publish_nav_status("aborted", target);
      RCLCPP_ERROR(this->get_logger(), "NavigateToPose ABORTED");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      if (is_paused_) {
        RCLCPP_INFO(this->get_logger(), "Cancel confirmed (pause triggered). Waiting for resume.");
      } else {
        reset_nav_state();
        publish_nav_status("canceled", target);
        RCLCPP_WARN(this->get_logger(), "NavigateToPose CANCELED");
      }
      break;
    default:
      RCLCPP_ERROR(this->get_logger(), "NavigateToPose unknown result code");
      break;
  }
}
