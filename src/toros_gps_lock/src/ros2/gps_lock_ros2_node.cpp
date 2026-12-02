#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/msg/vfr_hud.hpp"
#include "mavros_msgs/srv/command_int.hpp"
#include "mavros_msgs/srv/command_long.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "toros_gps_lock/geo_utils.hpp"
#include "toros_gps_lock/gps_lock_engine.hpp"
#include "toros_gps_lock/sitl_validator.hpp"
#include "toros_interfaces/msg/enemy_telemetry_array.hpp"
#include "toros_interfaces/msg/gps_lock_status.hpp"
#include "toros_interfaces/msg/hss_zone_array.hpp"

namespace toros_gps_lock {

class GpsLockRos2Node : public rclcpp::Node {
 public:
  GpsLockRos2Node() : Node("gps_lock_node") {
    loadParameters();
    engine_.setConfig(cfg_);
    validator_ = std::make_unique<SitlValidator>(cfg_);

    const std::string csv_path = this->declare_parameter<std::string>("csv_log_path", "");
    if (!csv_path.empty()) {
      validator_->openCsvLog(csv_path);
    }

    param_cb_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          for (const auto& p : params) {
            if (p.get_name() == "max_lead_time_sec") cfg_.max_lead_time_sec = p.as_double();
            else if (p.get_name() == "desired_standoff_m") cfg_.desired_standoff_m = p.as_double();
            else if (p.get_name() == "speed_kp") cfg_.speed_kp = p.as_double();
            else if (p.get_name() == "carrot_lookahead_m") cfg_.carrot_lookahead_m = p.as_double();
            else if (p.get_name() == "hss_safety_margin_m") cfg_.hss_safety_margin_m = p.as_double();
            else if (p.get_name() == "min_alt_rel_m") cfg_.min_alt_rel_m = p.as_double();
            else if (p.get_name() == "max_alt_rel_m") cfg_.max_alt_rel_m = p.as_double();
            else if (p.get_name() == "min_speed_ms") cfg_.min_speed_ms = p.as_double();
            else if (p.get_name() == "max_speed_ms") cfg_.max_speed_ms = p.as_double();
          }
          engine_.setConfig(cfg_);
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = true;
          return res;
        });

    const auto sensor_qos = rclcpp::SensorDataQoS();

    sub_state_ = this->create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", 10,
        [this](const mavros_msgs::msg::State::SharedPtr msg) { fcu_state_ = *msg; });

    sub_global_pos_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/global", sensor_qos,
        [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
          own_state_.lat_deg = msg->latitude;
          own_state_.lon_deg = msg->longitude;
          own_state_.timestamp_sec = this->now().seconds();
          has_gps_ = (msg->status.status >= 0);
          own_state_.valid = has_gps_ && has_rel_alt_;
        });

    sub_rel_alt_ = this->create_subscription<std_msgs::msg::Float64>(
        "/mavros/global_position/rel_alt", sensor_qos,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          own_state_.alt_rel_m = msg->data;
          has_rel_alt_ = true;
          own_state_.valid = has_gps_ && has_rel_alt_;
        });

    sub_hdg_ = this->create_subscription<std_msgs::msg::Float64>(
        "/mavros/global_position/compass_hdg", sensor_qos,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          own_state_.heading_deg = geo::wrapDeg360(msg->data);
        });

    sub_vfr_ = this->create_subscription<mavros_msgs::msg::VfrHud>(
        "/mavros/vfr_hud", sensor_qos,
        [this](const mavros_msgs::msg::VfrHud::SharedPtr msg) {
          own_state_.airspeed_ms = msg->airspeed;
          own_state_.groundspeed_ms = msg->groundspeed;
          own_state_.heading_deg = geo::wrapDeg360(static_cast<double>(msg->heading));
        });

    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", sensor_qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          // Quaternion -> Roll / Pitch (ENU/FLU yaklasimi)
          const double qw = msg->orientation.w;
          const double qx = msg->orientation.x;
          const double qy = msg->orientation.y;
          const double qz = msg->orientation.z;
          const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
          const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
          own_state_.roll_deg = geo::radToDeg(std::atan2(sinr_cosp, cosr_cosp));
          const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
          own_state_.pitch_deg = geo::radToDeg(std::asin(sinp));
        });

    sub_enemies_ = this->create_subscription<toros_interfaces::msg::EnemyTelemetryArray>(
        "/server/enemies", 10,
        [this](const toros_interfaces::msg::EnemyTelemetryArray::SharedPtr msg) {
          std::vector<EnemyTelemetry> list;
          list.reserve(msg->konum_bilgileri.size());
          for (const auto& item : msg->konum_bilgileri) {
            EnemyTelemetry e{};
            e.takim_numarasi = item.takim_numarasi;
            e.iha_enlem = item.iha_enlem;
            e.iha_boylam = item.iha_boylam;
            e.iha_irtifa = item.iha_irtifa;
            e.iha_dikilme = item.iha_dikilme;
            e.iha_yonelme = item.iha_yonelme;
            e.iha_yatis = item.iha_yatis;
            e.iha_hizi = item.iha_hizi;
            e.zaman_farki_ms = item.zaman_farki;
            list.push_back(e);
          }
          latest_enemies_ = list;
          engine_.updateEnemies(list, this->now().seconds());
        });

    sub_hss_ = this->create_subscription<toros_interfaces::msg::HssZoneArray>(
        "/server/hss", 10,
        [this](const toros_interfaces::msg::HssZoneArray::SharedPtr msg) {
          std::vector<HssZone> zones;
          zones.reserve(msg->hss_koordinat_bilgileri.size());
          for (const auto& z : msg->hss_koordinat_bilgileri) {
            zones.push_back(HssZone{z.id, z.hss_enlem, z.hss_boylam, z.hss_yaricap});
          }
          latest_hss_ = zones;
          engine_.updateHssZones(zones);
        });

    sub_lock_completed_ = this->create_subscription<std_msgs::msg::Int32>(
        "/gps_lock/lock_completed_team_id", 10,
        [this](const std_msgs::msg::Int32::SharedPtr msg) {
          if (msg->data > 0) {
            engine_.markLockCompleted(msg->data);
            RCLCPP_INFO(
                this->get_logger(),
                "Takim %d kilitlenmesi tamamlandi -> art arda kilit yasağı aktif.", msg->data);
          }
        });

    pub_status_ = this->create_publisher<toros_interfaces::msg::GpsLockStatus>(
        "/gps_lock/status", 10);

    cli_cmd_int_ = this->create_client<mavros_msgs::srv::CommandInt>("/mavros/cmd/command_int");
    cli_cmd_ = this->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");
    cli_mode_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

    const double rate_hz = std::clamp(this->declare_parameter<double>("control_rate_hz", 5.0), 1.0, 10.0);
    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        [this]() { controlLoop(); });

    RCLCPP_INFO(this->get_logger(), "Toros GPS Lock C++ ROS 2 dugumu baslatildi (%.1f Hz).", rate_hz);
  }

 private:
  void loadParameters() {
    cfg_.own_team_id = this->declare_parameter<int>("own_team_id", cfg_.own_team_id);
    cfg_.max_stale_ms = this->declare_parameter<int>("max_stale_ms", cfg_.max_stale_ms);
    cfg_.telemetry_timeout_sec =
        this->declare_parameter<double>("telemetry_timeout_sec", cfg_.telemetry_timeout_sec);
    cfg_.hysteresis_bonus = this->declare_parameter<double>("hysteresis_bonus", cfg_.hysteresis_bonus);
    cfg_.max_lead_time_sec =
        this->declare_parameter<double>("max_lead_time_sec", cfg_.max_lead_time_sec);
    cfg_.min_lead_time_sec =
        this->declare_parameter<double>("min_lead_time_sec", cfg_.min_lead_time_sec);
    cfg_.wp_loiter_rad_m = this->declare_parameter<double>("wp_loiter_rad_m", cfg_.wp_loiter_rad_m);
    cfg_.carrot_lookahead_m =
        this->declare_parameter<double>("carrot_lookahead_m", cfg_.carrot_lookahead_m);
    cfg_.desired_standoff_m =
        this->declare_parameter<double>("desired_standoff_m", cfg_.desired_standoff_m);
    cfg_.close_pursuit_dist_m =
        this->declare_parameter<double>("close_pursuit_dist_m", cfg_.close_pursuit_dist_m);
    cfg_.speed_kp = this->declare_parameter<double>("speed_kp", cfg_.speed_kp);
    cfg_.min_alt_rel_m = this->declare_parameter<double>("min_alt_rel_m", cfg_.min_alt_rel_m);
    cfg_.max_alt_rel_m = this->declare_parameter<double>("max_alt_rel_m", cfg_.max_alt_rel_m);
    cfg_.min_speed_ms = this->declare_parameter<double>("min_speed_ms", cfg_.min_speed_ms);
    cfg_.max_speed_ms = this->declare_parameter<double>("max_speed_ms", cfg_.max_speed_ms);
    cfg_.hss_safety_margin_m =
        this->declare_parameter<double>("hss_safety_margin_m", cfg_.hss_safety_margin_m);
  }

  void controlLoop() {
    const double now_sec = this->now().seconds();

    // SARTNAME 6.1.7 GUVENLIK KURALI:
    // Yazilim ASLA kendi kendine GUIDED moduna zorlamaz!
    // Pilot ucagi MANUAL / FBWA / RTL / LOITER moduna aldigi anda komut gondermeyi aninda keser.
    if (!fcu_state_.connected || fcu_state_.mode != "GUIDED") {
      if (was_in_guided_) {
        RCLCPP_WARN(
            this->get_logger(),
            "Pilot/FCU modu GUIDED disina (%s) alindi -> GPS Lock pasife gecti.",
            fcu_state_.mode.c_str());
        was_in_guided_ = false;
      }
      toros_interfaces::msg::GpsLockStatus st{};
      st.header.stamp = this->now();
      st.mode = fcu_state_.connected ? fcu_state_.mode : "DISCONNECTED";
      st.selected_team_id = -1;
      pub_status_->publish(st);
      return;
    }
    was_in_guided_ = true;

    const GuidanceCommand cmd = engine_.step(own_state_, now_sec);

    if (cmd.mode == CommandMode::kGuided) {
      // ArduPlane GUIDED yatay + dikey konum komutu: MAV_CMD_DO_REPOSITION (192) via CommandInt
      // (Not: ArduPlane SET_POSITION_TARGET_GLOBAL_INT'ten yatay enlem/boylami yoksayabildigi icin
      //  DO_REPOSITION resmi ve kesin yatay+dikey komuttur.)
      if (cli_cmd_int_->service_is_ready()) {
        auto rreq = std::make_shared<mavros_msgs::srv::CommandInt::Request>();
        rreq->frame = 6;        // MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        rreq->command = 192;    // MAV_CMD_DO_REPOSITION
        rreq->current = 0;
        rreq->autocontinue = 0;
        rreq->param1 = -1.0f;   // Default groundspeed (hiz ayri DO_CHANGE_SPEED ile yonetilir)
        rreq->param2 = 0.0f;
        rreq->param3 = 0.0f;
        rreq->param4 = std::numeric_limits<float>::quiet_NaN();
        rreq->x = static_cast<int32_t>(std::llround(cmd.target_lat_deg * 1e7));
        rreq->y = static_cast<int32_t>(std::llround(cmd.target_lon_deg * 1e7));
        rreq->z = static_cast<float>(cmd.target_alt_rel_m);
        cli_cmd_int_->async_send_request(rreq);
      }

      // MAV_CMD_DO_CHANGE_SPEED (178) yalnizca anlamli degisimde veya periyodik tazelemede gonder
      if (cli_cmd_->service_is_ready() &&
          (std::abs(cmd.target_speed_ms - last_sent_speed_ms_) > 0.6 ||
           (now_sec - last_speed_req_sec_) > 1.5)) {
        auto sreq = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
        sreq->command = 178;  // MAV_CMD_DO_CHANGE_SPEED
        sreq->param1 = 0.0f;  // Airspeed
        sreq->param2 = static_cast<float>(cmd.target_speed_ms);
        sreq->param3 = -1.0f;
        cli_cmd_->async_send_request(sreq);
        last_sent_speed_ms_ = cmd.target_speed_ms;
        last_speed_req_sec_ = now_sec;
      }

      for (const auto& e : latest_enemies_) {
        if (e.takim_numarasi == cmd.selected_team_id) {
          validator_->update(now_sec, own_state_, e, cmd, latest_hss_);
          break;
        }
      }
    } else {
      // Yalnizca zaten GUIDED moddayken telemetri zaman asimi olursa guvenli LOITER iste
      if ((now_sec - last_mode_req_sec_) > 2.0 && cli_mode_->service_is_ready()) {
        auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        req->custom_mode = "LOITER";
        cli_mode_->async_send_request(req);
        last_mode_req_sec_ = now_sec;
      }
    }

    toros_interfaces::msg::GpsLockStatus st{};
    st.header.stamp = this->now();
    st.mode = (cmd.mode == CommandMode::kGuided) ? "GUIDED" : "LOITER";
    st.selected_team_id = cmd.selected_team_id;
    st.distance_3d_m = validator_->stats().latest_distance_3d_m;
    st.continuous_track_sec = validator_->stats().current_continuous_sec;
    st.window_avg_distance_m = validator_->stats().best_window_avg_dist_m;
    st.cmd_lat = cmd.target_lat_deg;
    st.cmd_lon = cmd.target_lon_deg;
    st.cmd_alt_rel_m = cmd.target_alt_rel_m;
    st.cmd_speed_ms = cmd.target_speed_ms;
    st.hss_avoidance_active = cmd.hss_avoidance_active;
    st.criteria_met = validator_->stats().criteria_passed;
    pub_status_->publish(st);
  }

  GpsLockConfig cfg_{};
  GpsLockEngine engine_;
  std::unique_ptr<SitlValidator> validator_;
  OwnState own_state_{};
  mavros_msgs::msg::State fcu_state_{};
  std::vector<EnemyTelemetry> latest_enemies_;
  std::vector<HssZone> latest_hss_;
  bool has_gps_{false};
  bool has_rel_alt_{false};
  bool was_in_guided_{false};
  double last_sent_speed_ms_{-1.0};
  double last_speed_req_sec_{-10.0};
  double last_mode_req_sec_{-10.0};

  OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr sub_state_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_global_pos_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_rel_alt_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_hdg_;
  rclcpp::Subscription<mavros_msgs::msg::VfrHud>::SharedPtr sub_vfr_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<toros_interfaces::msg::EnemyTelemetryArray>::SharedPtr sub_enemies_;
  rclcpp::Subscription<toros_interfaces::msg::HssZoneArray>::SharedPtr sub_hss_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_lock_completed_;

  rclcpp::Publisher<toros_interfaces::msg::GpsLockStatus>::SharedPtr pub_status_;
  rclcpp::Client<mavros_msgs::srv::CommandInt>::SharedPtr cli_cmd_int_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr cli_cmd_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr cli_mode_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace toros_gps_lock

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<toros_gps_lock::GpsLockRos2Node>());
  rclcpp::shutdown();
  return 0;
}
