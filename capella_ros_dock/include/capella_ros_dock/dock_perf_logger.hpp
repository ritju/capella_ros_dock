#ifndef CAPELLA_ROS_DOCK__DOCK_PERF_LOGGER_HPP_
#define CAPELLA_ROS_DOCK__DOCK_PERF_LOGGER_HPP_

#include <cstdint>
#include <map>
#include <mutex>
#include <string>

struct sqlite3;

namespace capella_ros_dock
{

struct DockPerfPoseSnapshot
{
  double map_x{0.0};
  double map_y{0.0};
  double map_yaw{0.0};
  double charger_x{0.0};
  double charger_y{0.0};
  double charger_yaw{0.0};
};

struct DockPerfChargeSnapshot
{
  bool valid{false};
  int32_t left_dis_sensor{-1};
  int32_t right_dis_sensor{-1};
};

/**
 * @brief 回充性能与关键信息 SQLite 记录器。
 *
 * 独立于 ROS 节点的纯 C++ 类。数据库异常仅记录警告，不影响控制流程。
 * 环境变量:
 *   DOCK_PERF_ENABLE   - 默认 true，0/false/no/off 关闭
 *   DOCK_PERF_DB_PATH  - 默认 /map/data/dock_perf.db3
 */
class DockPerfLogger
{
public:
  DockPerfLogger();
  ~DockPerfLogger();

  DockPerfLogger(const DockPerfLogger &) = delete;
  DockPerfLogger & operator=(const DockPerfLogger &) = delete;

  bool enabled() const;
  const std::string & db_path() const { return db_path_; }

  void begin_session(const std::string & session_id, double start_time);
  void set_start_pose(
    const DockPerfPoseSnapshot & snapshot,
    double charger_map_x, double charger_map_y, double charger_map_yaw);
  void start_initial_phase(
    const std::string & phase_name,
    const DockPerfPoseSnapshot & snapshot,
    double timestamp);
  void on_phase_transition(
    const std::string & old_phase,
    const std::string & new_phase,
    bool normal_transition,
    const DockPerfPoseSnapshot & snapshot,
    double timestamp);
  void update_odom(double x, double y, double yaw, double timestamp);
  void mark_success(const DockPerfChargeSnapshot & charge, double timestamp);
  void finish_session(
    bool success,
    const std::string & failure_reason,
    int error_code,
    const DockPerfPoseSnapshot & end_snapshot,
    double end_time);

private:
  bool exec_sql(const char * sql);
  bool create_tables();
  bool insert_phase_locked(
    const std::string & phase_name,
    int enter_count,
    double start_time,
    const DockPerfPoseSnapshot & snapshot,
    int64_t & row_id);
  bool update_phase_end_locked(
    int64_t row_id,
    double end_time,
    const DockPerfPoseSnapshot & snapshot,
    const std::string & next_phase,
    bool has_next_phase,
    bool normal_transition,
    const std::string & exit_reason);
  void reset_session_state_locked();
  void close_db_locked();
  void checkpoint_locked();
  bool prune_old_sessions_locked();

  static double normalize_angle(double angle);

  bool enabled_{false};
  std::string db_path_;
  sqlite3 * db_{nullptr};
  mutable std::mutex mutex_;

  bool has_active_session_{false};
  std::string active_session_id_;
  int64_t active_session_row_id_{-1};
  bool start_pose_recorded_{false};
  bool success_recorded_{false};

  double session_distance_m_{0.0};
  double session_angle_rad_{0.0};
  int phase_switch_count_{0};

  bool odom_initialized_{false};
  double last_odom_x_{0.0};
  double last_odom_y_{0.0};
  double last_odom_yaw_{0.0};

  std::map<std::string, int> phase_enter_counts_;
  int64_t active_phase_row_id_{-1};
  std::string active_phase_name_;
};

}  // namespace capella_ros_dock

#endif  // CAPELLA_ROS_DOCK__DOCK_PERF_LOGGER_HPP_
