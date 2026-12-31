#include "capella_ros_dock/dock_perf_logger.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

namespace capella_ros_dock
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kMaxSessionCount = 105;
constexpr int kPruneBatchSize = 15;

const char * kCreateTablesSql =
  "CREATE TABLE IF NOT EXISTS dock_perf_sessions ("
  "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
  "  session_id TEXT NOT NULL,"
  "  start_time REAL NOT NULL,"
  "  end_time REAL,"
  "  success INTEGER,"
  "  error_code INTEGER,"
  "  failure_reason TEXT,"
  "  start_robot_map_x REAL, start_robot_map_y REAL, start_robot_map_yaw REAL,"
  "  start_charger_pose_x REAL, start_charger_pose_y REAL, start_charger_pose_yaw REAL,"
  "  start_diff_x REAL, start_diff_y REAL, start_diff_yaw REAL,"
  "  start_charger_x REAL, start_charger_y REAL, start_charger_yaw REAL,"
  "  success_time REAL,"
  "  left_dis_sensor INTEGER,"
  "  right_dis_sensor INTEGER,"
  "  end_charger_x REAL, end_charger_y REAL, end_charger_yaw REAL,"
  "  end_robot_map_x REAL, end_robot_map_y REAL, end_robot_map_yaw REAL,"
  "  session_distance_m REAL NOT NULL DEFAULT 0,"
  "  session_angle_rad REAL NOT NULL DEFAULT 0,"
  "  phase_switch_count INTEGER NOT NULL DEFAULT 0"
  ");"
  "CREATE INDEX IF NOT EXISTS idx_dock_perf_sessions_session_id "
  "  ON dock_perf_sessions(session_id);"
  "CREATE TABLE IF NOT EXISTS dock_perf_phases ("
  "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
  "  session_id TEXT NOT NULL,"
  "  phase_name TEXT NOT NULL,"
  "  enter_count INTEGER NOT NULL,"
  "  start_time REAL NOT NULL,"
  "  end_time REAL,"
  "  next_phase TEXT,"
  "  transition_normal INTEGER,"
  "  exit_reason TEXT,"
  "  start_map_x REAL, start_map_y REAL, start_map_yaw REAL,"
  "  start_charger_x REAL, start_charger_y REAL, start_charger_yaw REAL,"
  "  end_map_x REAL, end_map_y REAL, end_map_yaw REAL,"
  "  end_charger_x REAL, end_charger_y REAL, end_charger_yaw REAL,"
  "  UNIQUE(session_id, phase_name, enter_count)"
  ");"
  "CREATE INDEX IF NOT EXISTS idx_dock_perf_phases_session_id "
  "  ON dock_perf_phases(session_id);";

void warn(const std::string & message)
{
  std::fprintf(stderr, "[dock_perf] %s\n", message.c_str());
}

void info(const std::string & message)
{
  std::fprintf(stderr, "[dock_perf] %s\n", message.c_str());
}

std::string lower_copy(const char * value)
{
  std::string result(value ? value : "");
  std::transform(
    result.begin(), result.end(), result.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return result;
}

bool query_session_count(sqlite3 * db, int64_t & count)
{
  if (db == nullptr) {
    return false;
  }
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(
      db, "SELECT COUNT(*) FROM dock_perf_sessions;", -1, &stmt, nullptr) != SQLITE_OK)
  {
    warn("session count prepare failed: " + std::string(sqlite3_errmsg(db)));
    return false;
  }
  const int rc = sqlite3_step(stmt);
  bool ok = false;
  if (rc == SQLITE_ROW) {
    count = sqlite3_column_int64(stmt, 0);
    ok = true;
  } else {
    warn("session count query failed: " + std::string(sqlite3_errmsg(db)));
  }
  sqlite3_finalize(stmt);
  return ok;
}

bool delete_oldest_sessions(sqlite3 * db, int batch)
{
  if (db == nullptr || batch <= 0) {
    return false;
  }

  const char * delete_phases_sql =
    "DELETE FROM dock_perf_phases WHERE session_id IN ("
    "  SELECT session_id FROM dock_perf_sessions "
    "  ORDER BY id ASC LIMIT ?);";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db, delete_phases_sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("prune phases prepare failed: " + std::string(sqlite3_errmsg(db)));
    return false;
  }
  sqlite3_bind_int(stmt, 1, batch);
  int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("prune phases failed: " + std::string(sqlite3_errmsg(db)));
    return false;
  }

  const char * delete_sessions_sql =
    "DELETE FROM dock_perf_sessions WHERE id IN ("
    "  SELECT id FROM dock_perf_sessions ORDER BY id ASC LIMIT ?);";
  if (sqlite3_prepare_v2(db, delete_sessions_sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("prune sessions prepare failed: " + std::string(sqlite3_errmsg(db)));
    return false;
  }
  sqlite3_bind_int(stmt, 1, batch);
  rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("prune sessions failed: " + std::string(sqlite3_errmsg(db)));
    return false;
  }
  return true;
}

}  // namespace

DockPerfLogger::DockPerfLogger()
{
  enabled_ = false;
  if (const char * enable = std::getenv("DOCK_PERF_ENABLE")) {
    const std::string value = lower_copy(enable);
    if (value == "1" || value == "true" || value == "yes" || value == "on") {
      enabled_ = true;
    }
  }

  if (const char * path = std::getenv("DOCK_PERF_DB_PATH")) {
    if (path[0] != '\0') {
      db_path_ = path;
    }
  }
  if (db_path_.empty()) {
    db_path_ = "/map/data/dock_perf.db3";
  }

  if (!enabled_) {
    return;
  }

  const std::filesystem::path db_file(db_path_);
  const std::filesystem::path parent = db_file.parent_path();
  if (!parent.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    if (ec) {
      warn("cannot create database directory " + parent.string() + ": " + ec.message());
      enabled_ = false;
      return;
    }
  }

  const int open_rc = sqlite3_open_v2(
    db_path_.c_str(), &db_,
    SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX, nullptr);
  if (open_rc != SQLITE_OK) {
    warn(
      "cannot open database " + db_path_ + ": " +
      (db_ ? sqlite3_errmsg(db_) : "unknown sqlite error"));
    if (db_) {
      sqlite3_close(db_);
      db_ = nullptr;
    }
    enabled_ = false;
    return;
  }

  sqlite3_busy_timeout(db_, 2000);
  exec_sql("PRAGMA journal_mode=WAL;");
  exec_sql("PRAGMA synchronous=NORMAL;");
  if (!create_tables()) {
    enabled_ = false;
    close_db_locked();
    return;
  }
  // 清理历史库或上次进程异常中断后遗留的超量会话, 并把 WAL 合并回主库
  prune_old_sessions_locked();
  checkpoint_locked();
}

DockPerfLogger::~DockPerfLogger()
{
  std::lock_guard<std::mutex> lock(mutex_);
  checkpoint_locked();
  close_db_locked();
  enabled_ = false;
}

bool DockPerfLogger::enabled() const
{
  return enabled_ && db_ != nullptr;
}

bool DockPerfLogger::exec_sql(const char * sql)
{
  if (db_ == nullptr) {
    return false;
  }
  char * error = nullptr;
  const int rc = sqlite3_exec(db_, sql, nullptr, nullptr, &error);
  if (rc != SQLITE_OK) {
    warn(
      "sqlite exec error: " + std::string(error ? error : "unknown") +
      " (" + sqlite3_errmsg(db_) + ")");
    if (error) {
      sqlite3_free(error);
    }
    return false;
  }
  return true;
}

bool DockPerfLogger::create_tables()
{
  return exec_sql(kCreateTablesSql);
}

void DockPerfLogger::checkpoint_locked()
{
  if (db_ == nullptr) {
    return;
  }
  int log_frames = 0;
  int checkpointed_frames = 0;
  const int rc = sqlite3_wal_checkpoint_v2(
    db_, nullptr, SQLITE_CHECKPOINT_TRUNCATE, &log_frames, &checkpointed_frames);
  if (rc != SQLITE_OK) {
    warn(
      "sqlite wal checkpoint failed (rc=" + std::to_string(rc) + "): " +
      std::string(sqlite3_errmsg(db_)));
  }
}

bool DockPerfLogger::prune_old_sessions_locked()
{
  if (db_ == nullptr) {
    return false;
  }

  int64_t count = 0;
  if (!query_session_count(db_, count)) {
    return false;
  }
  if (count <= kMaxSessionCount) {
    return true;
  }

  if (!exec_sql("BEGIN IMMEDIATE;")) {
    return false;
  }
  if (!query_session_count(db_, count)) {
    exec_sql("ROLLBACK;");
    return false;
  }

  int64_t pruned_total = 0;
  while (count > kMaxSessionCount) {
    if (!delete_oldest_sessions(db_, kPruneBatchSize)) {
      exec_sql("ROLLBACK;");
      return false;
    }
    int64_t remaining = 0;
    if (!query_session_count(db_, remaining)) {
      exec_sql("ROLLBACK;");
      return false;
    }
    if (remaining >= count) {
      warn("prune did not reduce session count, rolling back");
      exec_sql("ROLLBACK;");
      return false;
    }
    pruned_total += count - remaining;
    count = remaining;
  }

  if (!exec_sql("COMMIT;")) {
    exec_sql("ROLLBACK;");
    return false;
  }
  if (pruned_total > 0) {
    info(
      "pruned " + std::to_string(pruned_total) + " oldest sessions, remaining " +
      std::to_string(count));
  }
  return true;
}

void DockPerfLogger::close_db_locked()
{
  if (db_ != nullptr) {
    const int rc = sqlite3_close(db_);
    if (rc != SQLITE_OK) {
      warn("sqlite close failed: " + std::string(sqlite3_errmsg(db_)));
    }
    db_ = nullptr;
  }
}

double DockPerfLogger::normalize_angle(double angle)
{
  angle = std::fmod(angle + kPi, 2.0 * kPi);
  if (angle < 0.0) {
    angle += 2.0 * kPi;
  }
  return angle - kPi;
}

void DockPerfLogger::reset_session_state_locked()
{
  has_active_session_ = false;
  active_session_id_.clear();
  active_session_row_id_ = -1;
  start_pose_recorded_ = false;
  success_recorded_ = false;
  session_distance_m_ = 0.0;
  session_angle_rad_ = 0.0;
  phase_switch_count_ = 0;
  odom_initialized_ = false;
  last_odom_x_ = 0.0;
  last_odom_y_ = 0.0;
  last_odom_yaw_ = 0.0;
  phase_enter_counts_.clear();
  active_phase_row_id_ = -1;
  active_phase_name_.clear();
}

void DockPerfLogger::begin_session(const std::string & session_id, double start_time)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (has_active_session_) {
    warn("begin_session ignored: a session is already active");
    return;
  }
  reset_session_state_locked();

  const char * sql =
    "INSERT INTO dock_perf_sessions(session_id, start_time) VALUES (?, ?);";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("begin_session prepare failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }
  sqlite3_bind_text(stmt, 1, session_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(stmt, 2, start_time);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("begin_session insert failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }

  has_active_session_ = true;
  active_session_id_ = session_id;
  active_session_row_id_ = sqlite3_last_insert_rowid(db_);

  // 插入新会话后检查保留上限; 失败只告警, 不影响本次回充
  prune_old_sessions_locked();
}

void DockPerfLogger::set_start_pose(
  const DockPerfPoseSnapshot & snapshot,
  double charger_map_x, double charger_map_y, double charger_map_yaw)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_) {
    return;
  }
  const double diff_x = snapshot.map_x - charger_map_x;
  const double diff_y = snapshot.map_y - charger_map_y;
  const double diff_yaw = normalize_angle(snapshot.map_yaw - charger_map_yaw);

  const char * sql =
    "UPDATE dock_perf_sessions SET "
    "start_robot_map_x=?, start_robot_map_y=?, start_robot_map_yaw=?, "
    "start_charger_pose_x=?, start_charger_pose_y=?, start_charger_pose_yaw=?, "
    "start_diff_x=?, start_diff_y=?, start_diff_yaw=?, "
    "start_charger_x=?, start_charger_y=?, start_charger_yaw=? "
    "WHERE id=?;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("set_start_pose prepare failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }
  sqlite3_bind_double(stmt, 1, snapshot.map_x);
  sqlite3_bind_double(stmt, 2, snapshot.map_y);
  sqlite3_bind_double(stmt, 3, snapshot.map_yaw);
  sqlite3_bind_double(stmt, 4, charger_map_x);
  sqlite3_bind_double(stmt, 5, charger_map_y);
  sqlite3_bind_double(stmt, 6, charger_map_yaw);
  sqlite3_bind_double(stmt, 7, diff_x);
  sqlite3_bind_double(stmt, 8, diff_y);
  sqlite3_bind_double(stmt, 9, diff_yaw);
  sqlite3_bind_double(stmt, 10, snapshot.charger_x);
  sqlite3_bind_double(stmt, 11, snapshot.charger_y);
  sqlite3_bind_double(stmt, 12, snapshot.charger_yaw);
  sqlite3_bind_int64(stmt, 13, active_session_row_id_);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("set_start_pose update failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }
  start_pose_recorded_ = true;
}

bool DockPerfLogger::insert_phase_locked(
  const std::string & phase_name,
  int enter_count,
  double start_time,
  const DockPerfPoseSnapshot & snapshot,
  int64_t & row_id)
{
  const char * sql =
    "INSERT INTO dock_perf_phases("
    "session_id, phase_name, enter_count, start_time, "
    "start_map_x, start_map_y, start_map_yaw, "
    "start_charger_x, start_charger_y, start_charger_yaw"
    ") VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?);";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("insert_phase prepare failed: " + std::string(sqlite3_errmsg(db_)));
    return false;
  }
  sqlite3_bind_text(stmt, 1, active_session_id_.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 2, phase_name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(stmt, 3, enter_count);
  sqlite3_bind_double(stmt, 4, start_time);
  sqlite3_bind_double(stmt, 5, snapshot.map_x);
  sqlite3_bind_double(stmt, 6, snapshot.map_y);
  sqlite3_bind_double(stmt, 7, snapshot.map_yaw);
  sqlite3_bind_double(stmt, 8, snapshot.charger_x);
  sqlite3_bind_double(stmt, 9, snapshot.charger_y);
  sqlite3_bind_double(stmt, 10, snapshot.charger_yaw);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("insert_phase failed: " + std::string(sqlite3_errmsg(db_)));
    return false;
  }
  row_id = sqlite3_last_insert_rowid(db_);
  return true;
}

bool DockPerfLogger::update_phase_end_locked(
  int64_t row_id,
  double end_time,
  const DockPerfPoseSnapshot & snapshot,
  const std::string & next_phase,
  bool has_next_phase,
  bool normal_transition,
  const std::string & exit_reason)
{
  const char * sql =
    "UPDATE dock_perf_phases SET "
    "end_time=?, next_phase=?, transition_normal=?, exit_reason=?, "
    "end_map_x=?, end_map_y=?, end_map_yaw=?, "
    "end_charger_x=?, end_charger_y=?, end_charger_yaw=? "
    "WHERE id=?;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("update_phase_end prepare failed: " + std::string(sqlite3_errmsg(db_)));
    return false;
  }
  sqlite3_bind_double(stmt, 1, end_time);
  if (has_next_phase) {
    sqlite3_bind_text(stmt, 2, next_phase.c_str(), -1, SQLITE_TRANSIENT);
  } else {
    sqlite3_bind_null(stmt, 2);
  }
  if (has_next_phase) {
    sqlite3_bind_int(stmt, 3, normal_transition ? 1 : 0);
  } else {
    // 会话结束时最后阶段没有"下一个阶段", 不判定切换是否正常
    sqlite3_bind_null(stmt, 3);
  }
  if (exit_reason.empty()) {
    sqlite3_bind_null(stmt, 4);
  } else {
    sqlite3_bind_text(stmt, 4, exit_reason.c_str(), -1, SQLITE_TRANSIENT);
  }
  sqlite3_bind_double(stmt, 5, snapshot.map_x);
  sqlite3_bind_double(stmt, 6, snapshot.map_y);
  sqlite3_bind_double(stmt, 7, snapshot.map_yaw);
  sqlite3_bind_double(stmt, 8, snapshot.charger_x);
  sqlite3_bind_double(stmt, 9, snapshot.charger_y);
  sqlite3_bind_double(stmt, 10, snapshot.charger_yaw);
  sqlite3_bind_int64(stmt, 11, row_id);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("update_phase_end failed: " + std::string(sqlite3_errmsg(db_)));
    return false;
  }
  return true;
}

void DockPerfLogger::start_initial_phase(
  const std::string & phase_name,
  const DockPerfPoseSnapshot & snapshot,
  double timestamp)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_ || active_phase_row_id_ >= 0) {
    return;
  }
  const int enter_count = ++phase_enter_counts_[phase_name];
  int64_t row_id = -1;
  if (insert_phase_locked(phase_name, enter_count, timestamp, snapshot, row_id)) {
    active_phase_row_id_ = row_id;
    active_phase_name_ = phase_name;
  }
}

void DockPerfLogger::on_phase_transition(
  const std::string & old_phase,
  const std::string & new_phase,
  bool normal_transition,
  const DockPerfPoseSnapshot & snapshot,
  double timestamp)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_) {
    return;
  }
  (void)old_phase;

  if (active_phase_row_id_ >= 0) {
    update_phase_end_locked(
      active_phase_row_id_, timestamp, snapshot, new_phase, true,
      normal_transition, normal_transition ? "" : "abnormal");
  }

  ++phase_switch_count_;
  const int enter_count = ++phase_enter_counts_[new_phase];
  int64_t row_id = -1;
  if (insert_phase_locked(new_phase, enter_count, timestamp, snapshot, row_id)) {
    active_phase_row_id_ = row_id;
    active_phase_name_ = new_phase;
  } else {
    active_phase_row_id_ = -1;
    active_phase_name_.clear();
  }
}

void DockPerfLogger::update_odom(double x, double y, double yaw, double timestamp)
{
  (void)timestamp;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_) {
    return;
  }
  if (!odom_initialized_) {
    last_odom_x_ = x;
    last_odom_y_ = y;
    last_odom_yaw_ = yaw;
    odom_initialized_ = true;
    return;
  }
  const double dx = x - last_odom_x_;
  const double dy = y - last_odom_y_;
  const double dyaw = normalize_angle(yaw - last_odom_yaw_);
  session_distance_m_ += std::hypot(dx, dy);
  session_angle_rad_ += std::fabs(dyaw);
  last_odom_x_ = x;
  last_odom_y_ = y;
  last_odom_yaw_ = yaw;
}

void DockPerfLogger::mark_success(const DockPerfChargeSnapshot & charge, double timestamp)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_) {
    return;
  }
  const char * sql =
    "UPDATE dock_perf_sessions SET success_time=?, left_dis_sensor=?, right_dis_sensor=? "
    "WHERE id=?;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    warn("mark_success prepare failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }
  sqlite3_bind_double(stmt, 1, timestamp);
  if (charge.valid) {
    sqlite3_bind_int(stmt, 2, charge.left_dis_sensor);
    sqlite3_bind_int(stmt, 3, charge.right_dis_sensor);
  } else {
    sqlite3_bind_null(stmt, 2);
    sqlite3_bind_null(stmt, 3);
  }
  sqlite3_bind_int64(stmt, 4, active_session_row_id_);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    warn("mark_success update failed: " + std::string(sqlite3_errmsg(db_)));
    return;
  }
  success_recorded_ = true;
}

void DockPerfLogger::finish_session(
  bool success,
  const std::string & failure_reason,
  int error_code,
  const DockPerfPoseSnapshot & end_snapshot,
  double end_time)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_active_session_) {
    return;
  }

  bool transaction_started = exec_sql("BEGIN IMMEDIATE;");
  bool ok = transaction_started;
  if (ok && active_phase_row_id_ >= 0) {
    ok = update_phase_end_locked(
      active_phase_row_id_, end_time, end_snapshot, "", false,
      success, success ? "success" : "failure");
  }

  if (ok) {
    const char * sql =
      "UPDATE dock_perf_sessions SET "
      "end_time=?, success=?, error_code=?, failure_reason=?, "
      "end_charger_x=?, end_charger_y=?, end_charger_yaw=?, "
      "end_robot_map_x=?, end_robot_map_y=?, end_robot_map_yaw=?, "
      "session_distance_m=?, session_angle_rad=?, phase_switch_count=?, "
      "success_time=COALESCE(success_time, ?) "
      "WHERE id=?;";
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
      warn("finish_session prepare failed: " + std::string(sqlite3_errmsg(db_)));
      ok = false;
    } else {
      sqlite3_bind_double(stmt, 1, end_time);
      sqlite3_bind_int(stmt, 2, success ? 1 : 0);
      sqlite3_bind_int(stmt, 3, error_code);
      if (failure_reason.empty()) {
        sqlite3_bind_null(stmt, 4);
      } else {
        sqlite3_bind_text(stmt, 4, failure_reason.c_str(), -1, SQLITE_TRANSIENT);
      }
      sqlite3_bind_double(stmt, 5, end_snapshot.charger_x);
      sqlite3_bind_double(stmt, 6, end_snapshot.charger_y);
      sqlite3_bind_double(stmt, 7, end_snapshot.charger_yaw);
      sqlite3_bind_double(stmt, 8, end_snapshot.map_x);
      sqlite3_bind_double(stmt, 9, end_snapshot.map_y);
      sqlite3_bind_double(stmt, 10, end_snapshot.map_yaw);
      sqlite3_bind_double(stmt, 11, session_distance_m_);
      sqlite3_bind_double(stmt, 12, session_angle_rad_);
      sqlite3_bind_int(stmt, 13, phase_switch_count_);
      if (success) {
        sqlite3_bind_double(stmt, 14, end_time);
      } else {
        sqlite3_bind_null(stmt, 14);
      }
      sqlite3_bind_int64(stmt, 15, active_session_row_id_);
      const int rc = sqlite3_step(stmt);
      sqlite3_finalize(stmt);
      if (rc != SQLITE_DONE) {
        warn("finish_session update failed: " + std::string(sqlite3_errmsg(db_)));
        ok = false;
      }
    }
  }

  bool committed = false;
  if (ok) {
    if (exec_sql("COMMIT;")) {
      committed = true;
    } else {
      exec_sql("ROLLBACK;");
    }
  } else if (transaction_started) {
    exec_sql("ROLLBACK;");
  }

  if (committed) {
    // 会话统计提交后再检查一次保留上限(兜底), 然后合并 WAL 到主库
    prune_old_sessions_locked();
    checkpoint_locked();
  }

  // 无论数据库是否成功写入，都结束当前内存中的 session 状态
  reset_session_state_locked();
}

}  // namespace capella_ros_dock
