#ifndef SOBITS_TELEOP__SOBITS_TELEOP_HPP_
#define SOBITS_TELEOP__SOBITS_TELEOP_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include "sobits_interfaces/action/move_to_pose.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <limits>
#include <map>
#include <set>
#include <vector>
#include <cmath>
#include <cstdint>
#include <urdf/model.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace sobits_teleop
{

struct Limit
{
  double lower = 0.0;
  double upper = 0.0;
};

struct JointMap
{
  std::string joint_group;
  std::string joint_name;
  std::string joint_trajectory_topic;
  // Enable: button and/or enable_axis. Both -1 means always enabled.
  int button = -1;
  int enable_axis = -1;
  int fast_button = -1;
  int fast_axis = -1;
  int axis = -1;
  int axis_sign = 1;
  // Only drive when |axis| exceeds this one, so a diagonal push on a shared
  // stick does not move both of its joints. -1 = no guard.
  int dominant_over = -1;
  float speed = 0.0f;
  float fast_speed = 0.0f;
  // How far the command may run ahead of the measured joint (rad or m), required.
  double max_lead = 0.0;
  // Optional jog range inside the URDF limits. A joint outside it is not pulled back.
  double min_pos = -std::numeric_limits<double>::infinity();
  double max_pos = std::numeric_limits<double>::infinity();
};

// One target group inside a locally-defined pose: joints + positions published
// together on one trajectory topic.
struct PoseJointGroup
{
  std::string joint_trajectory_topic;
  std::vector<std::string> joint_names;
  std::vector<double> positions;
  // Fires this group alone; the pose-level button still fires every group.
  int button = -1;
};

struct PoseMap
{
  std::string pose_name;
  int trigger = -1;   // optional modifier button; -1 = no modifier required
  int button = -1;
  // Non-empty = pose is defined in YAML and published as joint trajectories;
  // empty = fall back to the MoveToPose action (pose resolved server-side).
  std::vector<PoseJointGroup> joint_groups;
  double time_from_start = 3.0;  // seconds to reach the pose
};

// One group's share of a blend: the joints and the two poses' values for them.
struct PoseBlendGroup
{
  std::string joint_trajectory_topic;
  std::vector<std::string> joint_names;
  std::vector<double> from_positions;
  std::vector<double> to_positions;
};

// Sweeps between two poses. The input's sign picks the endpoint and its size
// the speed, so releasing leaves the joints where they are.
struct PoseBlendMap
{
  std::string name;
  std::vector<PoseBlendGroup> groups;
  int enable_axis = -1;     // -1 with no enable_button = always live
  int enable_button = -1;
  int axis = -1;
  int axis_sign = 1;
  int to_button = -1;       // button alternative to the axis
  int from_button = -1;
  int dominant_over = -1;   // skip while |axis| <= |this axis| (shared stick)
  double speed = 0.0;       // rad/s at full deflection
};

// Steps through an ordered list of poses, one per button press.
struct PoseCycleMap
{
  std::string name;
  std::vector<std::string> exclude_groups;
  std::vector<std::string> poses;
  int button = -1;
  size_t index = 0;
  rclcpp::Time last_press{0, 0, RCL_ROS_TIME};
};

struct CmdVelMap
{
  std::string topic;
  int button = -1;
  int fast_button = -1;
  int axis = -1;
  int fast_axis = -1;
  int linear_x_axis = -1;
  int linear_y_axis = -1;
  int angular_axis = -1;
  int axis_sign = 1;
  // scale/fast_scale are fractions of max_speed, which is the robot's limit.
  double linear_max = 0.0;
  double angular_max = 0.0;
  double linear_scale = 0.0;
  double angular_scale = 0.0;
  double fast_linear_scale = 0.0;
  double fast_angular_scale = 0.0;
};

// One joint inside a tracked group: which TF component drives it and how.
struct TrackedJoint
{
  std::string name;
  bool prismatic = false;    // false = rotation
  int component = 0;         // rotation: 0=roll,1=pitch,2=yaw; prismatic: 0=x,1=y,2=z
  double sign = 1.0;
};

// One control_tracking group: joints following a frame, any group name.
// Latches on its own axis, independent of every other tracked group.
struct QuestTrackedGroup
{
  std::string group;
  std::string joint_trajectory_topic;
  std::string target_frame_name = "hmd_odom";
  int enable_axis = -1;
  double motion_scale = 1.0;
  // Frame origin -> pivot the frame rotates about, in frame axes (zeros = frame origin).
  tf2::Vector3 pivot_offset{0.0, 0.0, 0.0};
  std::vector<TrackedJoint> joints;

  bool tracking = false;
  bool control_enabled = false;
  bool tf_ok_prev = false;
  tf2::Transform last_tf;
  std::vector<double> latched_positions;   // parallel to joints
};

struct QuestArmMap
{
  std::string group;        // planning group, e.g. "arm_left"
  std::string controller;   // log label only; set from the group name
  // TF the arm follows, and the frame it is re-broadcast as for RViz.
  std::string controller_frame_name;
  std::string controller_echo_frame_name;
  std::string end_effector_frame_name;
  std::string target_frame_name;
  std::string arm_joint_trajectory_topic;
  int enable_axis = -1;
  float motion_scale = 1.0f;
  // Proximity thresholds: arm only latches when controller is within these
  // distances of the robot end-effector. Set to <=0 to disable the check.
  double proximity_threshold = 0.15;       // metres (position)
  double proximity_angle_threshold = 0.52; // radians (~30 deg, orientation)
};

// Cartesian group driven by sticks instead of a tracked controller (PS4 /
// keyboard). It feeds the same target-TF + moveit_track_enabled path as a
// QuestArmMap, so the arm backend cannot tell the two apart: on enable the
// target latches onto the EE, then stick deflection integrates it as a velocity.
struct JoyCartesianMap
{
  std::string group;
  std::string end_effector_frame_name;
  std::string target_frame_name;
  std::string trajectory_topic;  // resolved name
  int enable_button = -1;  // deadman
  // Held together with enable_button: the sticks turn the hand instead of moving it.
  int rotate_button = -1;
  std::vector<int64_t> rotate_axes{0, 1, 3};  // roll, pitch, yaw
  std::vector<int64_t> axes{-1, -1, -1};      // base-frame x, y, z
  double linear_speed = 0.05;   // m/s at full deflection
  double angular_speed = 0.5;   // rad/s at full deflection

  bool latched = false;
  tf2::Transform target;
};

// Per-controller-side arm tracking state (one entry per "left"/"right" etc.).
struct ArmTrackState
{
  // Copied from the arm map so the TF loop never rebuilds frame names.
  std::string controller_frame_name;
  std::string controller_echo_frame_name;
  bool latched = false;
  bool just_latched = false;
  bool have_pub_prev = false;
  bool tf_ok = false;
  tf2::Transform current_tf;       // controller in base_footprint
  tf2::Transform current_tf_odom;  // same (kept for parity with existing math)
  tf2::Transform current_tf_ee;    // EE in base_footprint
  tf2::Transform T_ctrl_latch, T_ee_latch;
  tf2::Transform T_pub_prev;
  rclcpp::Time latch_time{0, 0, RCL_ROS_TIME};
};

class SOBITSTeleop : public rclcpp::Node {
public:
  explicit SOBITSTeleop(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Records the key, then forwards to get_parameter.
  template<typename T>
  bool get_param(const std::string & key, T & out)
  {
    read_keys_.insert(key);
    return this->get_parameter(key, out);
  }
  bool has_param(const std::string & key)
  {
    read_keys_.insert(key);
    return this->has_parameter(key);
  }
  // Marks a config subtree as entered even if left empty, so a group the code
  // chose not to populate isn't flagged the same as one never looked at.
  void mark_visited(const std::string & prefix) {visited_prefixes_.insert(prefix);}
  // Warns for unread keys under the known config prefixes; see .cpp for rules.
  void warn_unknown_parameters();

  bool parse_urdf_limits(const std::string & urdf_xml);
  void load_joint_limits();
  void load_parameters();
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
  void robot_tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg);
  void robot_tf_static_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg);
  void teleop();
  // Clamp value into joint's URDF limits; false (no clamp) if limits unknown.
  bool clamp_to_limits_checked(const std::string & joint, double & value);

  // Send one configured pose. Shared by the joy buttons and the reset service.
  // Publishes the pose, skipping any group named in exclude.
  bool send_pose(
    const PoseMap & pose_map, const std::vector<std::string> & exclude = {},
    const PoseJointGroup * only = nullptr);
  // Publish the tracking enable/disable state for one arm's planning group.
  void publish_arm_tracking(const std::string & arm, bool enabled);
  // True if any arm mapping's own enable axis is currently held.
  bool any_arm_enable_held();
  // Logs which optional config blocks are present/absent at startup.
  void report_config_summary();
  // True if controllers_name is absent (all enabled) or lists this block.
  bool controller_enabled(const std::string & name);
  // robot.yaml topic for a group; empty (and reported) if the group has none.
  std::string group_trajectory_topic(const std::string & group);
  // True if the button index is valid and currently down.
  bool button_down(int idx) const;
  // button_down, but false until the button is pressed again if it was held while a stick arm was engaged.
  bool button_enables(int idx) const;
  void update_stale_buttons();
  // True on the rising edge of a button (down now, up on the previous tick).
  bool button_pressed(int idx) const;
  // True if the axis index is valid and past the hold threshold.
  bool axis_held(int idx) const;
  // Axis value, or 0.0 when the index is out of range.
  double axis_value(int idx) const;
  // Runs the latch/ramp/rate-limit/publish pipeline for one arm controller.
  void process_arm(const QuestArmMap & m, ArmTrackState & st, bool head_tf_ok, bool arm_enabled);
  void process_joints();
  void process_poses();
  void process_pose_blends();
  void process_pose_cycles();
  const PoseMap * find_pose(const std::string & pose);
  // Reverse of group_trajectory_topic, for matching exclude_groups entries.
  std::string topic_group_name(const std::string & topic);
  void process_cmd_vel();
  void process_tracked_group(QuestTrackedGroup & g);
  // End-effector pose in base_frame_; false (with a warning naming `label`) without TF.
  bool lookup_end_effector(
    const std::string & label, const std::string & frame, tf2::Transform & out);
  void broadcast_in_base(const std::string & child_frame, const tf2::Transform & tf);
  // Integrates and broadcasts the stick-driven cartesian targets.
  void process_joy_cartesian();
  bool stick_arm_engaged() const;
  // True while Servo streams to the controller behind this trajectory topic.
  bool stick_arm_drives(const std::string & topic);
  // Looks up a Quest frame under base_footprint; rejects stale/invalid TF.
  bool lookup_quest_frame(
    const std::string & quest_frame, tf2::Transform & out,
    tf2::Transform * out_base = nullptr);

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr robot_tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr robot_tf_static_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  std::map<std::string,
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr>
  joint_pub;
  // Publishers to enable/disable MoveIt arm tracking per planning group
  // Key = planning_group name (e.g. "arm_left"), topic = <key>/moveit_track_enabled
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr>
  arm_track_pubs_;

  rclcpp_action::Client<sobits_interfaces::action::MoveToPose>::SharedPtr move_to_pose_client_;
  // Hand pose action clients, keyed by hand group name (e.g. "hand_left").
  // Created at startup from pose_action in each hand group's config.

  rclcpp::TimerBase::SharedPtr timer_;

  bool joint_state_initialized_ = false;
  bool joy_received_ = false;
  bool joy_lost_ = false;
  std::chrono::steady_clock::time_point last_joy_time_;
  bool requires_joint_states_ = false;
  bool has_cartesian_groups_ = false;
  // Previous tick's cmd_vel enable state, for edge-triggered stop publish.
  bool cmd_vel_was_enabled_ = false;

  std::string robot_description_source_node_;
  std::shared_ptr<rclcpp::AsyncParametersClient> async_param_client_;
  std::shared_future<std::vector<rclcpp::Parameter>> robot_desc_future_;
  rclcpp::TimerBase::SharedPtr urdf_timer_;
  bool urdf_loaded_ = false;
  bool robot_desc_requested_ = false;

  std::unordered_map<std::string, Limit> joint_limits_;

  // Config keys read via get_param/has_param, for warn_unknown_parameters().
  std::set<std::string> read_keys_;
  // Subtree roots entered via mark_visited(), for warn_unknown_parameters().
  std::set<std::string> visited_prefixes_;

  std::string robot_name_;
  std::string joint_states_topic_;
  std::vector<std::string> enabled_controllers_;
  std::map<std::string, JointMap> joint_mappings_;
  std::map<std::string, QuestArmMap> quest_arm_mappings_;
  std::map<std::string, QuestTrackedGroup> quest_tracked_groups_;
  // Ordered as in groups_name so select_button cycles predictably.
  std::vector<JoyCartesianMap> joy_cartesian_;
  // Cycles the active joy cartesian group (enable released); -1 = all groups live.
  int joy_cartesian_select_button_ = -1;
  std::vector<bool> stale_buttons_;  // see button_enables
  size_t joy_cartesian_selected_ = 0;
  // Max lead of a stick-driven target over the measured EE. Bounds windup when
  // the arm cannot follow (reach/joint limit), so releasing never lunges.
  static constexpr double kJoyCartesianMaxLeadLin = 0.05;  // m
  static constexpr double kJoyCartesianMaxLeadAng = 0.3;   // rad
  static constexpr double kJoyCartesianDeadzone = 0.12;
  std::map<std::string, double> joint_pos_;
  // Last jog command per joint. A joint under load rests below its command, so the next jog
  // continues from the command, unless something else moved the joint in between.
  struct JogState
  {
    double command = NAN;
    double rest = 0.0;      // measured position once settled after the release
    double idle_s = 0.0;
    bool settled = false;
  };
  std::map<std::string, JogState> jog_;
  static constexpr double kJogSettleTime = 0.5;      // s
  static constexpr double kJogMovedTolerance = 0.2;  // fraction of max_lead
  // Jogs stop this fraction of the range before the limit: Gazebo holds a joint that rests on it.
  static constexpr double kJogLimitMargin = 0.002;
  // Frame all Quest tracking resolves in; must be fixed to the arm's root.
  std::string base_frame_ = "base_footprint";
  double teleop_rate_hz_ = 100.0;
  double tick_period() const {return 1.0 / teleop_rate_hz_;}
  // Trajectory horizon, always two ticks: one tick stalls the controller on any
  // timer_ jitter, and a horizon past the tick leaves every goal unfinished.
  double dt() const {return 2.0 * tick_period();}

  std::vector<std::string> poses_name_;
  std::vector<PoseMap> pose_mappings_;
  std::vector<PoseBlendMap> pose_blends_;
  std::vector<PoseCycleMap> pose_cycles_;

  std::vector<float> latest_axes_;
  std::vector<int> latest_buttons_;
  std::vector<int> previous_buttons_;

  // controller_cartesian.groups_name: Quest-driven and stick-driven arms alike.
  std::vector<std::string> cartesian_groups_;

  bool arm_tracking_ = false;
  // Per-controller-side arm tracking state, keyed by controller ("left"/"right").
  std::map<std::string, ArmTrackState> arm_track_;

  // Latch timestamps use the soft-start ramp (grip-squeeze jerk suppression).
  // Seconds over which the post-latch delta ramps from 0 to full authority.
  static constexpr double kLatchSoftStartSec = 0.5;
  // Quest frames with stamps further than this from the wall clock are treated as
  // absent (a stale cache once caused a 12.6 cm uncommanded lunge).
  static constexpr double kQuestTfMaxAgeSec = 0.5;
  // Safety net: hard cap on how fast the published arm target may move, applied
  // after all other target math. Bounds the damage of any upstream fault.
  static constexpr double kMaxTargetLinVel = 0.5;  // m/s
  static constexpr double kMaxTargetAngVel = 1.5;  // rad/s

  // Hand pose toggle state per controller: true = open, false = closed

  // Current controller poses in base_footprint (recomputed every tick)
  tf2::Transform current_tf_hmd_;

  // Current controller poses in odom (wall-clock, recomputed every tick)
  tf2::Transform current_tf_hmd_odom_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<rclcpp::Clock> wall_clock_;
  // Single wall-clock buffer for all TFs (Quest wall-clock + robot re-stamped).
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  CmdVelMap cvm_;
};

}  // namespace sobits_teleop

#endif  // SOBITS_TELEOP__SOBITS_TELEOP_HPP_
