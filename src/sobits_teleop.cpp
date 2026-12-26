#include "sobits_teleop/sobits_teleop.hpp"

namespace sobits_teleop
{

// Axis value above which a hold-style axis (trigger/mode switch) reads as "on".
constexpr double kAxisHoldThreshold = 0.5;
// Without a joy message for this long, everything counts as released (controller unplugged).
constexpr std::chrono::milliseconds kJoyTimeout{500};
// The controller restarts from the measured position at every message: with a longer time it
// only gets part of the way while jogging, and the joint jumps the rest at release.
constexpr double kJogTimeFromStart = 0.001;

SOBITSTeleop::SOBITSTeleop(const rclcpp::NodeOptions & options)
: Node(
    "sobits_teleop",
    rclcpp::NodeOptions(options)
    .allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true)),
  wall_clock_(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)),
  tf_buffer_(std::make_shared<tf2_ros::Buffer>(
      wall_clock_,
      tf2::Duration(std::chrono::seconds(30))))
{
  // Action server name is configurable so this works for any robot exposing a
  // MoveToPose server under a different name; defaults to "move_to_pose".
  std::string pose_action_name = "move_to_pose";
  get_param("controller_poses.pose_action", pose_action_name);
  move_to_pose_client_ = rclcpp_action::create_client<sobits_interfaces::action::MoveToPose>(
      this, pose_action_name);

  joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
    "joy", 10,
    std::bind(&SOBITSTeleop::joy_callback, this, std::placeholders::_1));

  // Dynamic TFs: robot (sim-time) + Quest (wall-clock) — re-stamp sim-time ones.
  robot_tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100).best_effort(),
    std::bind(&SOBITSTeleop::robot_tf_callback, this, std::placeholders::_1));

  // Static TFs: fixed joints (hand_*_end_effector_link etc.) published once on /tf_static.
  // Use transient-local QoS so we receive the latched message even if we subscribe late.
  robot_tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static",
    rclcpp::QoS(100).transient_local().reliable(),
    std::bind(&SOBITSTeleop::robot_tf_static_callback, this, std::placeholders::_1));

  // Set an absolute name for robots whose robot_state_publisher runs outside this namespace.
  robot_description_source_node_ = "robot_state_publisher";
  get_param("robot_topic_name.robot_description_node", robot_description_source_node_);
  async_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this,
      robot_description_source_node_);

  urdf_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(200),
    std::bind(&SOBITSTeleop::load_joint_limits, this));

  load_parameters();

  if (!this->has_parameter("teleop_rate_hz")) {
    this->declare_parameter("teleop_rate_hz", teleop_rate_hz_);
  }
  this->get_parameter("teleop_rate_hz", teleop_rate_hz_);
  if (teleop_rate_hz_ < 1.0 || teleop_rate_hz_ > 1000.0) {
    RCLCPP_WARN(get_logger(),
      "teleop_rate_hz=%.2f is out of sane bounds [1, 1000] — clamping", teleop_rate_hz_);
    teleop_rate_hz_ = std::clamp(teleop_rate_hz_, 1.0, 1000.0);
  }

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / teleop_rate_hz_),
    std::bind(&SOBITSTeleop::teleop, this));
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
}

void SOBITSTeleop::load_joint_limits()
{
  if (!requires_joint_states_) {return;}
  if (urdf_loaded_) {return;}

  if (!async_param_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "Parameter service not ready for %s", robot_description_source_node_.c_str());
    return;
  }

  if (!robot_desc_requested_) {
    robot_desc_future_ = async_param_client_->get_parameters({"robot_description"});
    robot_desc_requested_ = true;
    return;
  }

  if (robot_desc_future_.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
    return;
  }

  std::vector<rclcpp::Parameter> params;
  try {
    params = robot_desc_future_.get();
  } catch (...) {
    robot_desc_requested_ = false;
    return;
  }
  robot_desc_requested_ = false;

  if (params.empty() || params[0].get_type() != rclcpp::ParameterType::PARAMETER_STRING) {return;}

  const std::string urdf_xml = params[0].as_string();
  if (urdf_xml.empty()) {return;}

  if (!parse_urdf_limits(urdf_xml)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Failed to parse URDF limits");
    return;
  }

  urdf_loaded_ = true;
  urdf_timer_.reset();
  RCLCPP_INFO(get_logger(), "Joint limits loaded (%zu joints)", joint_limits_.size());
}

bool SOBITSTeleop::parse_urdf_limits(const std::string & urdf_xml)
{
  urdf::Model model;

  if (!model.initString(urdf_xml)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF");
    return false;
  }

  joint_limits_.clear();

  for (const auto & joint_pair : model.joints_) {

    const auto & joint = joint_pair.second;

    if (!joint) {continue;}

    if (joint->limits) {
      Limit lim;
      lim.lower = joint->limits->lower;
      lim.upper = joint->limits->upper;

      joint_limits_[joint->name] = lim;
    }
  }

  return true;
}

// Refuse to command a joint whose URDF limits aren't loaded yet.
bool SOBITSTeleop::clamp_to_limits_checked(const std::string & joint, double & value)
{
  auto it = joint_limits_.find(joint);
  if (it == joint_limits_.end()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "No URDF limits for '%s' yet — skipping command", joint.c_str());
    return false;
  }
  const auto [lo, hi] = std::minmax({it->second.lower, it->second.upper});
  value = std::clamp(value, lo, hi);
  return true;
}

void SOBITSTeleop::publish_arm_tracking(const std::string & arm, bool enabled)
{
  jog_.clear();  // the arm backend moves the joints
  auto it = arm_track_pubs_.find(arm);
  if (it == arm_track_pubs_.end()) {return;}
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  it->second->publish(msg);
}

// True if any arm's own enable axis is currently held (drives the shared release path).
bool SOBITSTeleop::any_arm_enable_held()
{
  for (const auto & [name, m] : quest_arm_mappings_) {
    if (axis_held(m.enable_axis)) {
      return true;
    }
  }
  return false;
}

std::string SOBITSTeleop::group_trajectory_topic(const std::string & group)
{
  std::string topic;
  get_param("robot_topic_name.joint_trajectory_topic." + group, topic);
  if (topic.empty()) {
    RCLCPP_ERROR(get_logger(),
      "Group '%s' has no robot_topic_name.joint_trajectory_topic entry — skipping",
      group.c_str());
  }
  return topic;
}

// Reports which optional config blocks this device.yaml supplies, so a block
// missing on one robot is visible at startup instead of silently doing nothing.
const PoseMap * SOBITSTeleop::find_pose(const std::string & pose)
{
  for (const auto & pm : pose_mappings_) {
    if (pm.pose_name == pose) {return &pm;}
  }
  return nullptr;
}

std::string SOBITSTeleop::topic_group_name(const std::string & topic)
{
  const std::string prefix = "robot_topic_name.joint_trajectory_topic.";
  const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : overrides) {
    if (name.rfind(prefix, 0) != 0) {continue;}
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
      value.get<std::string>() == topic)
    {
      return name.substr(prefix.size());
    }
  }
  return std::string();
}

// Omitting controllers_name enables every block; listing it enables only those
// named, so commenting one line out disables that controller.
bool SOBITSTeleop::controller_enabled(const std::string & name)
{
  if (enabled_controllers_.empty()) {return true;}
  return std::find(enabled_controllers_.begin(), enabled_controllers_.end(), name) !=
         enabled_controllers_.end();
}

void SOBITSTeleop::report_config_summary()
{
  const std::pair<const char *, bool> blocks[] = {
    {"controller_joints", !joint_mappings_.empty()},
    {"controller_poses", !pose_mappings_.empty()},
    {"controller_velocity", cvm_.button >= 0 || cvm_.axis >= 0},
    {"controller_tracking", !quest_tracked_groups_.empty()},
    {"controller_cartesian", has_cartesian_groups_},
  };

  std::string configured, absent;
  for (const auto & [name, present] : blocks) {
    std::string & dst = present ? configured : absent;
    if (!dst.empty()) {dst += ", ";}
    dst += name;
  }

  RCLCPP_INFO(get_logger(), "Config: %s",
    configured.empty() ? "no control blocks configured" : configured.c_str());
  if (!absent.empty()) {
    RCLCPP_INFO(get_logger(), "Config: not configured — %s", absent.c_str());
  }
}

bool SOBITSTeleop::button_down(int idx) const
{
  return idx >= 0 && idx < static_cast<int>(latest_buttons_.size()) && latest_buttons_[idx] == 1;
}

bool SOBITSTeleop::button_pressed(int idx) const
{
  return button_down(idx) &&
         (previous_buttons_.empty() ||
         idx >= static_cast<int>(previous_buttons_.size()) ||
         previous_buttons_[idx] == 0);
}

bool SOBITSTeleop::axis_held(int idx) const
{
  return idx >= 0 && idx < static_cast<int>(latest_axes_.size()) &&
         latest_axes_[idx] > kAxisHoldThreshold;
}

double SOBITSTeleop::axis_value(int idx) const
{
  return (idx >= 0 && idx < static_cast<int>(latest_axes_.size())) ? latest_axes_[idx] : 0.0;
}

// EE lookup, latch, soft-start ramp, rate limiter, and target broadcast for one arm.
void SOBITSTeleop::process_arm(
  const QuestArmMap & m, ArmTrackState & st, bool /*head_tf_ok*/,
  bool arm_enabled)
{
  bool ee_ok = false;
  try {
    geometry_msgs::msg::TransformStamped ee_msg = tf_buffer_->lookupTransform(
      base_frame_,
      m.end_effector_frame_name,
        tf2::TimePointZero,
        tf2::Duration(0)
    );
    tf2::fromMsg(ee_msg.transform, st.current_tf_ee);
    ee_ok = true;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
      "%s EE TF lookup failed: %s", m.controller.c_str(), ex.what());
  }

  // Compute raw target in base_footprint space (HMD + scaled controller delta from HMD).
  tf2::Transform T_target;
  {
    tf2::Vector3 hmd_pos_odom = current_tf_hmd_odom_.getOrigin();
    tf2::Vector3 delta_odom = st.current_tf_odom.getOrigin() - hmd_pos_odom;
    T_target.setOrigin(hmd_pos_odom + delta_odom * m.motion_scale);
    T_target.setRotation(st.current_tf_odom.getRotation());
  }

  // Releasing this arm's own grip unlatches it, independent of the other arm.
  if (!arm_enabled && st.latched) {
    st.latched = false;
    st.have_pub_prev = false;
    publish_arm_tracking(m.group, false);
    RCLCPP_INFO(this->get_logger(), "%s arm unlatched (grip released)", m.controller.c_str());
  }

  // Per-arm latch on grip: proximity check skipped when thresholds are 0;
  // the target is re-zeroed onto the EE so tracking starts jump-free.
  if (arm_enabled && !st.latched && ee_ok) {
    bool prox_ok = true;
    if (m.proximity_threshold > 0.0 || m.proximity_angle_threshold > 0.0) {
      tf2::Vector3 pos_diff = st.current_tf.getOrigin() - st.current_tf_ee.getOrigin();
      double pos_err = pos_diff.length();
      tf2::Quaternion q_diff =
        st.current_tf_ee.getRotation().inverse() * st.current_tf.getRotation();
      q_diff.normalize();
      double angle_err = 2.0 * std::acos(std::clamp(std::abs(q_diff.w()), 0.0, 1.0));

      if (m.proximity_threshold > 0.0 && pos_err > m.proximity_threshold) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 1000,
          "%s arm: controller %.3f m from EE (threshold %.3f m) — move controller to EE before gripping",
          m.controller.c_str(), pos_err, m.proximity_threshold);
        prox_ok = false;
      }
      if (prox_ok && m.proximity_angle_threshold > 0.0 &&
        angle_err > m.proximity_angle_threshold)
      {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 1000,
          "%s arm: controller %.1f deg from EE orientation (threshold %.1f deg) — align controller before gripping",
          m.controller.c_str(),
          angle_err * 180.0 / M_PI,
          m.proximity_angle_threshold * 180.0 / M_PI);
        prox_ok = false;
      }
    }
    if (prox_ok) {
      st.latched = true;
      st.just_latched = true;
      st.T_ctrl_latch = st.current_tf_odom;
      st.T_ee_latch = st.current_tf_ee;
      st.latch_time = this->now();
      st.have_pub_prev = false;
    }
  }

  // While latched: target = EE_latch + controller-only delta (the HMD term would leak
  // head sway); a soft-start ramp keeps the grip-squeeze jerk from moving the arm.
  tf2::Transform T_pub = T_target;
  if (st.latched) {
    const double ramp = std::clamp(
      (this->now() - st.latch_time).seconds() / kLatchSoftStartSec, 0.0, 1.0);
    const tf2::Vector3 dpos =
      (st.current_tf_odom.getOrigin() - st.T_ctrl_latch.getOrigin()) *
      static_cast<double>(m.motion_scale) * ramp;
    T_pub.setOrigin(st.T_ee_latch.getOrigin() + dpos);
    tf2::Quaternion q_delta =
      st.current_tf_odom.getRotation() * st.T_ctrl_latch.getRotation().inverse();
    q_delta = tf2::Quaternion::getIdentity().slerp(q_delta.normalized(), ramp);
    T_pub.setRotation((q_delta * st.T_ee_latch.getRotation()).normalized());

    // Safety net: rate-limit target motion so upstream faults can only crawl, never jump.
    if (st.have_pub_prev) {
      const double dt_s = tick_period();
      const double max_lin = kMaxTargetLinVel * dt_s;
      tf2::Vector3 dp = T_pub.getOrigin() - st.T_pub_prev.getOrigin();
      const double d = dp.length();
      if (d > max_lin) {
        T_pub.setOrigin(st.T_pub_prev.getOrigin() + dp * (max_lin / d));
      }
      const double max_ang = kMaxTargetAngVel * dt_s;
      tf2::Quaternion q_step =
        T_pub.getRotation() * st.T_pub_prev.getRotation().inverse();
      const double ang = q_step.normalized().getAngleShortestPath();
      if (ang > max_ang) {
        T_pub.setRotation(st.T_pub_prev.getRotation()
          .slerp(T_pub.getRotation(), max_ang / ang).normalized());
      }
    }
    st.T_pub_prev = T_pub;
    st.have_pub_prev = true;
  }

  // Publish target under base_footprint (visualization — stays fixed in robot space).
  geometry_msgs::msg::TransformStamped target_msg;
  target_msg.header.stamp = this->now();
  target_msg.header.frame_id = base_frame_;
  target_msg.child_frame_id = m.target_frame_name;
  target_msg.transform = tf2::toMsg(T_pub);
  tf_broadcaster_->sendTransform(target_msg);

  // Enable tracking only after the first re-zeroed target is on TF, else a
  // waking backend would plan toward the stale pre-latch target.
  if (st.just_latched) {
    st.just_latched = false;
    const char * prox_note = (m.proximity_threshold <= 0.0 &&
      m.proximity_angle_threshold <= 0.0) ?
      " (calibration skipped)" : "";
    // Publish on every latch, not just the first (re-latch after unlatch).
    publish_arm_tracking(m.group, true);
    if (!arm_tracking_) {
      arm_tracking_ = true;
      RCLCPP_INFO(this->get_logger(), "Arm tracking started (%s latched%s)",
        m.controller.c_str(), prox_note);
    } else {
      RCLCPP_INFO(this->get_logger(), "%s arm latched%s", m.controller.c_str(), prox_note);
    }
  }
}

void SOBITSTeleop::load_parameters()
{
  get_param("robot_topic_name.joint_states_topic", joint_states_topic_);
  get_param("robot_topic_name.base_frame", base_frame_);
  get_param("controllers_name", enabled_controllers_);
  // Robot limits; controller_velocity scales are fractions of these.
  get_param("base_max_speed.linear", cvm_.linear_max);
  get_param("base_max_speed.angular", cvm_.angular_max);

  // robot.yaml lists every group's topic; a device.yaml only uses a subset.
  mark_visited("robot_topic_name.joint_trajectory_topic");
  // Read only by arm_backend_servo.launch.py.
  read_keys_.insert("robot_topic_name.move_group_node");

  get_param("robot_topic_name.cmd_vel_topic", cvm_.topic);
  if (!cvm_.topic.empty()) {  // no base (floating rigs): no cmd_vel
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      cvm_.topic, 10);
  }

  // Load joint parameters
  if (controller_enabled("controller_joints") &&
    has_param("controller_joints.groups_name"))
  {
    std::vector<std::string> joint_groups;
    get_param("controller_joints.groups_name", joint_groups);

    for (const auto & joint_group : joint_groups) {
      std::vector<std::string> joint_names;
      if (!get_param("controller_joints." + joint_group + ".joints_name", joint_names)) {
        mark_visited("controller_joints." + joint_group);
        continue;
      }

      for (const auto & joint_name : joint_names) {
        JointMap jm;
        jm.joint_group = joint_group;
        jm.joint_name = joint_name;
        get_param("controller_joints." + joint_group + "." + joint_name + ".button",
            jm.button);
        get_param("controller_joints." + joint_group + "." + joint_name + ".enable_axis",
            jm.enable_axis);
        get_param("controller_joints." + joint_group + "." + joint_name + ".fast_button",
            jm.fast_button);
        get_param("controller_joints." + joint_group + "." + joint_name + ".fast_axis",
            jm.fast_axis);
        get_param("controller_joints." + joint_group + "." + joint_name + ".axis", jm.axis);
        get_param("controller_joints." + joint_group + "." + joint_name + ".axis_sign",
            jm.axis_sign);
        get_param("controller_joints." + joint_group + "." + joint_name + ".dominant_over",
            jm.dominant_over);
        get_param("controller_joints." + joint_group + "." + joint_name + ".speed",
            jm.speed);
        get_param("controller_joints." + joint_group + "." + joint_name + ".fast_speed",
            jm.fast_speed);
        get_param("controller_joints." + joint_group + "." + joint_name + ".max_lead",
            jm.max_lead);
        jm.joint_trajectory_topic = group_trajectory_topic(joint_group);
        if (jm.joint_trajectory_topic.empty()) {continue;}
        if (jm.max_lead <= 0.0) {
          RCLCPP_ERROR(get_logger(), "Joint '%s' needs max_lead > 0 (rad or m) — skipping",
            joint_name.c_str());
          continue;
        }

        joint_mappings_[joint_name] = jm;
        joint_pub[jm.joint_trajectory_topic] = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
          jm.joint_trajectory_topic, 10);
      }
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu joint parameters from rosparam", joint_mappings_.size());
  }

  // Load pose parameters. "trigger" is an optional modifier button held while
  // pressing the pose button; omit it to bind the pose button on its own.
  if (controller_enabled("controller_poses") &&
    has_param("controller_poses.poses.poses_name"))
  {
    get_param("controller_poses.poses.poses_name", poses_name_);
    for (const auto & pose_name : poses_name_) {
      PoseMap pm{};
      pm.pose_name = pose_name;
      get_param("controller_poses.trigger", pm.trigger);
      get_param("controller_poses.poses." + pose_name + ".button", pm.button);

      const std::string base = "controller_poses.poses." + pose_name;
      // Shared default first, then the per-pose override.
      get_param("controller_poses.time_from_start", pm.time_from_start);
      get_param(base + ".time_from_start", pm.time_from_start);

      // A pose defined in YAML lists the groups it drives; each group names the
      // robot.yaml joint group whose trajectory topic carries it.
      std::vector<std::string> groups;
      get_param(base + ".groups_name", groups);

      // Single-group shorthand: joints/positions directly under the pose.
      if (groups.empty() && has_param(base + ".joints_name")) {
        groups.push_back("");
      }

      for (const auto & g : groups) {
        const std::string gbase = g.empty() ? base : base + "." + g;
        mark_visited(gbase);
        PoseJointGroup pg{};
        get_param(gbase + ".joints_name", pg.joint_names);
        get_param(gbase + ".positions", pg.positions);

        if (pg.joint_names.empty()) {
          RCLCPP_ERROR(get_logger(),
            "Pose '%s' group '%s' lists no joints — skipping that group",
            pose_name.c_str(), g.c_str());
          continue;
        }
        if (pg.joint_names.size() != pg.positions.size()) {
          RCLCPP_ERROR(get_logger(),
            "Pose '%s' group '%s': %zu joints but %zu positions — skipping that group",
            pose_name.c_str(), g.c_str(), pg.joint_names.size(), pg.positions.size());
          continue;
        }

        get_param(gbase + ".button", pg.button);
        // Topic: explicit override, else the joint group's robot.yaml topic.
        get_param(gbase + ".joint_trajectory_topic", pg.joint_trajectory_topic);
        if (pg.joint_trajectory_topic.empty() && !g.empty()) {
          get_param("robot_topic_name.joint_trajectory_topic." + g,
              pg.joint_trajectory_topic);
        }
        if (pg.joint_trajectory_topic.empty()) {
          RCLCPP_ERROR(get_logger(),
            "Pose '%s' group '%s': no trajectory topic (set joint_trajectory_topic or "
            "name a group from robot_topic_name) — skipping that group",
            pose_name.c_str(), g.c_str());
          continue;
        }

        if (joint_pub.find(pg.joint_trajectory_topic) == joint_pub.end()) {
          joint_pub[pg.joint_trajectory_topic] =
            this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            pg.joint_trajectory_topic, 10);
        }
        pm.joint_groups.push_back(pg);
      }

      pose_mappings_.push_back(pm);
      RCLCPP_INFO(get_logger(), "Pose '%s': %s", pose_name.c_str(),
        pm.joint_groups.empty() ?
            "no joints defined — using MoveToPose action" :
            "defined in YAML — publishing joint trajectories");
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu pose parameters from rosparam", pose_mappings_.size());
  }

  // Blends sweep one group between two poses, so they load after the poses.
  std::vector<std::string> blend_names;
  if (controller_enabled("controller_poses") &&
    get_param("controller_poses.blends.blends_name", blend_names))
  {
    for (const auto & bname : blend_names) {
      const std::string base = "controller_poses.blends." + bname;
      PoseBlendMap bl;
      bl.name = bname;
      get_param(base + ".enable_axis", bl.enable_axis);
      get_param(base + ".enable_button", bl.enable_button);
      get_param(base + ".axis", bl.axis);
      get_param(base + ".axis_sign", bl.axis_sign);
      get_param(base + ".to_button", bl.to_button);
      get_param(base + ".from_button", bl.from_button);
      get_param(base + ".dominant_over", bl.dominant_over);
      get_param(base + ".speed", bl.speed);

      std::vector<std::string> exclude;
      std::string from_pose, to_pose;
      get_param(base + ".exclude_groups", exclude);
      get_param(base + ".from", from_pose);
      get_param(base + ".to", to_pose);

      const PoseMap * from_pm = find_pose(from_pose);
      const PoseMap * to_pm = find_pose(to_pose);
      if (!from_pm || !to_pm) {
        RCLCPP_ERROR(get_logger(), "Blend '%s': pose '%s' or '%s' is not defined — skipping",
          bname.c_str(), from_pose.c_str(), to_pose.c_str());
        continue;
      }

      // Every group both poses define, minus the excluded ones.
      for (const auto & fg : from_pm->joint_groups) {
        if (std::find(exclude.begin(), exclude.end(),
          topic_group_name(fg.joint_trajectory_topic)) != exclude.end())
        {
          continue;
        }
        const PoseJointGroup * tg = nullptr;
        for (const auto & g : to_pm->joint_groups) {
          if (g.joint_trajectory_topic == fg.joint_trajectory_topic) {tg = &g; break;}
        }
        if (!tg) {continue;}

        PoseBlendGroup bg;
        bg.joint_trajectory_topic = fg.joint_trajectory_topic;
        for (size_t i = 0; i < fg.joint_names.size(); ++i) {
          for (size_t k = 0; k < tg->joint_names.size(); ++k) {
            if (tg->joint_names[k] != fg.joint_names[i]) {continue;}
            if (i >= fg.positions.size() || k >= tg->positions.size()) {break;}
            bg.joint_names.push_back(fg.joint_names[i]);
            bg.from_positions.push_back(fg.positions[i]);
            bg.to_positions.push_back(tg->positions[k]);
            break;
          }
        }
        if (!bg.joint_names.empty()) {bl.groups.push_back(bg);}
      }
      if (bl.groups.empty()) {
        RCLCPP_ERROR(get_logger(), "Blend '%s': poses share no joints — skipping",
          bname.c_str());
        continue;
      }
      pose_blends_.push_back(bl);
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu pose blend(s) from rosparam", pose_blends_.size());
  }

  std::vector<std::string> cycle_names;
  if (controller_enabled("controller_poses") &&
    get_param("controller_poses.cycles.cycles_name", cycle_names))
  {
    for (const auto & cname : cycle_names) {
      const std::string base = "controller_poses.cycles." + cname;
      PoseCycleMap pc;
      pc.name = cname;
      get_param(base + ".button", pc.button);
      get_param(base + ".exclude_groups", pc.exclude_groups);
      get_param(base + ".poses", pc.poses);

      bool all_defined = true;
      for (const auto & pn : pc.poses) {
        if (!find_pose(pn)) {all_defined = false; break;}
      }
      if (pc.poses.size() < 2 || !all_defined) {
        RCLCPP_ERROR(get_logger(),
          "Cycle '%s': needs two or more poses that are all defined — skipping",
          cname.c_str());
        continue;
      }
      pose_cycles_.push_back(pc);
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu pose cycle(s) from rosparam", pose_cycles_.size());
  }

  // Load cmd_vel parameters. Either button-based or axis-based enable is allowed.
  if (controller_enabled("controller_velocity") &&
    (has_param("controller_velocity.enable_button") ||
    has_param("controller_velocity.enable_axis")))
  {
    get_param("controller_velocity.enable_button", cvm_.button);
    get_param("controller_velocity.fast_enable_button", cvm_.fast_button);
    get_param("controller_velocity.enable_axis", cvm_.axis);
    get_param("controller_velocity.fast_enable_axis", cvm_.fast_axis);
    get_param("controller_velocity.axis_sign", cvm_.axis_sign);
    get_param("controller_velocity.linear.x_axis", cvm_.linear_x_axis);
    get_param("controller_velocity.linear.y_axis", cvm_.linear_y_axis);
    get_param("controller_velocity.linear.scale", cvm_.linear_scale);
    get_param("controller_velocity.linear.fast_scale", cvm_.fast_linear_scale);
    get_param("controller_velocity.angular.axis", cvm_.angular_axis);
    get_param("controller_velocity.angular.scale", cvm_.angular_scale);
    get_param("controller_velocity.angular.fast_scale", cvm_.fast_angular_scale);
    RCLCPP_INFO(get_logger(), "Loaded control_velocity parameters from rosparam");
  }
  // Tracked groups: joints follow a frame's motion since the latch.
  std::vector<std::string> tracking_groups;
  if (controller_enabled("controller_tracking") &&
    has_param("controller_tracking.groups_name"))
  {
    get_param("controller_tracking.groups_name", tracking_groups);
    for (const auto & group : tracking_groups) {
      // A group lists its joints in joints_name, then describes each one below.
      std::vector<std::string> joint_names;
      get_param("controller_tracking." + group + ".joints_name", joint_names);

      if (joint_names.empty()) {
        RCLCPP_ERROR(get_logger(),
          "Tracking group '%s' lists no joints_name — skipping", group.c_str());
        continue;
      }
      {
        const auto & overrides =
          this->get_node_parameters_interface()->get_parameter_overrides();
        QuestTrackedGroup g{};
        g.group = group;
        get_param("controller_tracking." + group + ".enable_axis", g.enable_axis);
        get_param("controller_tracking." + group + ".target_frame_name", g.target_frame_name);
        get_param("controller_tracking." + group + ".motion_scale", g.motion_scale);
        std::vector<double> pivot;
        if (get_param("controller_tracking." + group + ".pivot_offset", pivot)) {
          if (pivot.size() == 3) {
            g.pivot_offset = tf2::Vector3(pivot[0], pivot[1], pivot[2]);
          } else {
            RCLCPP_ERROR(get_logger(),
              "Tracking group '%s': pivot_offset needs 3 values, got %zu — using zeros",
              group.c_str(), pivot.size());
          }
        }

        for (const auto & jname : joint_names) {
          const std::string jprefix = "controller_tracking." + group + "." + jname;
          std::string type, axis;
          get_param(jprefix + ".type", type);
          get_param(jprefix + ".axis", axis);
          // sign: YAML "1"/"-1" parses as an integer override; read via the raw
          // override value so both int and double authoring styles work.
          double sign = 1.0;
          const std::string sign_key = jprefix + ".sign";
          read_keys_.insert(sign_key);
          auto sign_it = overrides.find(sign_key);
          if (sign_it != overrides.end()) {
            sign = (sign_it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) ?
              static_cast<double>(sign_it->second.get<int64_t>()) :
              sign_it->second.get<double>();
          }

          TrackedJoint tj;
          tj.name = jname;
          tj.sign = sign;
          if (type == "rotation") {
            tj.prismatic = false;
            if (axis == "roll") {tj.component = 0;} else if (axis == "pitch") {
              tj.component = 1;
            } else if (axis == "yaw") {tj.component = 2;} else {
              RCLCPP_ERROR(get_logger(),
                "Target group '%s' joint '%s': invalid rotation axis '%s' — skipping joint",
                group.c_str(), jname.c_str(), axis.c_str());
              continue;
            }
          } else if (type == "prismatic") {
            tj.prismatic = true;
            if (axis == "x") {tj.component = 0;} else if (axis == "y") {
              tj.component = 1;
            } else if (axis == "z") {tj.component = 2;} else {
              RCLCPP_ERROR(get_logger(),
                "Target group '%s' joint '%s': invalid prismatic axis '%s' — skipping joint",
                group.c_str(), jname.c_str(), axis.c_str());
              continue;
            }
          } else {
            RCLCPP_ERROR(get_logger(),
              "Target group '%s' joint '%s': unknown type '%s' — skipping joint",
              group.c_str(), jname.c_str(), type.c_str());
            continue;
          }
          g.joints.push_back(tj);
        }

        if (g.joints.empty()) {
          RCLCPP_ERROR(get_logger(), "Target group '%s' has no usable joints — skipping",
            group.c_str());
          continue;
        }

        g.joint_trajectory_topic = group_trajectory_topic(group);
        if (g.joint_trajectory_topic.empty()) {continue;}

        g.latched_positions.assign(g.joints.size(), 0.0);
        joint_pub[g.joint_trajectory_topic] =
          this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
          g.joint_trajectory_topic, 10);
        quest_tracked_groups_[group] = g;
      }
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu tracking group(s) from rosparam",
      quest_tracked_groups_.size());
  }

  // Cartesian groups: an end effector follows a controller's pose.
  if (controller_enabled("controller_cartesian") &&
    has_param("controller_cartesian.groups_name"))
  {
    get_param("controller_cartesian.groups_name", cartesian_groups_);
    get_param("controller_cartesian.select_button", joy_cartesian_select_button_);
    for (const auto & group : cartesian_groups_) {
      const std::string p = "controller_cartesian." + group + ".";
      const bool is_arm = has_param(p + "end_effector_frame_name");
      // controller_frame_name = Quest drives the target; otherwise any stick key
      // marks a PS4/keyboard arm. Deciding on any stick key (not only `axes`)
      // keeps a misspelt `axes` reported as a stick-arm error, not a Quest one.
      static const char * kStickKeys[] = {
        "axes", "axis_signs", "enable_button", "mode_button",
        "linear_speed", "angular_speed", "deadzone"};
      bool has_stick_key = false;
      for (const char * k : kStickKeys) {
        has_stick_key = has_stick_key || has_param(p + k);
      }
      const bool is_joy = is_arm && !has_param(p + "controller_frame_name") && has_stick_key;

      if (is_joy) {
        JoyCartesianMap jm{};
        jm.group = group;
        get_param(p + "end_effector_frame_name", jm.end_effector_frame_name);
        get_param(p + "target_frame_name", jm.target_frame_name);
        get_param(p + "enable_button", jm.enable_button);
        get_param(p + "enable_axis", jm.enable_axis);
        get_param(p + "mode_button", jm.mode_button);
        get_param(p + "axes", jm.axes);
        // Accept [1, -1, 1] as well as [1.0, -1.0, 1.0].
        if (has_param(p + "axis_signs")) {
          const auto prm = get_parameter(p + "axis_signs");
          if (prm.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
            const auto v = prm.as_integer_array();
            jm.axis_signs.assign(v.begin(), v.end());
          } else {
            jm.axis_signs = prm.as_double_array();
          }
        }
        get_param(p + "linear_speed", jm.linear_speed);
        get_param(p + "angular_speed", jm.angular_speed);
        get_param(p + "deadzone", jm.deadzone);
        // jm.axes defaults to {-1,-1,-1}, so a missing key must be caught here or
        // the arm would load and silently never move.
        if (!has_param(p + "axes")) {
          RCLCPP_ERROR(get_logger(),
            "Stick cartesian group '%s' has no 'axes' (check the key spelling) — skipping",
            group.c_str());
          continue;
        }
        if (jm.target_frame_name.empty() || jm.axes.size() != 3 ||
          jm.axis_signs.size() != 3)
        {
          RCLCPP_ERROR(get_logger(),
            "Stick cartesian group '%s' needs target_frame_name, 3 axes and 3 "
            "axis_signs — skipping", group.c_str());
          continue;
        }
        if (jm.enable_button < 0 && jm.enable_axis < 0) {
          RCLCPP_ERROR(get_logger(),
            "Stick cartesian group '%s' needs enable_button or enable_axis "
            "(a deadman) — skipping", group.c_str());
          continue;
        }
        jm.trajectory_topic = get_node_topics_interface()->resolve_topic_name(
          group_trajectory_topic(group));
        joy_cartesian_.push_back(jm);
        continue;
      }

      if (is_arm) {
        QuestArmMap am{};
        am.group = group;
        get_param("controller_cartesian." + group + ".end_effector_frame_name",
            am.end_effector_frame_name);
        get_param("controller_cartesian." + group + ".target_frame_name", am.target_frame_name);
        get_param("controller_cartesian." + group + ".motion_scale", am.motion_scale);
        get_param("controller_cartesian." + group + ".enable_axis", am.enable_axis);
        am.arm_joint_trajectory_topic = group_trajectory_topic(group);
        if (am.arm_joint_trajectory_topic.empty()) {continue;}
        // Optional proximity thresholds — defaults are set in the struct
        if (has_param("controller_cartesian." + group + ".proximity_threshold")) {
          get_param("controller_cartesian." + group + ".proximity_threshold",
              am.proximity_threshold);
        }
        if (has_param("controller_cartesian." + group + ".proximity_angle_threshold")) {
          get_param("controller_cartesian." + group + ".proximity_angle_threshold",
              am.proximity_angle_threshold);
        }

        // Frames default from the controller side so older configs still work.
        get_param("controller_cartesian." + group + ".controller_frame_name",
            am.controller_frame_name);
        get_param("controller_cartesian." + group + ".controller_echo_frame_name",
            am.controller_echo_frame_name);
        // Log label only; the frames below carry the real identity.
        am.controller = group;

        if (am.controller_frame_name.empty() || am.controller_echo_frame_name.empty()) {
          RCLCPP_ERROR(get_logger(),
            "Target arm '%s' needs controller_frame_name and "
            "controller_echo_frame_name (Quest), or 'axes' for a PS4/keyboard "
            "stick arm — skipping", group.c_str());
          continue;
        }

        joint_pub[am.arm_joint_trajectory_topic] = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
          am.arm_joint_trajectory_topic, 10);
        quest_arm_mappings_[group] = am;
        // One tracking-state entry per distinct controller side.
        auto & st = arm_track_[am.controller_frame_name];
        st.controller_frame_name = am.controller_frame_name;
        st.controller_echo_frame_name = am.controller_echo_frame_name;
      } else {
        mark_visited("controller_cartesian." + group);
        RCLCPP_WARN(get_logger(), "Cartesian group '%s' defines no end effector — skipping",
            group.c_str());
      }
    }
    RCLCPP_INFO(get_logger(),
      "Loaded %zu controller + %zu stick cartesian arm(s) from rosparam",
      quest_arm_mappings_.size(), joy_cartesian_.size());
    // Count only arms that actually loaded, so the "Config:" summary reports a
    // block whose every group was rejected as not configured.
    has_cartesian_groups_ = !quest_arm_mappings_.empty() || !joy_cartesian_.empty();

    // Create one enable-publisher per arm (planning group)
    std::vector<std::string> arm_groups;
    for (const auto & [arm_name, am] : quest_arm_mappings_) {
      arm_groups.push_back(am.group);
    }
    for (const auto & jm : joy_cartesian_) {
      arm_groups.push_back(jm.group);
    }
    for (const auto & group : arm_groups) {
      if (arm_track_pubs_.find(group) == arm_track_pubs_.end()) {
        // transient_local so a late-starting subscriber (e.g. the Servo bridge)
        // still receives the current enable state.
        arm_track_pubs_[group] = this->create_publisher<std_msgs::msg::Bool>(
          group + "/moveit_track_enabled",
          rclcpp::QoS(1).reliable().transient_local());
        RCLCPP_INFO(get_logger(),
          "Created arm track publisher for '%s'", group.c_str());
      }
    }
  }

  // Blends step from the measured joints and clamp to the URDF limits, so they need both too
  // (the floating rigs have blends and no joint mappings).
  requires_joint_states_ = !joint_mappings_.empty() || has_cartesian_groups_ ||
    !quest_tracked_groups_.empty() || !pose_blends_.empty();

  report_config_summary();

  if (requires_joint_states_ && joint_states_topic_.empty()) {
    RCLCPP_ERROR(
      get_logger(),
      "joint_states_topic is required for joint or quest teleop, disabling those controls.");
    joint_mappings_.clear();
    quest_arm_mappings_.clear();
    cartesian_groups_.clear();
    joy_cartesian_.clear();
    has_cartesian_groups_ = false;
    requires_joint_states_ = false;
  }

  if (!joint_states_topic_.empty()) {
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic_, 10,
      std::bind(&SOBITSTeleop::joint_state_callback, this, std::placeholders::_1));
  }

  warn_unknown_parameters();
}

// Warn about config keys nothing read. A key is accepted if the code entered
// its subtree (visited_prefixes_) — those are groups left deliberately empty.
void SOBITSTeleop::warn_unknown_parameters()
{
  static const char * kPrefixes[] = {
    "controller_joints.", "controller_poses.", "controller_velocity.",
    "controller_tracking.", "controller_cartesian.", "robot_topic_name.", "base_max_speed."
  };

  const auto & overrides = this->get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : overrides) {
    (void)value;
    bool matches_prefix = false;
    for (const char * prefix : kPrefixes) {
      if (name.rfind(prefix, 0) == 0) {matches_prefix = true; break;}
    }
    if (!matches_prefix) {continue;}
    if (read_keys_.count(name)) {continue;}

    // A controller left out of controllers_name is off on purpose; its keys
    // are unread by design, not typos.
    const std::string block = name.substr(0, name.find('.'));
    if (block.rfind("controller_", 0) == 0 && !controller_enabled(block)) {continue;}

    bool under_visited = false;
    for (const auto & prefix : visited_prefixes_) {
      if (name.rfind(prefix + ".", 0) == 0) {under_visited = true; break;}
    }
    if (under_visited) {continue;}

    RCLCPP_WARN(get_logger(),
      "Unknown parameter '%s' - check for a typo; it has no effect", name.c_str());
  }
}

void SOBITSTeleop::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // position can be shorter than name (velocity/effort-only publishers).
  const size_t n = std::min(msg->name.size(), msg->position.size());
  for (size_t i = 0; i < n; i++) {
    joint_pos_[msg->name[i]] = msg->position[i];
  }
  if (n > 0) {joint_state_initialized_ = true;}
}

void SOBITSTeleop::joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  // previous_buttons_ is updated at the end of teleop() only, so a press edge
  // survives until the next tick even if several joy messages arrive between ticks.
  latest_axes_ = msg->axes;
  latest_buttons_ = msg->buttons;
  // A button still held after a gap is not a new press.
  if (joy_lost_) {previous_buttons_ = msg->buttons;}
  joy_lost_ = false;
  last_joy_time_ = std::chrono::steady_clock::now();
  joy_received_ = true;
}


void SOBITSTeleop::robot_tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg)
{
  // Re-stamp every transform with arrival wall time: sources use skewed clocks (sim time,
  // Quest up to ~4 min ahead), so "newest" must mean "most recently received".
  const rclcpp::Time now_wall = wall_clock_->now();

  // Offset each transform by i ns so repeated frames in one message don't collide.
  uint32_t i = 0;
  for (const auto & t : msg->transforms) {
    geometry_msgs::msg::TransformStamped ts = t;
    ts.header.stamp = now_wall + rclcpp::Duration(0, i++);
    try {
      tf_buffer_->setTransform(ts, "tf", false);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *wall_clock_, 2000,
        "tf_buffer setTransform failed for %s: %s", ts.child_frame_id.c_str(), ex.what());
    }
  }
}

void SOBITSTeleop::robot_tf_static_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg)
{
  // Static TFs (fixed joints) are published once on /tf_static with sim-time stamps.
  // Insert them as static transforms (is_static=true) so they persist in the buffer.
  const rclcpp::Time now_wall = wall_clock_->now();
  constexpr int64_t kSimTimeThresholdSec = 1'000'000'000LL;

  for (const auto & t : msg->transforms) {
    geometry_msgs::msg::TransformStamped ts = t;
    if (ts.header.stamp.sec < kSimTimeThresholdSec) {
      ts.header.stamp = now_wall;
    }
    try {
      tf_buffer_->setTransform(ts, "tf_static", true);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *wall_clock_, 2000,
        "tf_buffer setTransform (static) failed for %s: %s", ts.child_frame_id.c_str(), ex.what());
    }
  }
}


bool SOBITSTeleop::send_pose(
  const PoseMap & pose_map, const std::vector<std::string> & exclude,
  const PoseJointGroup * only)
{
  // Servo streams to the engaged arm's controller and would overwrite the pose.
  bool blocked = pose_map.joint_groups.empty() && stick_arm_engaged();
  for (const auto & pg : pose_map.joint_groups) {
    const bool sent = (!only || &pg == only) && std::find(exclude.begin(), exclude.end(),
        topic_group_name(pg.joint_trajectory_topic)) == exclude.end();
    blocked = blocked || (sent && stick_arm_drives(pg.joint_trajectory_topic));
  }
  if (blocked) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "Pose '%s' skipped: release the arm first", pose_map.pose_name.c_str());
    return false;
  }

  // YAML-defined pose: publish straight to the controllers, no action server.
  if (!pose_map.joint_groups.empty()) {
    for (const auto & pg : pose_map.joint_groups) {
      if (only && &pg != only) {continue;}
      if (!exclude.empty() &&
        std::find(exclude.begin(), exclude.end(),
        topic_group_name(pg.joint_trajectory_topic)) != exclude.end())
      {
        continue;
      }
      auto it = joint_pub.find(pg.joint_trajectory_topic);
      if (it == joint_pub.end()) {continue;}

      trajectory_msgs::msg::JointTrajectory traj;
      traj.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
      traj.joint_names = pg.joint_names;

      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions = pg.positions;
      pt.velocities.assign(pg.positions.size(), 0.0);
      pt.time_from_start = rclcpp::Duration::from_seconds(pose_map.time_from_start);
      traj.points.push_back(pt);

      it->second->publish(traj);
      // Only these joints move: a gripper pose must not make the arm jog from where it sags.
      for (const auto & kv : joint_mappings_) {
        if (kv.second.joint_trajectory_topic == pg.joint_trajectory_topic) {
          jog_.erase(kv.second.joint_name);
        }
      }
    }
    RCLCPP_INFO(get_logger(), "Sending pose '%s' over %zu joint group(s), %.1f s",
      pose_map.pose_name.c_str(), only ? 1u : pose_map.joint_groups.size(),
      pose_map.time_from_start);
    return true;
  }

  jog_.clear();  // the pose moves the joints
  if (!move_to_pose_client_->action_server_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "move_to_pose action server not ready — skipping pose '%s'", pose_map.pose_name.c_str());
    return false;
  }

  auto goal_msg = sobits_interfaces::action::MoveToPose::Goal();
  goal_msg.pose_name = pose_map.pose_name;
  // Both SOBITS pose servers use time_allowance as the trajectory duration
  // (and as their completion timeout), so the configured time_from_start is
  // the pose's motion time for the action backend too.
  goal_msg.time_allowance = rclcpp::Duration::from_seconds(pose_map.time_from_start);

  auto send_goal_options =
    rclcpp_action::Client<sobits_interfaces::action::MoveToPose>::SendGoalOptions();
  send_goal_options.result_callback = [this,
      pose_name = pose_map.pose_name](const auto & result) {
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          RCLCPP_INFO(get_logger(), "Pose '%s' succeeded", pose_name.c_str());
          break;
        case rclcpp_action::ResultCode::ABORTED:
          RCLCPP_ERROR(get_logger(), "Pose '%s' aborted", pose_name.c_str());
          break;
        case rclcpp_action::ResultCode::CANCELED:
          RCLCPP_WARN(get_logger(), "Pose '%s' canceled", pose_name.c_str());
          break;
        default:
          RCLCPP_ERROR(get_logger(), "Unknown result code for pose '%s'", pose_name.c_str());
          break;
      }
    };
  move_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
  RCLCPP_INFO(get_logger(), "Sending pose: %s", pose_map.pose_name.c_str());
  return true;
}

// out      = T(base_footprint <- quest_frame)  — used for arm target computation
// out_base = T(base_footprint <- quest_frame)  — used for RViz re-broadcast under base_footprint
bool SOBITSTeleop::lookup_quest_frame(
  const std::string & quest_frame,
  tf2::Transform & out,
  tf2::Transform * out_base)
{
  try {
    auto ts = tf_buffer_->lookupTransform(base_frame_, quest_frame, tf2::TimePointZero,
      tf2::Duration(0));
    // Reject stamps far from the wall clock: TimePointZero serves cached transforms
    // forever, so a disconnected headset's last pose would look like live input.
    const double age = std::abs(
      (wall_clock_->now() - rclcpp::Time(ts.header.stamp, RCL_SYSTEM_TIME)).seconds());
    if (age > kQuestTfMaxAgeSec) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *wall_clock_, 2000,
        "%s TF stamp is %.2f s from now (max %.2f) — treating as absent "
        "(stale cache or clock-skewed source)",
        quest_frame.c_str(), age, kQuestTfMaxAgeSec);
      return false;
    }
    tf2::Transform T_base_quest;
    tf2::fromMsg(ts.transform, T_base_quest);
    out = T_base_quest;
    if (out_base) {*out_base = T_base_quest;}
    return true;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
      "%s TF lookup failed: %s", quest_frame.c_str(), ex.what());
    return false;
  }
}

void SOBITSTeleop::process_joints()
{
  std::map<std::string, trajectory_msgs::msg::JointTrajectory> trajs;
  const auto add = [&trajs, this](const JointMap & m, double position) {
      auto & traj = trajs[m.joint_trajectory_topic];
      if (traj.points.empty()) {
        traj.points.emplace_back();
        traj.points[0].time_from_start = rclcpp::Duration::from_seconds(kJogTimeFromStart);
      }
      traj.joint_names.push_back(m.joint_name);
      traj.points[0].positions.push_back(position);
    };
  std::vector<const JointMap *> idle;

  // While a stick arm is engaged, the sticks belong to it.
  const bool locked = stick_arm_engaged();

  for (auto &[name, m] : joint_mappings_) {
    // Either enable source arms the joint; with neither set it is always live.
    const bool gated = m.button >= 0 || m.enable_axis >= 0;
    const bool enabled = !gated || button_down(m.button) || axis_held(m.enable_axis);

    const float axis_val = enabled ? static_cast<float>(axis_value(m.axis)) : 0.0f;
    // Shared stick: ignore a push that leans toward the guarded axis.
    const bool guarded = m.dominant_over >= 0 &&
      std::abs(axis_val) <= std::abs(axis_value(m.dominant_over));
    const bool driving = enabled && std::abs(axis_val) >= 1e-3 && !guarded && !locked;

    const auto measured_it = joint_pos_.find(m.joint_name);
    if (measured_it == joint_pos_.end()) {continue;}
    const double measured = measured_it->second;
    JogState & jog = jog_[m.joint_name];

    if (!driving) {
      // Send nothing: the controller holds the last command. Sending the measured position
      // would lower a sagging joint at every release.
      jog.idle_s += tick_period();
      if (!jog.settled && jog.idle_s >= kJogSettleTime) {
        jog.settled = true;
        jog.rest = measured;
      }
      // Something else moved the joint: the next jog starts where it is now.
      if (jog.settled && std::abs(measured - jog.rest) > kJogMovedTolerance * m.max_lead) {
        jog.command = NAN;
      }
      idle.push_back(&m);
      continue;
    }
    jog.idle_s = 0.0;
    jog.settled = false;

    const bool fast = button_down(m.fast_button) || axis_held(m.fast_axis);
    const double step =
      axis_val * m.axis_sign * (fast ? m.fast_speed : m.speed) * tick_period();
    double target = std::clamp((std::isfinite(jog.command) ? jog.command : measured) + step,
        measured - m.max_lead, measured + m.max_lead);
    if (!clamp_to_limits_checked(m.joint_name, target)) {continue;}
    jog.command = target;

    add(m, target);
  }

  // Name every joint of a moving group: controllers may hold an unnamed joint at its measured
  // position, which lowers it with each message.
  for (const JointMap * m : idle) {
    if (!trajs.count(m->joint_trajectory_topic)) {continue;}
    JogState & jog = jog_[m->joint_name];
    if (!std::isfinite(jog.command)) {
      double hold = joint_pos_[m->joint_name];
      if (!clamp_to_limits_checked(m->joint_name, hold)) {continue;}
      jog = JogState{};
      jog.command = hold;
    }
    add(*m, jog.command);
  }

  for (auto & tj : trajs) {
    const auto & joint_trajectory_topic = tj.first;
    auto & traj = tj.second;
    auto it = joint_pub.find(joint_trajectory_topic);
    if (it != joint_pub.end() && traj.joint_names.size() > 0) {it->second->publish(traj);}
  }
}

void SOBITSTeleop::process_poses()
{
  // Skip pose buttons while any arm is latched — a pose trajectory would fight tracking.
  bool any_arm_latched = false;
  for (const auto & kv : arm_track_) {
    any_arm_latched = any_arm_latched || kv.second.latched;
  }

  for (const auto & pose_map : pose_mappings_) {
    // A trigger of -1 means no modifier is required; otherwise it must be held.
    if (pose_map.trigger >= 0 && !button_down(pose_map.trigger)) {continue;}

    if (any_arm_latched) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "pose buttons disabled while an arm is latched");
      continue;
    }

    if (button_pressed(pose_map.button)) {
      send_pose(pose_map);
      continue;
    }

    // A group may carry its own button that sends only its part of the pose.
    for (const auto & pg : pose_map.joint_groups) {
      if (button_pressed(pg.button)) {send_pose(pose_map, {}, &pg);}
    }
  }
}

// Steps a blend's joints toward whichever pose the input selects, at a speed
// set by how far it is pushed. Releasing leaves them where they are.
void SOBITSTeleop::process_pose_blends()
{
  if (stick_arm_engaged()) {return;}  // the sticks belong to the arm

  for (const auto & bl : pose_blends_) {
    const bool gated = bl.enable_axis >= 0 || bl.enable_button >= 0;
    if (gated && !axis_held(bl.enable_axis) && !button_down(bl.enable_button)) {continue;}

    double deflection = axis_value(bl.axis) * bl.axis_sign;
    if (button_down(bl.to_button)) {deflection = 1.0;}
    if (button_down(bl.from_button)) {deflection = -1.0;}
    if (std::abs(deflection) < 0.1) {continue;}
    // Shared stick: yield to the guarded axis, mirroring controller_joints.
    const bool by_button = button_down(bl.to_button) || button_down(bl.from_button);
    if (!by_button && bl.dominant_over >= 0 &&
      std::abs(axis_value(bl.axis)) <= std::abs(axis_value(bl.dominant_over)))
    {
      continue;
    }

    const bool toward_to = deflection > 0.0;
    const double step = bl.speed * std::abs(deflection) * tick_period();

    for (const auto & bg : bl.groups) {
      trajectory_msgs::msg::JointTrajectory traj;
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      for (size_t i = 0; i < bg.joint_names.size(); ++i) {
        const std::string & jn = bg.joint_names[i];
        const double goal = toward_to ? bg.to_positions[i] : bg.from_positions[i];
        const double cur = joint_pos_.count(jn) ? joint_pos_.at(jn) : goal;
        double next = cur + ((goal > cur) ? step : -step);
        if ((goal > cur && next > goal) || (goal < cur && next < goal)) {next = goal;}
        if (!clamp_to_limits_checked(jn, next)) {continue;}
        joint_pos_[jn] = next;
        jog_.erase(jn);
        traj.joint_names.push_back(jn);
        pt.positions.push_back(next);
      }
      if (traj.joint_names.empty()) {continue;}

      pt.time_from_start = rclcpp::Duration::from_seconds(dt());
      traj.points.push_back(pt);
      auto it = joint_pub.find(bg.joint_trajectory_topic);
      if (it != joint_pub.end() && it->second) {it->second->publish(traj);}
    }
  }
}

// Each press sends the next pose in the list, wrapping at the end.
void SOBITSTeleop::process_pose_cycles()
{
  for (auto & pc : pose_cycles_) {
    if (!button_pressed(pc.button)) {continue;}
    // Debounce: the pose motion takes far longer than a button repeat.
    if (pc.last_press.nanoseconds() > 0 &&
      (this->now() - pc.last_press).seconds() < 0.4)
    {
      continue;
    }
    pc.last_press = this->now();

    const std::string & pose_name = pc.poses[pc.index];
    for (const auto & pm : pose_mappings_) {
      if (pm.pose_name != pose_name) {continue;}
      if (send_pose(pm, pc.exclude_groups)) {pc.index = (pc.index + 1) % pc.poses.size();}
      break;
    }
  }
}

void SOBITSTeleop::process_cmd_vel()
{
  // Skip entirely if cmd_vel isn't configured — avoids flooding zero twists.
  if (cmd_vel_pub_ && (cvm_.button >= 0 || cvm_.axis >= 0)) {
    geometry_msgs::msg::Twist twist;
    geometry_msgs::msg::Twist stop;

    bool cmd_vel_enabled = false;
    bool fast_mode = false;

    if (cvm_.button >= 0 &&
      cvm_.button < static_cast<int>(latest_buttons_.size()))
    {
      cmd_vel_enabled = button_down(cvm_.button);
      if (cvm_.fast_button >= 0 &&
        cvm_.fast_button < static_cast<int>(latest_buttons_.size()))
      {
        fast_mode = fast_mode || button_down(cvm_.fast_button);
      }
    }
    if (cvm_.axis >= 0 &&
      cvm_.axis < static_cast<int>(latest_axes_.size()))
    {
      // OR with the button branch — either enable source is allowed.
      cmd_vel_enabled = cmd_vel_enabled || axis_held(cvm_.axis);
      if (cvm_.fast_axis >= 0 &&
        cvm_.fast_axis < static_cast<int>(latest_axes_.size()))
      {
        fast_mode = fast_mode || axis_held(cvm_.fast_axis);
      }
    }

    if (cmd_vel_enabled) {
      const double linear_scale =
        cvm_.linear_max * (fast_mode ? cvm_.fast_linear_scale : cvm_.linear_scale);
      const double angular_scale =
        cvm_.angular_max * (fast_mode ? cvm_.fast_angular_scale : cvm_.angular_scale);

      if (cvm_.linear_x_axis >= 0 &&
        cvm_.linear_x_axis < static_cast<int>(latest_axes_.size()))
      {
        twist.linear.x = axis_value(cvm_.linear_x_axis) * linear_scale;
      }
      if (cvm_.linear_y_axis >= 0 &&
        cvm_.linear_y_axis < static_cast<int>(latest_axes_.size()))
      {
        twist.linear.y = axis_value(cvm_.linear_y_axis) * linear_scale * cvm_.axis_sign;
      }
      if (cvm_.angular_axis >= 0 &&
        cvm_.angular_axis < static_cast<int>(latest_axes_.size()))
      {
        twist.angular.z = axis_value(cvm_.angular_axis) * angular_scale * cvm_.axis_sign;
      }

      cmd_vel_pub_->publish(twist);
    } else if (cmd_vel_was_enabled_) {
      // Publish stop once on the enabled->disabled edge, not every tick.
      cmd_vel_pub_->publish(stop);
    }
    cmd_vel_was_enabled_ = cmd_vel_enabled;
  }
}

// Latch/track one control_tracking group. Trigger comes from /joy so releasing
// always unlatches, even while the group's own TF is stale.
void SOBITSTeleop::process_tracked_group(QuestTrackedGroup & g)
{
  g.control_enabled = axis_held(g.enable_axis);

  tf2::Transform current_tf;
  const bool tf_ok = lookup_quest_frame(g.target_frame_name, current_tf);

  if (tf_ok) {
    // Re-anchor across a TF gap, else the whole gap delta lands as one jump.
    if (g.tracking && !g.tf_ok_prev) {
      for (size_t i = 0; i < g.joints.size(); ++i) {
        g.latched_positions[i] = joint_pos_[g.joints[i].name];
      }
      g.last_tf = current_tf;
    }

    if (g.control_enabled && !g.tracking) {
      for (size_t i = 0; i < g.joints.size(); ++i) {
        g.latched_positions[i] = joint_pos_[g.joints[i].name];
      }
      g.last_tf = current_tf;
      g.tracking = true;
      RCLCPP_INFO(this->get_logger(), "%s tracking started", g.group.c_str());
    }

    if (g.tracking) {
      // Rotation: delta in the latched frame. Translation: pivot point motion in
      // base_footprint, so a pure nod about the pivot yields no translation.
      tf2::Transform T_delta = g.last_tf.inverse() * current_tf;
      double rpy[3];
      tf2::Matrix3x3(T_delta.getRotation()).getRPY(rpy[0], rpy[1], rpy[2]);
      const tf2::Vector3 o = current_tf * g.pivot_offset - g.last_tf * g.pivot_offset;
      const double pos[3] = {o.x(), o.y(), o.z()};

      trajectory_msgs::msg::JointTrajectory traj;
      trajectory_msgs::msg::JointTrajectoryPoint p;
      bool all_ok = true;
      for (size_t i = 0; i < g.joints.size(); ++i) {
        const auto & j = g.joints[i];
        const double component = j.prismatic ? pos[j.component] : rpy[j.component];
        double target = g.latched_positions[i] + g.motion_scale * component * j.sign;
        if (!clamp_to_limits_checked(j.name, target)) {all_ok = false; break;}
        traj.joint_names.push_back(j.name);
        p.positions.push_back(target);
      }

      if (all_ok) {
        p.time_from_start = rclcpp::Duration::from_seconds(dt());
        traj.points.push_back(p);

        auto it = joint_pub.find(g.joint_trajectory_topic);
        if (it != joint_pub.end() && it->second) {
          it->second->publish(traj);
        } else {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Publisher for %s not found", g.joint_trajectory_topic.c_str());
        }
      }
    }
  }
  g.tf_ok_prev = tf_ok;

  // Outside the TF gate: a stale frame must not strand the latch.
  if (!g.control_enabled && g.tracking) {
    g.tracking = false;
    RCLCPP_INFO(this->get_logger(), "%s tracking stopped", g.group.c_str());
  }
}

bool SOBITSTeleop::joy_cartesian_enable_held(const JoyCartesianMap & m) const
{
  return button_down(m.enable_button) || axis_held(m.enable_axis);
}

bool SOBITSTeleop::stick_arm_engaged() const
{
  return std::any_of(joy_cartesian_.begin(), joy_cartesian_.end(),
           [](const JoyCartesianMap & m) {return m.latched;});
}

bool SOBITSTeleop::stick_arm_drives(const std::string & topic)
{
  const auto name = get_node_topics_interface()->resolve_topic_name(topic);
  return std::any_of(joy_cartesian_.begin(), joy_cartesian_.end(),
           [&name](const JoyCartesianMap & m) {return m.latched && m.trajectory_topic == name;});
}

// Stick-driven cartesian arms. Mirrors process_arm's contract with the backend:
// broadcast the target TF first, then raise moveit_track_enabled, so Servo
// (via servo_target_bridge) never sees a stale target.
void SOBITSTeleop::process_joy_cartesian()
{
  if (joy_cartesian_.empty()) {return;}

  bool any_enabled = false;
  for (const auto & m : joy_cartesian_) {
    any_enabled = any_enabled || joy_cartesian_enable_held(m);
  }
  if (joy_cartesian_select_button_ >= 0 && joy_cartesian_.size() > 1 &&
    !any_enabled && button_pressed(joy_cartesian_select_button_))
  {
    joy_cartesian_selected_ = (joy_cartesian_selected_ + 1) % joy_cartesian_.size();
    RCLCPP_INFO(get_logger(), "Cartesian arm selected: %s",
      joy_cartesian_[joy_cartesian_selected_].group.c_str());
  }

  const double dt = tick_period();
  for (size_t i = 0; i < joy_cartesian_.size(); ++i) {
    auto & m = joy_cartesian_[i];
    const bool selected = joy_cartesian_select_button_ < 0 || i == joy_cartesian_selected_;
    const bool enabled = selected && joy_cartesian_enable_held(m);

    if (!enabled) {
      // Mode switches only with the deadman released, so a press never jerks the arm.
      if (selected && button_pressed(m.mode_button)) {
        m.rotation_mode = !m.rotation_mode;
        RCLCPP_INFO(get_logger(), "%s: %s mode", m.group.c_str(),
          m.rotation_mode ? "rotation" : "translation");
      }
      if (m.latched) {
        m.latched = false;
        publish_arm_tracking(m.group, false);
        RCLCPP_INFO(get_logger(), "%s cartesian released", m.group.c_str());
      }
      continue;
    }

    tf2::Transform T_ee;
    try {
      tf2::fromMsg(tf_buffer_->lookupTransform(base_frame_, m.end_effector_frame_name,
        tf2::TimePointZero, tf2::Duration(0)).transform, T_ee);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "%s EE TF lookup failed: %s", m.group.c_str(), ex.what());
      if (m.latched) {
        m.latched = false;
        publish_arm_tracking(m.group, false);
      }
      continue;
    }

    bool just_latched = false;
    if (!m.latched) {
      // Start on the EE so enabling never moves the arm.
      m.target = T_ee;
      m.latched = true;
      just_latched = true;
    } else {
      tf2::Vector3 v(0.0, 0.0, 0.0);
      for (int k = 0; k < 3; ++k) {
        const double raw = axis_value(static_cast<int>(m.axes[k])) * m.axis_signs[k];
        if (std::isfinite(raw) && std::abs(raw) >= m.deadzone) {
          v[k] = std::clamp(raw, -1.0, 1.0);
        }
      }
      // Lead bounds apply only while driven, so an idle target holds still.
      if (v.length2() > 0.0) {
        if (!m.rotation_mode) {
          tf2::Vector3 pos = m.target.getOrigin() + v * (m.linear_speed * dt);
          const tf2::Vector3 lead = pos - T_ee.getOrigin();
          if (lead.length() > kJoyCartesianMaxLeadLin) {
            pos = T_ee.getOrigin() + lead * (kJoyCartesianMaxLeadLin / lead.length());
          }
          m.target.setOrigin(pos);
        } else {
          // Angular velocity about base-frame axes.
          const double angle = v.length() * m.angular_speed * dt;
          tf2::Quaternion q_step(v.normalized(), angle);
          tf2::Quaternion q = (q_step * m.target.getRotation()).normalized();
          const double lead =
            (q * T_ee.getRotation().inverse()).normalized().getAngleShortestPath();
          if (lead > kJoyCartesianMaxLeadAng) {
            q = T_ee.getRotation().slerp(q, kJoyCartesianMaxLeadAng / lead).normalized();
          }
          m.target.setRotation(q);
        }
      }
    }

    geometry_msgs::msg::TransformStamped target_msg;
    target_msg.header.stamp = this->now();
    target_msg.header.frame_id = base_frame_;
    target_msg.child_frame_id = m.target_frame_name;
    target_msg.transform = tf2::toMsg(m.target);
    tf_broadcaster_->sendTransform(target_msg);

    if (just_latched) {
      publish_arm_tracking(m.group, true);
      RCLCPP_INFO(get_logger(), "%s cartesian engaged (%s mode)", m.group.c_str(),
        m.rotation_mode ? "rotation" : "translation");
    }
  }
}

void SOBITSTeleop::teleop()
{
  if (!joy_received_) {return;}
  if (!joy_lost_ && std::chrono::steady_clock::now() - last_joy_time_ > kJoyTimeout) {
    joy_lost_ = true;
    std::fill(latest_axes_.begin(), latest_axes_.end(), 0.0f);
    std::fill(latest_buttons_.begin(), latest_buttons_.end(), 0);
    RCLCPP_WARN(get_logger(), "No joy messages: stopping, everything counts as released");
  }
  if (requires_joint_states_ && !joint_state_initialized_) {return;}

  process_joy_cartesian();  // first: an engaged arm locks the rest
  process_joints();
  process_poses();
  process_pose_blends();
  process_pose_cycles();
  process_cmd_vel();

  // Quest controllers: Unity publishes Quest frames directly under base_footprint.
  bool base_odom_ok = true;  // always ready; kept as guard variable for structure

  // Skipped for stick-only cartesian configs, which have no HMD/controller TF.
  if (this->has_parameter("controller_cartesian.groups_name") &&
    (!quest_arm_mappings_.empty() || !quest_tracked_groups_.empty()))
  {
    // Head / HMD — also used as body reference for arm target scaling
    bool head_tf_ok = false;
    tf2::Transform current_tf;  // controller pose this tick, base_footprint
    if (base_odom_ok) {
      tf2::Transform T_base_hmd;
      head_tf_ok = lookup_quest_frame("hmd_odom", current_tf, &T_base_hmd);
      if (head_tf_ok) {
        current_tf_hmd_ = current_tf;
        current_tf_hmd_odom_ = T_base_hmd;
        // Re-broadcast under base_footprint (RViz visualization).
        geometry_msgs::msg::TransformStamped hmd_msg;
        hmd_msg.header.stamp = this->now();
        hmd_msg.header.frame_id = base_frame_;
        hmd_msg.child_frame_id = "hmd_link";
        hmd_msg.transform = tf2::toMsg(T_base_hmd);
        tf_broadcaster_->sendTransform(hmd_msg);
      }
    }

    for (auto & [name, g] : quest_tracked_groups_) {
      process_tracked_group(g);
    }

    // Arm. Helper: false if any transform component is NaN/Inf (Quest broadcasts NaN when untracked).
    auto transform_valid = [](const geometry_msgs::msg::Transform & t) {
        const auto & q = t.rotation;
        const auto & v = t.translation;
        return std::isfinite(q.x) && std::isfinite(q.y) &&
               std::isfinite(q.z) && std::isfinite(q.w) &&
               std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) &&
               (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.01;
      };

    // One TF lookup per distinct controller frame, shared by the arms using it.
    auto find_arm = [&](const std::string & frame) -> QuestArmMap * {
        for (auto & [name, m] : quest_arm_mappings_) {
          if (m.controller_frame_name == frame) {return &m;}
        }
        return nullptr;
      };

    for (auto & [side, st] : arm_track_) {
      st.tf_ok = false;
      if (!base_odom_ok) {continue;}
      tf2::Transform T_ctrl, T_base_ctrl;
      if (!lookup_quest_frame(st.controller_frame_name, T_ctrl, &T_base_ctrl)) {continue;}
      geometry_msgs::msg::Transform t_msg = tf2::toMsg(T_ctrl);
      if (!transform_valid(t_msg)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
          "%s has invalid (NaN/zero) transform — waiting for controller tracking",
          st.controller_frame_name.c_str());
        continue;
      }
      st.current_tf = T_ctrl;
      st.current_tf_odom = T_base_ctrl;
      st.tf_ok = true;
      // Re-broadcast under base_footprint (RViz visualization).
      geometry_msgs::msg::TransformStamped c_msg;
      c_msg.header.stamp = this->now();
      c_msg.header.frame_id = base_frame_;
      c_msg.child_frame_id = st.controller_echo_frame_name;
      c_msg.transform = tf2::toMsg(T_base_ctrl);
      tf_broadcaster_->sendTransform(c_msg);
    }

    // Stale/lost input unlatches its arm — a frozen latch would teleport on the next
    // valid frame; re-gripping re-latches with a fresh zero-error capture.
    bool any_latched = false;
    for (auto & [side, st] : arm_track_) {
      if (st.latched && !st.tf_ok) {
        st.latched = false;
        st.have_pub_prev = false;
        if (auto * m = find_arm(side)) {publish_arm_tracking(m->group, false);}
        RCLCPP_WARN(this->get_logger(), "%s controller TF stale/lost — %s arm unlatched",
          side.c_str(), side.c_str());
      }
      any_latched = any_latched || st.latched;
    }
    if (arm_tracking_ && !any_latched) {
      arm_tracking_ = false;
      RCLCPP_INFO(this->get_logger(), "Arm tracking stopped (controller input lost)");
    }

    // Stop tracking immediately when every arm's grip button is released.
    if (!any_arm_enable_held() && arm_tracking_) {
      arm_tracking_ = false;
      for (auto & [side, st] : arm_track_) {
        st.latched = false;
        st.have_pub_prev = false;
      }
      RCLCPP_INFO(this->get_logger(), "Arm tracking stopped");
      for (auto & [name, m] : quest_arm_mappings_) {
        publish_arm_tracking(m.group, false);
      }
    }
    // Per-arm latching is handled inside process_arm, after the fresh
    // end-effector TF has been read and the proximity check can be done.

    for (auto &[name, m] : quest_arm_mappings_) {
      auto st_it = arm_track_.find(m.controller_frame_name);
      if (st_it == arm_track_.end()) {continue;}
      auto & st = st_it->second;
      if (st.tf_ok && head_tf_ok) {
        process_arm(m, st, head_tf_ok, axis_held(m.enable_axis));
      }
    }// Arm

  }// Quest controllers

  // Consume edges once per tick (teleop() runs faster than joy publishes).
  previous_buttons_ = latest_buttons_;
}


}  // namespace sobits_teleop

RCLCPP_COMPONENTS_REGISTER_NODE(sobits_teleop::SOBITSTeleop)
