#include "MAIN.h"

int main(int argc, char **argv) {
  printf("Init main ...\n");
  sleep(1);

  printf("System Initialization...\n");
  sleep(1);

  printf("Create Thread ...\n");
  for (int i = 3; i > 0; --i) {
    printf(" %d...\n", i);
    sleep(1);
  }

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MainActiveNode>()); // spin node
  rclcpp::shutdown();                               // ROS2 shutdown
  std::cout << "rclcpp::shutdown done" << std::endl;

  return 0;
}

MainActiveNode::MainActiveNode() : Node("Main_Active") {
  // Load configurations from YAML
  ThreadConfig thread_config = loadThreadConfig();
  CANConfig can_config = loadCANConfig();
  drive_params_ = loadDriveConfig();

  Publish_timer = this->create_wall_timer(
      10ms, std::bind(&MainActiveNode::publishMessage,
                      this)); // publish Message 10ms interval
  joystick_subscriber_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "joy_vehicle", 10, // 토픽 이름만 "/joy_vehicle"로 변경
      std::bind(&MainActiveNode::joy_callback, this, std::placeholders::_1));
  cmdvel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10).reliable(),
      std::bind(&MainActiveNode::cmdvel_callback, this, std::placeholders::_1));

  command_mode = RPM_COMMAND;

  joint = static_cast<JOINT *>(std::malloc(JOINT_NUM * sizeof(JOINT)));

  // Initialize CAN interfaces from configuration
  for (const auto& interface : can_config.interfaces) {
    if (interface.id >= 0 && interface.id < NUM_OF_CANABLE) {
      cansock[interface.id] = CAN_INIT(interface.name.c_str());
      RCLCPP_INFO(this->get_logger(), "Initialized CAN interface %s with ID %d",
                  interface.name.c_str(), interface.id);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Invalid CAN interface ID: %d", interface.id);
    }
  }

  Kp_FL = 10.; // PD control gains
  Kd_FL = 1.1;

  // Initialize variables
  runtime = 0.0;
  for (int i = 0; i < JOINT_NUM; i++) {
    joint[i].RefPos = 0.0;
    joint[i].RefVel = 0.0;
    joint[i].RefTargetPos = 0.0;
    joint[i].IsMoving = false;
  }

  // load angle, torque, speed once
  for (int i = 0; i < NUM_OF_CANABLE; i++) {
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      flag[i][j] = 1;
      previous_degree[i][j] = 0;
      angle_switch[i][j] = 0;

      std::string temp_topic = "/can" + std::to_string(i + 4) + "/motor" +
                               std::to_string(j + 1) + "_temp";
      std::string tau_topic = "/can" + std::to_string(i + 4) + "/motor" +
                              std::to_string(j + 1) + "_tau";
      std::string speed_topic = "/can" + std::to_string(i + 4) + "/motor" +
                                std::to_string(j + 1) + "_speed";
      std::string torque_topic = "/can" + std::to_string(i + 4) + "/motor" +
                                 std::to_string(j + 1) + "_torque";
      std::string motor_degree_topic = "/can" + std::to_string(i + 4) +
                                       "/motor" + std::to_string(j + 1) +
                                       "_degree";

      temp_publishers[i][j] =
          this->create_publisher<std_msgs::msg::Int16>(temp_topic, QUEUE_SIZE);
      tau_publishers[i][j] =
          this->create_publisher<std_msgs::msg::Int16>(tau_topic, QUEUE_SIZE);
      speed_publishers[i][j] =
          this->create_publisher<std_msgs::msg::Int16>(speed_topic, QUEUE_SIZE);
      torque_publishers[i][j] = this->create_publisher<std_msgs::msg::Int16>(
          torque_topic, QUEUE_SIZE);
      motor_degree_publishers[i][j] =
          this->create_publisher<std_msgs::msg::Float32>(motor_degree_topic,
                                                         QUEUE_SIZE);
    }
  }

  for (int i = 0; i < JOINT_NUM; i++) {
    std::string degree_topic = "/JOINT_degree_" + std::to_string(i + 1);
    degree_publishers[i] = this->create_publisher<std_msgs::msg::Float32>(
        degree_topic, QUEUE_SIZE);
  }

  // Read encoder value
  std::cout << "========== Current Q ==========" << std::endl;
  for (int i = 0; i < NUM_OF_CANABLE; i++) {
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      Rmd.REQUEST_MOTOR_STATUS(cansock[i], j + 1, frame[i]);
      usleep(500); // 0.005 sec
      READ_TORQUE_SPEED_ANGLE(cansock[i], i, frame[i]);
    }
  }
  std::cout << "==============================" << std::endl;

  // Thread Init(Main) with configuration from YAML
  thread_flag = true;
  std::time_t t = std::time(0);
  std::tm *now = std::localtime(&t);
  std::string filename =
      "/home/kudos/ros2_ws/src/drokck/logs/log_" +
      std::to_string(now->tm_year + 1900) + std::to_string(now->tm_mon + 1) +
      std::to_string(now->tm_mday) + "__" + std::to_string(now->tm_hour) +
      std::to_string(now->tm_min) + std::to_string(now->tm_sec) + ".txt";
  std::cout << "filename : " << filename << std::endl;
  usleep(500);
  
  // start Main thread with configuration from YAML
  main_thread = Thread_init(
      [](void *arg) -> void * {
        return static_cast<MainActiveNode *>(arg)->pthread_main();
      },
      this, thread_config.core, thread_config.policy, thread_config.priority);
      
}

MainActiveNode::ThreadConfig MainActiveNode::loadThreadConfig() {
  ThreadConfig config;
  try {
    // Get package share directory
    const std::string package_name = "drokck";
    std::string package_share_directory = ament_index_cpp::get_package_share_directory(package_name);
    std::string config_path = package_share_directory + "/config/core_config.yaml";
    
    RCLCPP_INFO(this->get_logger(), "Loading config from: %s", config_path.c_str());
    
    // Load YAML file from the config directory
    YAML::Node yaml_config = YAML::LoadFile(config_path);

    // Read thread configuration
    if (yaml_config["thread_config"] && yaml_config["thread_config"]["main_thread"]) {
      auto thread_config = yaml_config["thread_config"]["main_thread"];
      config.core = thread_config["core"].as<int>();
      config.policy = thread_config["policy"].as<int>();
      config.priority = thread_config["priority"].as<int>();
      
      RCLCPP_INFO(this->get_logger(), 
                  "Loaded thread configuration - Core: %d, Policy: %d, Priority: %d",
                  config.core, config.policy, config.priority);
    } else {
      // Fallback to default values if configuration is missing
      RCLCPP_WARN(this->get_logger(), 
                  "Failed to load thread configuration, using defaults");
      config.core = 7;
      config.policy = SCHED_RR;
      config.priority = 98;
    }
  } catch (const YAML::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), 
                 "Error loading thread configuration: %s", e.what());
    // Use default values
    config.core = 7;
    config.policy = SCHED_RR;
    config.priority = 98;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), 
                 "Error getting package path: %s", e.what());
    // Use default values
    config.core = 7;
    config.policy = SCHED_RR;
    config.priority = 98;
  }
  return config;
}

MainActiveNode::CANConfig MainActiveNode::loadCANConfig() {
  CANConfig config;
  try {
    const std::string package_name = "drokck";
    std::string package_share_directory = ament_index_cpp::get_package_share_directory(package_name);
    std::string config_path = package_share_directory + "/config/core_config.yaml";
    
    YAML::Node yaml_config = YAML::LoadFile(config_path);

    if (yaml_config["can_config"] && yaml_config["can_config"]["interfaces"]) {
      auto interfaces = yaml_config["can_config"]["interfaces"];
      for (const auto& interface : interfaces) {
        CANConfig::Interface can_interface;
        can_interface.name = interface["name"].as<std::string>();
        can_interface.id = interface["id"].as<int>();
        config.interfaces.push_back(can_interface);
      }
      
      RCLCPP_INFO(this->get_logger(), "Loaded %zu CAN interface configurations", 
                  config.interfaces.size());
    } else {
      // Fallback to default values
      RCLCPP_WARN(this->get_logger(), 
                  "Failed to load CAN configuration, using defaults");
      config.interfaces = {
        {"can4", 0},
        {"can5", 1},
        {"can6", 2},
        {"can7", 3}
      };
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), 
                 "Error loading CAN configuration: %s", e.what());
    // Use default values
    config.interfaces = {
      {"can4", 0},
      {"can5", 1},
      {"can6", 2},
      {"can7", 3}
    };
  }
  return config;
}

DriveParams MainActiveNode::loadDriveConfig() {
  DriveParams p;  // 실패 시 헤더 기본값 사용
  bool k_calibrated = false;
  try {
    std::string dir = ament_index_cpp::get_package_share_directory("drokck");
    YAML::Node y = YAML::LoadFile(dir + "/config/core_config.yaml");
    if (y["drive_config"]) {
      auto d = y["drive_config"];
      if (d["track_gauge_m"])      p.track_gauge_m     = d["track_gauge_m"].as<double>();
      if (d["sprocket_radius_m"])  p.sprocket_radius_m = d["sprocket_radius_m"].as<double>();
      if (d["k_cmd_per_radps"])    p.k_cmd_per_radps   = d["k_cmd_per_radps"].as<double>();
      if (d["k_calibrated"])       k_calibrated        = d["k_calibrated"].as<bool>();
      if (d["invert_right"])       p.invert_right      = d["invert_right"].as<bool>();
      if (d["invert_angular"])     p.invert_angular    = d["invert_angular"].as<bool>();
      if (d["clamp_enabled"])      p.clamp_enabled     = d["clamp_enabled"].as<bool>();
      if (d["max_track_mps"])      p.max_track_mps     = d["max_track_mps"].as<double>();
      if (d["max_abs_cmd"])        p.max_abs_cmd       = d["max_abs_cmd"].as<int>();
      if (d["joy_deadzone"])       joy_deadzone_       = d["joy_deadzone"].as<double>();
      if (d["joy_active_window_s"]) joy_active_window_s_ = d["joy_active_window_s"].as<double>();
      if (d["cmdvel_watchdog_s"])  cmdvel_watchdog_s_  = d["cmdvel_watchdog_s"].as<double>();
    } else {
      RCLCPP_WARN(this->get_logger(), "drive_config missing - using built-in defaults");
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(this->get_logger(), "drive_config load error: %s - using defaults", e.what());
  }
  RCLCPP_INFO(this->get_logger(),
    "[drive_config] gauge=%.4f r=%.3f K=%.1f inv_r=%d inv_w=%d clamp=%d watchdog=%.2fs",
    p.track_gauge_m, p.sprocket_radius_m, p.k_cmd_per_radps,
    p.invert_right, p.invert_angular, p.clamp_enabled, cmdvel_watchdog_s_);
  if (!k_calibrated) {
    RCLCPP_WARN(this->get_logger(),
      "K_CMD_PER_RADPS is an UNCALIBRATED placeholder (%.1f). "
      "Run calibration (docs/Interface-Contract.md) before trusting m/s.",
      p.k_cmd_per_radps);
  }
  return p;
}

void MainActiveNode::cmdvel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  TrackCmd cmd = cmdvelToTrackCmd(msg->linear.x, msg->angular.z, drive_params_);
  auto_left_cmd_.store(cmd.left);
  auto_right_cmd_.store(cmd.right);
  last_cmdvel_ns_.store(steadyNowNs());
  // 1단계 관찰 모드: 수신값과 변환 결과를 전부 로그
  RCLCPP_INFO(this->get_logger(), "[cmd_vel] v=%.3f w=%.3f -> L=%d R=%d",
              msg->linear.x, msg->angular.z, cmd.left, cmd.right);
}

void MainActiveNode::joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
  if (!msg || msg->axes.empty() || msg->buttons.empty() ||
      msg->axes.size() < 8 || msg->buttons.size() < 11) {
    RCLCPP_WARN(this->get_logger(),
                "Received empty or insufficient joy message.");
    return;
  }
  // 조이스틱 활성 판정: deadzone 초과 축 or 플리퍼 버튼 (모드 중재용, joy 수식 불변)
  const bool joy_input_active =
      std::fabs(msg->axes[1]) > joy_deadzone_ ||
      std::fabs(msg->axes[3]) > joy_deadzone_ ||
      msg->buttons[0] || msg->buttons[1] || msg->buttons[2] || msg->buttons[3];
  if (joy_input_active) last_joy_active_ns_.store(steadyNowNs());
  // Log the axes and buttons size for debugging
  // RCLCPP_INFO(this->get_logger(), "Received Joy message with axes size: %zu,
  // buttons size: %zu", msg->axes.size(), msg->buttons.size());

  // === Wheel RPM Control ===
  // Joystick axes[1] (forward/backward) and axes[3] (left/right) are used for
  // linear and angular velocity
  double wheel_base = 0.5;   // Distance between the wheels
  double wheel_radius = 0.1; // Radius of the wheel

  double linear_velocity = msg->axes[1];  // Forward/backward movement
  double angular_velocity = msg->axes[3]; // Left/right rotation

  // Compute individual wheel speeds
  double left_speed =
      (linear_velocity - (wheel_base / 2.0) * angular_velocity) / wheel_radius *
      40000;
  double right_speed =
      (linear_velocity + (wheel_base / 2.0) * angular_velocity) / wheel_radius *
      40000;

  // Set wheel RPM commands
  left_rpm_command_ = static_cast<int32_t>(left_speed);
  right_rpm_command_ = -static_cast<int32_t>(right_speed);

// === Flipper Continuous Control ===
// button 3: front flipper up
// button 2: front flipper down
// button 1: rear flipper up
// button 0: rear flipper down

const float step = 3 * D2R;  // 3도씩 증가

// rear flippers
if (msg->buttons[3]) {  // rear up
  joint[0].RefTargetPos += step;
  joint[1].RefTargetPos -= step;
  joint[0].IsMoving = true;
  joint[1].IsMoving = true;
} else if (msg->buttons[2]) { // rear down
  joint[0].RefTargetPos -= step;
  joint[1].RefTargetPos += step;
  joint[0].IsMoving = true;
  joint[1].IsMoving = true;
} else {
  joint[0].IsMoving = false;
  joint[1].IsMoving = false;
}

// front flippers
if (msg->buttons[1]) {  // front up
  joint[2].RefTargetPos -= step;
  joint[3].RefTargetPos += step;
  joint[2].IsMoving = true;
  joint[3].IsMoving = true;
} else if (msg->buttons[0]) { // front down
  joint[2].RefTargetPos += step;
  joint[3].RefTargetPos -= step;
  joint[2].IsMoving = true;
  joint[3].IsMoving = true;
} else {
  joint[2].IsMoving = false;
  joint[3].IsMoving = false;
}

// Clamp and debug
for (int i = 0; i < 4; i++) {
  if (joint[i].RefTargetPos > 200.0 * D2R) joint[i].RefTargetPos = 200.0 * D2R;
  if (joint[i].RefTargetPos < -200.0 * D2R) joint[i].RefTargetPos = -200.0 * D2R;

  std::cout << "Flipper " << i << " Target Angle: "
            << joint[i].RefTargetPos * R2D << " deg" << std::endl;
}
}

MainActiveNode::~MainActiveNode() {

  std::cout << "[drokck]destructor of MainActive Node " << std::endl;
  main_thread_exit = true;

  // Waiting off the thread and join
  if (pthread_join(main_thread, NULL) != 0) {
    std::cerr << "Failed to join Main thread" << std::endl;
  }

  for (int i = 0; i < NUM_OF_CANABLE; i++) {
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      Rmd.TORQUE_CLOSED_LOOP_CONTROL(cansock[i], j + 1, 0, frame[i]);
      std::cout << "[" << i + 3 << "-" << j + 1 << "]"
                << "Motor Stop... " << std::endl;
      Rmd.WRITE_MOTOR_OFF(cansock[i], j + 1, frame[i]);

      while (read(cansock[i], &frame[i], sizeof(struct can_frame)) >
             0) // clear the Canable buffer
      {
        std::cout << "clear buffer ..." << std::endl;
      }
    }
  }
  // close socket can
  close(cansock[0]);
  close(cansock[1]);
  close(cansock[2]);
  close(cansock[3]);

  // Free allocated memory
  std::free(joint);

  std::cout << "Close Socket CAN " << std::endl;
}

int MainActiveNode::CAN_INIT(const std::string &can_interface_name) {
  int socket_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd == -1) {
    RCLCPP_ERROR(this->get_logger(), "Failed to create CAN socket: %s",
                 std::strerror(errno));
    perror("Socket");
    return 1; // return 1: success or warn, -1 : failed
  }
  struct ifreq ifr;                               // InterFace REQuest
  std::string ifname = can_interface_name;        // can4~7
  std::strcpy(ifr.ifr_name, ifname.c_str());      // STRing CoPY
  if (ioctl(socket_fd, SIOCGIFINDEX, &ifr) == -1) // Input Output ConTroL
  {
    RCLCPP_ERROR(this->get_logger(),
                 "Failed to retrieve CAN interface index: %s",
                 std::strerror(errno));
    perror("IOCTL");
    return 1;
  }
  struct sockaddr_can addr; // socket binding
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(socket_fd, reinterpret_cast<struct sockaddr *>(&addr),
           sizeof(addr)) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Failed to bind CAN socket: %s",
                 std::strerror(errno));
    perror("Bind");
    return 1;
  }
  return socket_fd; // File Descriptor
}

pthread_t MainActiveNode::Thread_init(void *(*thread_func)(void *), void *arg,
                                      int core, int policy, int priority) {
  struct sched_param param;
  pthread_attr_t attr;
  pthread_t thread;
  int ret;

  if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
    std::cerr << "mlockall failed" << std::endl;
    exit(-2);
  }
  /* Initialize pthread attributes (default values) */
  ret = pthread_attr_init(&attr);
  if (ret) {
    std::cerr << "init pthread attributes failed" << std::endl;
    return 0;
  }
  /* Set a specific stack size */
  size_t stack_size = 1024 * 1024 * 4; ///
  ret = pthread_attr_setstacksize(&attr, stack_size);
  if (ret) {
    std::cerr << "pthread setstacksize failed" << std::endl;
    return 0;
  }
  /* Create a pthread with specified attributes */
  ret = pthread_create(&thread, &attr, thread_func, arg);
  if (ret) {
    std::cerr << "create pthread failed" << std::endl;
    return 0;
  }
  param.sched_priority = priority;
  if (pthread_setschedparam(thread, policy, &param)) {
    std::lock_guard<std::mutex> lock(_mtx); // unlocks when lock destroyed
    return 0;
  } else {
    std::lock_guard<std::mutex> lock(_mtx);
    std::cout << "Thread priority scheduling set to " << priority << std::endl;
  }
  cpu_set_t _cpuset; // Define CPU set variable
  int nproc = sysconf(_SC_NPROCESSORS_ONLN);
  if (core >= nproc) { // 유효 CPU index는 0..nproc-1 (기존 off-by-one 수정)
    core = nproc - 1;
  }
  CPU_ZERO(&_cpuset);      // Initialize CPU set
  CPU_SET(core, &_cpuset); // Add 'core' to the set
  ret = pthread_setaffinity_np(thread, sizeof(cpu_set_t), &_cpuset);
  if (ret != 0) {
    std::lock_guard<std::mutex> lock(_mtx);
    std::cerr << "Failed to set Thread Affinity : " << std::strerror(errno)
              << std::endl;
    exit(0);
    return 0;
  } else {
    std::lock_guard<std::mutex> lock(_mtx);
    std::cout << "Thread Affinity set to CPU " << core << std::endl;
  }
  return thread;
}

void *MainActiveNode::pthread_main() {
  struct period_info pinfo;
  pinfo.period_ns = ns_TenMilSec; // 10ms
  usleep(500);
  clock_gettime(CLOCK_MONOTONIC, &(pinfo.next_period));
  auto thread_start = std::chrono::high_resolution_clock::now();

  //------------------------------------------------------------//
  while ((!main_thread_exit)) {
    pthread_testcancel();
    clock_gettime(CLOCK_MONOTONIC, &pinfo.current_time_1);

    // === Read Motor States ===
    for (int i = 0; i < NUM_OF_CANABLE;
         i++) // For vehicle control: CAN IDs 4, 5, 6, 7
    {
      for (int j = 0; j < NUM_OF_MOTOR; j++) // NUM_OF_MOTOR => 2
      {
        READ_TORQUE_SPEED_ANGLE(cansock[i], i, frame[i]);
      }
    }
    GetState();

    // === Wheel command source arbitration: joy > cmd_vel > stop ===
    int32_t final_left = 0, final_right = 0;
    {
      const int64_t now_ns = steadyNowNs();
      const bool joy_recent =
          (now_ns - last_joy_active_ns_.load()) < (int64_t)(joy_active_window_s_ * 1e9);
      const int64_t cv_ns = last_cmdvel_ns_.load();
      const bool cmdvel_fresh =
          cv_ns != 0 && (now_ns - cv_ns) < (int64_t)(cmdvel_watchdog_s_ * 1e9);
      if (joy_recent) {                       // 조이스틱 최우선
        final_left = left_rpm_command_.load();
        final_right = right_rpm_command_.load();
        auto_left_cmd_.store(0);              // 수동 개입 시 자율 목표 리셋
        auto_right_cmd_.store(0);
      } else if (cmdvel_fresh) {              // 자율(cmd_vel)
        final_left = auto_left_cmd_.load();
        final_right = auto_right_cmd_.load();
        left_rpm_command_.store(0);           // 반대편 잔여값 리셋
        right_rpm_command_.store(0);
      }                                        // 둘 다 stale -> 0 (워치독 정지)
    }
    for (int i = 1; i <= 2; i++) // CAN IDs 5, 6 correspond to index 1~2
    {
      // motorID 1 = left, motorID 2 = right (각 궤도는 앞뒤 2모터가 같은 명령)
      Rmd.RPM_CLOSED_LOOP_CONTROL(cansock[i], 2, final_right, frame[i]);
      Rmd.RPM_CLOSED_LOOP_CONTROL(cansock[i], 1, final_left, frame[i]);
    }

    // === Flipper Control ===
    // Update current positions and velocities
    joint[0].CurrentPos = motor_state[0].theta[0];
    joint[0].CurrentVel = motor_state[0].speed[0];
    joint[1].CurrentPos = motor_state[0].theta[1];
    joint[1].CurrentVel = motor_state[0].speed[1];
    joint[2].CurrentPos = motor_state[3].theta[0];
    joint[2].CurrentVel = motor_state[3].speed[0];
    joint[3].CurrentPos = motor_state[3].theta[1];
    joint[3].CurrentVel = motor_state[3].speed[1];

    // Control each flipper directly (no trajectory)
for (int i = 0; i < 4; i++) {
  joint[i].RefPos = joint[i].RefTargetPos;
  joint[i].RefVel = 0.0;
}

    // Compute torques using PD control
    ComputeTorque();

    // Apply torque commands to flippers
    // For front flippers (CAN 4)
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      Rmd.TORQUE_CLOSED_LOOP_CONTROL(cansock[0], j + 1, tau[0][j], frame[0]);
    }
    // For rear flippers (CAN 7)
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      Rmd.TORQUE_CLOSED_LOOP_CONTROL(cansock[3], j + 1, tau[3][j], frame[3]);
    }

    // Wait for the next control cycle
    pinfo.next_period.tv_nsec += pinfo.period_ns;
    while (pinfo.next_period.tv_nsec >= ns_OneSec) {
      pinfo.next_period.tv_sec++;
      pinfo.next_period.tv_nsec -= ns_OneSec;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &pinfo.next_period, NULL);
    clock_gettime(CLOCK_MONOTONIC, &pinfo.current_time_2);

    auto thread_end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> thread_time =
        thread_end - thread_start;
    thread_timer = thread_time.count();
    thread_start = std::chrono::high_resolution_clock::now();
  }
  return NULL;
}

void MainActiveNode::GetState() {
  for (int i = 0; i < NUM_OF_CANABLE; i++) {
    motor_states[i] = Get_motor_state(i);
  }
}

float MainActiveNode::func_1_cos(float t, float init, float final, float T) {
  float des;
  des = init + 0.5 * (final - init) * (1.0 - cos(PI * t / T));
  return des;
}

float MainActiveNode::dt_func_1_cos(float t, float init, float final, float T) {
  float des_v;
  des_v = 0.5 * (final - init) * (PI / T) * (sin(PI * t / T));
  return des_v;
}

void MainActiveNode::ComputeTorque() {
  // For front flippers (CAN 4)
  for (int j = 0; j < 2; j++) {
    tau[0][j] = (float)((Kp_FL * (joint[j].RefPos - joint[j].CurrentPos) +
                         Kd_FL * (joint[j].RefVel - joint[j].CurrentVel)) *
                        TauMap);
    // Saturate torque
    if (tau[0][j] > 62.5)
      tau[0][j] = 62.5;
    if (tau[0][j] < -62.5)
      tau[0][j] = -62.5;
  }
  // For rear flippers (CAN 7)
  for (int j = 0; j < 2; j++) {
    int idx = j + 2; // Indexing joint[2] and joint[3]
    tau[3][j] = (float)((Kp_FL * (joint[idx].RefPos - joint[idx].CurrentPos) +
                         Kd_FL * (joint[idx].RefVel - joint[idx].CurrentVel)) *
                        TauMap);
    // Saturate torque
    if (tau[3][j] > 62.5)
      tau[3][j] = 62.5;
    if (tau[3][j] < -62.5)
      tau[3][j] = -62.5;
  }
}

void MainActiveNode::READ_TORQUE_SPEED_ANGLE(int s, int canable,
                                             struct can_frame frame) {
  fd_set read_fds;
  struct timeval timeout;
  int ret;

  int flags = fcntl(s, F_GETFL, 0);
  fcntl(s, F_SETFL, flags | O_NONBLOCK);

  FD_ZERO(&read_fds);
  FD_SET(s, &read_fds);

  timeout.tv_sec = 0;
  timeout.tv_usec = 500;

  ret = select(s + 1, &read_fds, NULL, NULL, &timeout);
  if (ret < 0) {
    perror("Error in select");
    return;
  }
  if (FD_ISSET(s, &read_fds)) {
    int nbytes = read(s, &frame, sizeof(struct can_frame));
    if (nbytes < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        // printf("No data available.\n");
        return;
      } else {
        perror("Read");
        return;
      }
    } else if (nbytes == sizeof(struct can_frame)) {
      int motor_id = frame.can_id - 0x140;

      temp = (frame.data[1]);
      torque = (frame.data[2] << 0) | (frame.data[3] << 8);
      speed = (frame.data[4] << 0) | (frame.data[5] << 8);
      pulse = (frame.data[6] << 0) | (frame.data[7] << 8);
      degree = (float)pulse * pulse_to_degree; // pulse to degree : 2 ^-16
      motor_state[canable].temp[motor_id - 1] = temp;

      if (flag[canable][motor_id - 1] == 1) {
        previous_degree[canable][motor_id - 1] = degree;
        flag[canable][motor_id - 1] = 0;
      }

      if (degree - previous_degree[canable][motor_id - 1] < -5)
        angle_switch[canable][motor_id - 1] += 1;
      else if (degree - previous_degree[canable][motor_id - 1] > 5)
        angle_switch[canable][motor_id - 1] -= 1;

      output_degree =
          angle_switch[canable][motor_id - 1] * 10. + degree; // +-20

      if (output_degree > 360) {
        angle_switch[canable][motor_id - 1] = 0;
      } else if (output_degree < -360) {
        angle_switch[canable][motor_id - 1] = 0;
      }

      previous_degree[canable][motor_id - 1] = degree;

      if (frame.can_id == 0x141) {
        if (canable == 0) // FL
        {
          motor_state[canable].torque[0] = torque;
          motor_state[canable].speed[0] = speed * D2R / 36;
          motor_state[canable].theta[0] = (output_degree)*D2R;
        } else if (canable == 3) // RL
        {
          motor_state[canable].torque[0] = torque;
          motor_state[canable].speed[0] = speed * D2R / 36;
          motor_state[canable].theta[0] = (output_degree)*D2R;
        }
      } else if (frame.can_id == 0x142) {
        if (canable == 0) // FR
        {
          motor_state[canable].torque[1] = torque;
          motor_state[canable].speed[1] = speed * D2R / 36;
          motor_state[canable].theta[1] = (output_degree)*D2R;
        } else if (canable == 3) // RR
        {
          motor_state[canable].torque[1] = torque;
          motor_state[canable].speed[1] = speed * D2R / 36;
          motor_state[canable].theta[1] = (output_degree)*D2R;
        }
      }
    }
  }
}

void MainActiveNode::publishMessage() {
  // Publish motor states
  for (int i = 0; i < NUM_OF_CANABLE; i++) {
    for (int j = 0; j < NUM_OF_MOTOR; j++) {
      auto msg_torque = std::make_unique<std_msgs::msg::Int16>();
      msg_torque->data = motor_state[i].torque[j];
      torque_publishers[i][j]->publish(std::move(msg_torque));

      auto msg_tau = std::make_unique<std_msgs::msg::Int16>();
      msg_tau->data = tau[i][j];
      tau_publishers[i][j]->publish(std::move(msg_tau));

      auto msg_speed = std::make_unique<std_msgs::msg::Int16>();
      msg_speed->data = motor_state[i].speed[j];
      speed_publishers[i][j]->publish(std::move(msg_speed));

      auto msg_degree = std::make_unique<std_msgs::msg::Float32>();
      msg_degree->data = motor_state[i].theta[j] * R2D;
      motor_degree_publishers[i][j]->publish(std::move(msg_degree));

      auto msg_temp = std::make_unique<std_msgs::msg::Int16>();
      msg_temp->data = motor_state[i].temp[j];
      temp_publishers[i][j]->publish(std::move(msg_temp));
    }
  }
}
