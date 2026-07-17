/**
 * @file offboard_control_node.cpp
 * @brief Nodo ROS2 (rclcpp) per controllo OFFBOARD di un drone via MAVROS,
 *        con supporto a sequenza di waypoint (pensato per PX4 SITL/Gazebo).
 *
 * Riferimenti:
 *  - MAVROS (ros2 branch): topic/servizi usati sotto namespace "mavros/*"
 *    https://github.com/mavlink/mavros/tree/ros2/mavros
 *  - PX4 MAVROS Offboard example (logica arm + set_mode + setpoint streaming)
 *    https://docs.px4.io/main/en/ros2/user_guide
 *
 * Comportamento:
 *  1. Attende la connessione FCU (mavros/state.connected == true).
 *  2. Pubblica setpoint di posizione locale a rate_hz (ENU) - MAVROS
 *     convertirà automaticamente in NED per il protocollo MAVLink/PX4.
 *  3. Dopo aver "riscaldato" lo stream (>= 100 messaggi, come da esempio
 *     PX4), richiede il cambio modalità a OFFBOARD e l'armamento.
 *  4. Mantiene lo streaming continuo del setpoint (obbligatorio: il timeout
 *     PX4 tra due comandi offboard è 500 ms).
 *  5. Una volta armato e in OFFBOARD, avanza lungo una sequenza di
 *     waypoint: quando la posizione corrente (mavros/local_position/pose)
 *     è entro una tolleranza dal target, e dopo un tempo minimo di "hold",
 *     passa al waypoint successivo.
 *
 * NOTA SICUREZZA: questa logica di avanzamento automatico va bene per SITL.
 * Su hardware reale servirebbero controlli aggiuntivi (limiti di velocità,
 * failsafe, kill switch raggiungibile, supervisione umana costante).
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

using namespace std::chrono_literals;

struct Waypoint
{
  double x, y, z;         // ENU, metri
  double hold_seconds;    // permanenza minima prima di avanzare al prossimo
};

class OffboardControlNode : public rclcpp::Node
{
public:
  OffboardControlNode()
  : Node("offboard_control_node")
  {
    // --- Parametri configurabili ---
    this->declare_parameter<double>("rate_hz", 20.0);        // MUST be > 2 Hz (PX4)
    this->declare_parameter<double>("wp_tolerance_m", 0.3);  // raggio di arrivo
    this->declare_parameter<bool>("loop_waypoints", false);  // ricomincia da capo?

    double rate_hz = this->get_parameter("rate_hz").as_double();
    wp_tolerance_ = this->get_parameter("wp_tolerance_m").as_double();
    loop_waypoints_ = this->get_parameter("loop_waypoints").as_bool();

    // --- Sequenza di waypoint di default (ENU: z positivo = quota) ---
    // Personalizzabile: modifica questo vettore per la tua missione SITL.
    waypoints_ = {
      {0.0, 0.0, 2.0, 5.0},   // decollo verticale, hold 5s
      {5.0, 0.0, 2.0, 3.0},   // avanti di 5m
      {5.0, 5.0, 2.0, 3.0},   // lato di 5m
      {0.0, 5.0, 2.0, 3.0},   // ritorno laterale
      {0.0, 0.0, 2.0, 3.0},   // torna al punto sopra l'origine
    };

    // --- QoS: mavros usa SensorDataQoS per molti topic ---
    auto qos = rclcpp::SensorDataQoS();

    // --- Subscriber stato FCU ---
    state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
      "mavros/state", qos,
      std::bind(&OffboardControlNode::state_cb, this, std::placeholders::_1));

    // --- Subscriber posizione locale corrente (per sapere quando avanzare) ---
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "mavros/local_position/pose", qos,
      std::bind(&OffboardControlNode::pose_cb, this, std::placeholders::_1));

    // --- Publisher setpoint posizione locale (ENU) ---
    setpoint_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "mavros/setpoint_position/local", 10);

    // --- Service client: arming e set_mode ---
    arming_client_ = this->create_client<mavros_msgs::srv::CommandBool>(
      "mavros/cmd/arming");
    set_mode_client_ = this->create_client<mavros_msgs::srv::SetMode>(
      "mavros/set_mode");

    // --- Timer principale ---
    auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&OffboardControlNode::timer_cb, this));

    last_request_ = this->now();

    RCLCPP_INFO(this->get_logger(),
      "Offboard control node avviato con %zu waypoint. Tolleranza: %.2f m",
      waypoints_.size(), wp_tolerance_);
  }

private:
  void state_cb(const mavros_msgs::msg::State::SharedPtr msg)
  {
    if (!first_state_msg_) {
      // --- Rilevamento disconnessione FCU ---
      if (prev_connected_ && !msg->connected) {
        RCLCPP_ERROR(this->get_logger(),
          "FCU disconnessa! In attesa di riconnessione...");
        // Alla riconnessione servirà un nuovo "warm-up" dello stream
        // prima di poter richiedere di nuovo OFFBOARD/arm.
        setpoints_sent_ = 0;
        mission_paused_ = true;
      }
      if (!prev_connected_ && msg->connected) {
        RCLCPP_INFO(this->get_logger(), "FCU riconnessa, ripristino streaming");
      }

      // --- Rilevamento uscita non richiesta da OFFBOARD o disarm ---
      if (prev_armed_ && !msg->armed) {
        RCLCPP_WARN(this->get_logger(),
          "Il drone si e' disarmato inaspettatamente! Missione in pausa.");
        mission_paused_ = true;
        holding_ = false;
      }
      if (prev_mode_ == "OFFBOARD" && msg->mode != "OFFBOARD") {
        RCLCPP_WARN(this->get_logger(),
          "Uscito da OFFBOARD inaspettatamente (nuova modalita': %s). "
          "Missione in pausa, tento di rientrare in OFFBOARD.",
          msg->mode.c_str());
        mission_paused_ = true;
        holding_ = false;
      }

      // --- Recupero: se torniamo armati e in OFFBOARD, riprendi la missione ---
      if (mission_paused_ && msg->armed && msg->mode == "OFFBOARD" && msg->connected) {
        RCLCPP_INFO(this->get_logger(),
          "Recupero riuscito: di nuovo armato e in OFFBOARD. Riprendo la missione.");
        mission_paused_ = false;
      }
    }

    prev_connected_ = msg->connected;
    prev_armed_ = msg->armed;
    prev_mode_ = msg->mode;
    first_state_msg_ = false;

    current_state_ = *msg;
  }

  void pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    current_pose_ = *msg;
    have_pose_ = true;
  }

  double distance_to(const Waypoint & wp) const
  {
    double dx = current_pose_.pose.position.x - wp.x;
    double dy = current_pose_.pose.position.y - wp.y;
    double dz = current_pose_.pose.position.z - wp.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  void timer_cb()
  {
    // 1) Attendi connessione FCU
    if (!current_state_.connected) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "In attesa di connessione con la FCU (mavros/state.connected)...");
      return;
    }

    // 2) Se la missione è completata (senza loop), continua a mandare
    //    l'ultimo waypoint come setpoint di "hold" e non fare altro.
    const Waypoint & wp = waypoints_[current_wp_idx_];

    geometry_msgs::msg::PoseStamped setpoint;
    setpoint.header.stamp = this->now();
    setpoint.header.frame_id = "map";
    setpoint.pose.position.x = wp.x;
    setpoint.pose.position.y = wp.y;
    setpoint.pose.position.z = wp.z;
    setpoint.pose.orientation.w = 1.0;

    // 3) Pubblica SEMPRE il setpoint, anche prima di essere in OFFBOARD:
    //    lo streaming deve precedere la richiesta di cambio modalità.
    setpoint_pub_->publish(setpoint);

    // 4) "Riscalda" lo stream prima di tentare arm/OFFBOARD
    if (setpoints_sent_ < 100) {
      setpoints_sent_++;
      return;
    }

    // 5) Richiedi OFFBOARD + arm, con throttling a 5s tra i tentativi
    auto now = this->now();
    if (current_state_.mode != "OFFBOARD" &&
        (now - last_request_) > rclcpp::Duration(5s))
    {
      request_offboard_mode();
      last_request_ = now;
      return;
    }
    if (!current_state_.armed &&
        (now - last_request_) > rclcpp::Duration(5s))
    {
      request_arm();
      last_request_ = now;
      return;
    }

    // 6) Logica di avanzamento lungo la sequenza di waypoint.
    //    Avanza solo se: siamo armati, in OFFBOARD, non in pausa per
    //    failsafe, conosciamo la posizione corrente, siamo entro
    //    tolleranza e abbiamo atteso l'hold_seconds richiesto.
    if (mission_paused_ || !current_state_.armed ||
        current_state_.mode != "OFFBOARD" || !have_pose_)
    {
      return;
    }

    if (!holding_) {
      if (distance_to(wp) <= wp_tolerance_) {
        holding_ = true;
        hold_start_ = this->now();
        RCLCPP_INFO(this->get_logger(),
          "Waypoint %zu raggiunto [%.2f, %.2f, %.2f], hold %.1fs",
          current_wp_idx_, wp.x, wp.y, wp.z, wp.hold_seconds);
      }
    } else {
      double elapsed = (this->now() - hold_start_).seconds();
      if (elapsed >= wp.hold_seconds) {
        advance_waypoint();
      }
    }
  }

  void advance_waypoint()
  {
    if (current_wp_idx_ + 1 < waypoints_.size()) {
      current_wp_idx_++;
      holding_ = false;
      RCLCPP_INFO(this->get_logger(), "Avanzo al waypoint %zu", current_wp_idx_);
    } else if (loop_waypoints_) {
      current_wp_idx_ = 0;
      holding_ = false;
      RCLCPP_INFO(this->get_logger(), "Sequenza completata, riparto dal waypoint 0");
    } else {
      // Ultimo waypoint raggiunto e nessun loop: resta in hold indefinito
      // (continua a pubblicare l'ultimo setpoint per restare in posizione).
      if (!mission_done_logged_) {
        RCLCPP_INFO(this->get_logger(),
          "Sequenza di waypoint completata. Il drone resta in hold sull'ultimo punto.");
        mission_done_logged_ = true;
      }
    }
  }

  void request_offboard_mode()
  {
    if (!set_mode_client_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(), "Servizio mavros/set_mode non pronto");
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    req->custom_mode = "OFFBOARD";

    set_mode_client_->async_send_request(
      req,
      [this](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
        auto result = future.get();
        if (result->mode_sent) {
          RCLCPP_INFO(this->get_logger(), "OFFBOARD richiesto correttamente");
        } else {
          RCLCPP_WARN(this->get_logger(), "Richiesta OFFBOARD non accettata");
        }
      });
  }

  void request_arm()
  {
    if (!arming_client_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(), "Servizio mavros/cmd/arming non pronto");
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    req->value = true;

    arming_client_->async_send_request(
      req,
      [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
        auto result = future.get();
        if (result->success) {
          RCLCPP_INFO(this->get_logger(), "Drone armato");
        } else {
          RCLCPP_WARN(this->get_logger(), "Armamento fallito");
        }
      });
  }

  // --- Stato interno ---
  mavros_msgs::msg::State current_state_;
  geometry_msgs::msg::PoseStamped current_pose_;
  bool have_pose_ = false;

  std::vector<Waypoint> waypoints_;
  size_t current_wp_idx_ = 0;
  double wp_tolerance_ = 0.3;
  bool loop_waypoints_ = false;
  bool holding_ = false;
  rclcpp::Time hold_start_;
  bool mission_done_logged_ = false;

  int setpoints_sent_ = 0;
  rclcpp::Time last_request_;

  // --- Failsafe / riconnessione ---
  bool prev_connected_ = false;
  bool prev_armed_ = false;
  std::string prev_mode_;
  bool mission_paused_ = false;      // true se abbiamo perso arm/OFFBOARD inaspettatamente
  bool first_state_msg_ = true;      // per non generare falsi allarmi all'avvio

  // --- Interfacce ROS2 ---
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_pub_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OffboardControlNode>());
  rclcpp::shutdown();
  return 0;
}