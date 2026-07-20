#!/usr/bin/env python3
"""
Nodo ROS2 (rclpy) per controllo OFFBOARD di un drone via MAVROS,
con supporto a sequenza di waypoint (pensato per PX4 SITL/Gazebo).

Riferimenti:
 - MAVROS (ros2 branch): topic/servizi usati sotto namespace "mavros/*"
   https://github.com/mavlink/mavros/tree/ros2/mavros
 - PX4 MAVROS Offboard example (logica arm + set_mode + setpoint streaming)
   https://docs.px4.io/main/en/ros2/user_guide

Comportamento:
 1. Attende la connessione FCU (mavros/state.connected == true).
 2. Pubblica setpoint di posizione locale a rate_hz (ENU) - MAVROS
    convertira' automaticamente in NED per il protocollo MAVLink/PX4.
 3. Dopo aver "riscaldato" lo stream (>= 100 messaggi, come da esempio
    PX4), richiede il cambio modalita' a OFFBOARD e l'armamento.
 4. Mantiene lo streaming continuo del setpoint (obbligatorio: il timeout
    PX4 tra due comandi offboard e' 500 ms).
 5. Una volta armato e in OFFBOARD, avanza lungo una sequenza di
    waypoint: quando la posizione corrente (mavros/local_position/pose)
    e' entro una tolleranza dal target, e dopo un tempo minimo di "hold",
    passa al waypoint successivo.

NOTA SICUREZZA: questa logica di avanzamento automatico va bene per SITL.
Su hardware reale servirebbero controlli aggiuntivi (limiti di velocita',
failsafe, kill switch raggiungibile, supervisione umana costante).
"""

import os
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


@dataclass
class Waypoint:
    x: float
    y: float
    z: float
    hold_seconds: float


class OffboardControlNode(Node):

    def __init__(self):
        super().__init__('offboard_control_node')

        # --- Parametri configurabili ---
        self.declare_parameter('rate_hz', 20.0)        # MUST be > 2 Hz (PX4)
        self.declare_parameter('wp_tolerance_m', 0.3)  # raggio di arrivo
        self.declare_parameter('loop_waypoints', False)  # ricomincia da capo?

        rate_hz = self.get_parameter('rate_hz').value
        self.wp_tolerance_ = self.get_parameter('wp_tolerance_m').value
        self.loop_waypoints_ = self.get_parameter('loop_waypoints').value

        # --- Sequenza di waypoint di default (ENU: z positivo = quota) ---
        # Personalizzabile: modifica questa lista per la tua missione SITL.
        self.waypoints_ = [
            Waypoint(0.0, 0.0, 2.0, 5.0),   # decollo verticale, hold 5s
            Waypoint(5.0, 0.0, 2.0, 3.0),   # avanti di 5m
            Waypoint(5.0, 5.0, 2.0, 3.0),   # lato di 5m
            Waypoint(0.0, 5.0, 2.0, 3.0),   # ritorno laterale
            Waypoint(0.0, 0.0, 2.0, 3.0),   # torna al punto sopra l'origine
        ]

        # --- Stato interno ---
        self.current_state_ = State()
        self.current_pose_ = PoseStamped()
        self.have_pose_ = False

        self.current_wp_idx_ = 0
        self.holding_ = False
        self.hold_start_ = self.get_clock().now()
        self.mission_done_logged_ = False

        self.setpoints_sent_ = 0
        self.last_request_ = self.get_clock().now()

        # --- Failsafe / riconnessione ---
        self.prev_connected_ = False
        self.prev_armed_ = False
        self.prev_mode_ = ''
        self.mission_paused_ = False   # true se abbiamo perso arm/OFFBOARD inaspettatamente
        self.first_state_msg_ = True   # per non generare falsi allarmi all'avvio

        # --- Subscriber stato FCU ---
        self.state_sub_ = self.create_subscription(
            State, 'mavros/state', self.state_cb, qos_profile_sensor_data)

        # --- Subscriber posizione locale corrente (per sapere quando avanzare) ---
        self.pose_sub_ = self.create_subscription(
            PoseStamped, 'mavros/local_position/pose', self.pose_cb, qos_profile_sensor_data)

        # --- Publisher setpoint posizione locale (ENU) ---
        self.setpoint_pub_ = self.create_publisher(
            PoseStamped, 'mavros/setpoint_position/local', 10)

        # --- Service client: arming e set_mode ---
        self.arming_client_ = self.create_client(CommandBool, 'mavros/cmd/arming')
        self.set_mode_client_ = self.create_client(SetMode, 'mavros/set_mode')

        # --- Timer principale ---
        self.timer_ = self.create_timer(1.0 / rate_hz, self.timer_cb)

        self.get_logger().info(
            f'Offboard control node avviato con {len(self.waypoints_)} waypoint. '
            f'Tolleranza: {self.wp_tolerance_:.2f} m')

    def state_cb(self, msg: State):
        if not self.first_state_msg_:
            # --- Rilevamento disconnessione FCU ---
            if self.prev_connected_ and not msg.connected:
                self.get_logger().error('FCU disconnessa! In attesa di riconnessione...')
                # Alla riconnessione servira' un nuovo "warm-up" dello stream
                # prima di poter richiedere di nuovo OFFBOARD/arm.
                self.setpoints_sent_ = 0
                self.mission_paused_ = True
            if not self.prev_connected_ and msg.connected:
                self.get_logger().info('FCU riconnessa, ripristino streaming')

            # --- Rilevamento uscita non richiesta da OFFBOARD o disarm ---
            if self.prev_armed_ and not msg.armed:
                self.get_logger().warn('Il drone si e\' disarmato inaspettatamente! Missione in pausa.')
                self.mission_paused_ = True
                self.holding_ = False
            if self.prev_mode_ == 'OFFBOARD' and msg.mode != 'OFFBOARD':
                self.get_logger().warn(
                    f'Uscito da OFFBOARD inaspettatamente (nuova modalita\': {msg.mode}). '
                    'Missione in pausa, tento di rientrare in OFFBOARD.')
                self.mission_paused_ = True
                self.holding_ = False

            # --- Recupero: se torniamo armati e in OFFBOARD, riprendi la missione ---
            if self.mission_paused_ and msg.armed and msg.mode == 'OFFBOARD' and msg.connected:
                self.get_logger().info('Recupero riuscito: di nuovo armato e in OFFBOARD. Riprendo la missione.')
                self.mission_paused_ = False

        self.prev_connected_ = msg.connected
        self.prev_armed_ = msg.armed
        self.prev_mode_ = msg.mode
        self.first_state_msg_ = False

        self.current_state_ = msg

    def pose_cb(self, msg: PoseStamped):
        self.current_pose_ = msg
        self.have_pose_ = True

    def distance_to(self, wp: Waypoint) -> float:
        dx = self.current_pose_.pose.position.x - wp.x
        dy = self.current_pose_.pose.position.y - wp.y
        dz = self.current_pose_.pose.position.z - wp.z
        return (dx * dx + dy * dy + dz * dz) ** 0.5

    def timer_cb(self):
        # 1) Attendi connessione FCU
        if not self.current_state_.connected:
            self.get_logger().info(
                'In attesa di connessione con la FCU (mavros/state.connected)...',
                throttle_duration_sec=2.0)
            return

        wp = self.waypoints_[self.current_wp_idx_]

        setpoint = PoseStamped()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.header.frame_id = 'map'
        setpoint.pose.position.x = wp.x
        setpoint.pose.position.y = wp.y
        setpoint.pose.position.z = wp.z
        setpoint.pose.orientation.w = 1.0

        # 2) Pubblica SEMPRE il setpoint, anche prima di essere in OFFBOARD:
        #    lo streaming deve precedere la richiesta di cambio modalita'.
        self.setpoint_pub_.publish(setpoint)

        # 3) "Riscalda" lo stream prima di tentare arm/OFFBOARD
        if self.setpoints_sent_ < 100:
            self.setpoints_sent_ += 1
            return

        # 4) Richiedi OFFBOARD + arm, con throttling a 5s tra i tentativi
        now = self.get_clock().now()
        if self.current_state_.mode != 'OFFBOARD' and (now - self.last_request_) > Duration(seconds=5):
            self.request_offboard_mode()
            self.last_request_ = now
            return
        if not self.current_state_.armed and (now - self.last_request_) > Duration(seconds=5):
            self.request_arm()
            self.last_request_ = now
            return

        # 5) Logica di avanzamento lungo la sequenza di waypoint.
        #    Avanza solo se: siamo armati, in OFFBOARD, non in pausa per
        #    failsafe, conosciamo la posizione corrente, siamo entro
        #    tolleranza e abbiamo atteso l'hold_seconds richiesto.
        if (self.mission_paused_ or not self.current_state_.armed or
                self.current_state_.mode != 'OFFBOARD' or not self.have_pose_):
            return

        if not self.holding_:
            if self.distance_to(wp) <= self.wp_tolerance_:
                self.holding_ = True
                self.hold_start_ = self.get_clock().now()
                self.get_logger().info(
                    f'Waypoint {self.current_wp_idx_} raggiunto '
                    f'[{wp.x:.2f}, {wp.y:.2f}, {wp.z:.2f}], hold {wp.hold_seconds:.1f}s')
        else:
            elapsed = (self.get_clock().now() - self.hold_start_).nanoseconds / 1e9
            if elapsed >= wp.hold_seconds:
                self.advance_waypoint()

    def advance_waypoint(self):
        if self.current_wp_idx_ + 1 < len(self.waypoints_):
            self.current_wp_idx_ += 1
            self.holding_ = False
            self.get_logger().info(f'Avanzo al waypoint {self.current_wp_idx_}')
        elif self.loop_waypoints_:
            self.current_wp_idx_ = 0
            self.holding_ = False
            self.get_logger().info('Sequenza completata, riparto dal waypoint 0')
        else:
            # Ultimo waypoint raggiunto e nessun loop: resta in hold indefinito
            # (continua a pubblicare l'ultimo setpoint per restare in posizione).
            if not self.mission_done_logged_:
                self.get_logger().info(
                    'Sequenza di waypoint completata. Il drone resta in hold sull\'ultimo punto.')
                self.mission_done_logged_ = True

    def request_offboard_mode(self):
        if not self.set_mode_client_.service_is_ready():
            self.get_logger().warn('Servizio mavros/set_mode non pronto')
            return
        req = SetMode.Request()
        req.custom_mode = 'OFFBOARD'

        future = self.set_mode_client_.call_async(req)
        future.add_done_callback(self._on_set_mode_response)

    def _on_set_mode_response(self, future):
        result = future.result()
        if result.mode_sent:
            self.get_logger().info('OFFBOARD richiesto correttamente')
        else:
            self.get_logger().warn('Richiesta OFFBOARD non accettata')

    def request_arm(self):
        if not self.arming_client_.service_is_ready():
            self.get_logger().warn('Servizio mavros/cmd/arming non pronto')
            return
        req = CommandBool.Request()
        req.value = True

        future = self.arming_client_.call_async(req)
        future.add_done_callback(self._on_arm_response)

    def _on_arm_response(self, future):
        result = future.result()
        if result.success:
            self.get_logger().info('Drone armato')
        else:
            self.get_logger().warn('Armamento fallito')


def _maybe_wait_for_debugger():
    if os.environ.get('OFFBOARD_CONTROL_DEBUG', 'false').lower() not in ('1', 'true'):
        return
    import debugpy
    port = int(os.environ.get('OFFBOARD_CONTROL_DEBUG_PORT', '5678'))
    debugpy.listen(('0.0.0.0', port))
    print(f'[offboard_control_node] debugpy in attesa di attach sulla porta {port}...', flush=True)
    debugpy.wait_for_client()
    print('[offboard_control_node] Debugger collegato, proseguo.', flush=True)


def main(args=None):
    _maybe_wait_for_debugger()

    rclpy.init(args=args)
    node = OffboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
