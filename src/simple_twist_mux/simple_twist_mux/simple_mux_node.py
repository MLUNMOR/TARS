import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool

class SimpleMuxNode(Node):
    def __init__(self):
        super().__init__('simple_mux')

        # 1. Declarar y leer parámetros del YAML
        self.declare_parameter('vel_timeout', 0.5)
        self.declare_parameter('perm_timeout', 10.0)

        self.declare_parameter('teleop_topic', '/cmd_vel_teleop')
        self.declare_parameter('voice_topic', '/cmd_vel_voice')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('e_stop_topic', '/e_stop')
        self.declare_parameter('perm_topic', '/perm')

        self.vel_timeout = self.get_parameter('vel_timeout').value
        self.perm_timeout = self.get_parameter('perm_timeout').value
        
        teleop_top = self.get_parameter('teleop_topic').value
        voice_top = self.get_parameter('voice_topic').value
        out_top = self.get_parameter('output_topic').value
        estop_top = self.get_parameter('e_stop_topic').value
        perm_top = self.get_parameter('perm_topic').value

        # 2. Variables de estado
        self.e_stop = False
        self.perm_active = False
        self.last_perm_time = self.get_clock().now()

        self.last_teleop = None
        self.last_teleop_time = self.get_clock().now()

        self.last_voice = None
        self.last_voice_time = self.get_clock().now()

        # 3. Suscriptores a TwistStamped
        self.create_subscription(TwistStamped, teleop_top, self.cb_teleop, 10)
        self.create_subscription(TwistStamped, voice_top, self.cb_voice, 10)

        # 4. Suscriptores de locks
        self.create_subscription(Bool, estop_top, self.cb_estop, 10)
        self.create_subscription(Bool, perm_top, self.cb_perm, 10)

        # 5. Publicador de salida
        self.pub_cmd = self.create_publisher(TwistStamped, out_top, 10)

        # 6. Bucle de control a 50Hz
        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info("Simple Mux iniciado correctamente.")

    def cb_teleop(self, msg):
        self.last_teleop = msg
        self.last_teleop_time = self.get_clock().now()

    def cb_voice(self, msg):
        self.last_voice = msg
        self.last_voice_time = self.get_clock().now()

    def cb_estop(self, msg):
        self.e_stop = msg.data
        if self.e_stop:
            self.get_logger().warn("!PARADA DE EMERGENCIA ACTIVADA!")

    def cb_perm(self, msg):
        self.perm_active = msg.data
        self.last_perm_time = self.get_clock().now()

    def publish_zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.pub_cmd.publish(msg)

    def control_loop(self):
        now = self.get_clock().now()

        # --- Botón de emergencia ---
        if self.e_stop:
            self.publish_zero()
            return 

        # --- Permiso del gestor ---
        perm_elapsed = (now - self.last_perm_time).nanoseconds / 1e9
        if not self.perm_active or perm_elapsed > self.perm_timeout:
            self.publish_zero()
            return

        # --- Teleoperación (Prioritario) ---
        teleop_elapsed = (now - self.last_teleop_time).nanoseconds / 1e9
        if teleop_elapsed < self.vel_timeout and self.last_teleop is not None:
            self.pub_cmd.publish(self.last_teleop)
            return

        # --- Comandos de voz (Menor prioridad) ---
        voice_elapsed = (now - self.last_voice_time).nanoseconds / 1e9
        if voice_elapsed < self.vel_timeout and self.last_voice is not None:
            self.pub_cmd.publish(self.last_voice)
            return
        
        # --- Si nadie está publicando activamente ---
        self.publish_zero()

def main(args=None):
    rclpy.init(args=args)
    node = SimpleMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()