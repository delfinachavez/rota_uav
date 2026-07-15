import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

import rclpy
from rclpy.node import Node

import rota_uav_interface.srv

# para la prox clase:
# chequear altura
# landing que vuelva a la posición de inicial - x, y, z, yaw

class HoveringNode(Node):

    def __init__(self):
        super().__init__('hovering_node')

        self.hover_height = 0.5
        self.min_height = 0.2  # altura mínima de seguridad: no se puede setear menos
        self.vel_z = 0.
        self.vel_x = 0.
        self.vel_y = 0.
        self.vel_yaw = 0.

        # Ganancias y tolerancias para volver a la posición inicial en el landing
        self.kp_xy = 0.5
        self.kp_yaw = 0.5
        self.max_vel_xy = 0.3
        self.max_vel_yaw = 0.4
        self.xy_tol = 0.1
        self.yaw_tol = 0.05

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscriber = self.create_subscription(Odometry, '/odom', self.on_odometry, 10)

        self.timer = self.create_timer(0.1, self.timer_callback)

        self.current_pose = Odometry().pose.pose
        self.initial_pose = None
        self.teleop_cmd = Twist()

        # Service
        self.srv_landing = self.create_service(rota_uav_interface.srv.Landing, 'landing', self.landing_callback)
        self.srv_takeoff = self.create_service(rota_uav_interface.srv.Takeoff, 'takeoff', self.takeoff_callback)
        self.srv_set_height = self.create_service(rota_uav_interface.srv.SetHeight, 'set_height', self.set_height_callback)
        self.srv_set_height_control_enable = self.create_service(rota_uav_interface.srv.SetHeightControlEnable, 'set_height_control_enable', self.set_height_control_enable_callback)
        
        self.STATE = 'IDLE'
        self.enable_height_control = True

    def on_odometry(self, msg):
        self.current_pose = msg.pose.pose
        if self.initial_pose is None:
            self.initial_pose = msg.pose.pose

    def landing_callback(self, request, response):
        self.get_logger().info('Incoming request: Landing')
        self.STATE = 'LANDING'
        response.ack = False
        return response

    def takeoff_callback(self, request, response):
        self.get_logger().info('Incoming request: Take off')
        self.STATE = 'TAKEOFF'
        response.ack = False
        self.get_logger().info('Takeoff set')
        return response

    def set_height_callback(self, request, response):
        self.get_logger().info(f'Incoming request: height: {request.height}')
        if request.height < self.min_height:
            self.get_logger().warn(
                f'Altura {request.height:.2f} m por debajo del mínimo de seguridad '
                f'({self.min_height:.2f} m). Se ignora la solicitud.')
            response.ack = False
            return response
        self.hover_height = request.height
        self.STATE = 'SET_HEIGHT'
        response.ack = True
        return response

    def set_height_control_enable_callback(self, request, response):
        self.get_logger().info(f'Incoming request: Control {request.enable}')
        self.enable_height_control = request.enable
        response.ack = False
        return response

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def at_initial_horizontal(self):
        dx = self.initial_pose.position.x - self.current_pose.position.x
        dy = self.initial_pose.position.y - self.current_pose.position.y
        dist = math.hypot(dx, dy)
        yaw_err = abs(self.wrap_angle(
            self.yaw_from_quaternion(self.initial_pose.orientation)
            - self.yaw_from_quaternion(self.current_pose.orientation)))
        return dist < self.xy_tol and yaw_err < self.yaw_tol

    def compute_return_velocities(self):
        # Error de posición en el marco del mundo
        dx = self.initial_pose.position.x - self.current_pose.position.x
        dy = self.initial_pose.position.y - self.current_pose.position.y
        yaw = self.yaw_from_quaternion(self.current_pose.orientation)

        # Pasar el error del marco del mundo al marco del cuerpo del drone
        ex = dx * math.cos(yaw) + dy * math.sin(yaw)
        ey = -dx * math.sin(yaw) + dy * math.cos(yaw)
        self.vel_x = self.clamp(self.kp_xy * ex, self.max_vel_xy)
        self.vel_y = self.clamp(self.kp_xy * ey, self.max_vel_xy)

        # Alinear el yaw con el inicial
        yaw_target = self.yaw_from_quaternion(self.initial_pose.orientation)
        yaw_err = self.wrap_angle(yaw_target - yaw)
        self.vel_yaw = self.clamp(self.kp_yaw * yaw_err, self.max_vel_yaw)

    def timer_callback(self):

        self.z_pos = self.current_pose.position.z
        self.get_logger().info(f"{self.STATE} - Current height: {self.z_pos:.2f} m")

        # Por defecto sin movimiento horizontal; solo el landing lo activa
        self.vel_x = 0.
        self.vel_y = 0.
        self.vel_yaw = 0.

        if self.enable_height_control:
            if self.STATE == 'HOVERING':
                self.vel_z = 0.
            elif self.STATE == 'TAKEOFF' and self.z_pos < 2.0:
                self.vel_z = 0.1
            elif self.STATE == 'TAKEOFF':
                self.vel_z = 0.
                self.STATE = 'HOVERING'
            elif self.STATE == 'LANDING':
                if self.initial_pose is None:
                    self.vel_z = 0.
                else:
                    # Mantener x, y, yaw iniciales para aterrizar
                    self.compute_return_velocities()
                    if not self.at_initial_horizontal():
                        # Todavía no alineado: mantener la altura
                        self.vel_z = 0.
                    elif self.initial_pose.position.z < self.z_pos:
                        # Ya alineado en horizontal: descender hasta la altura inicial
                        self.vel_z = -0.1
                    else:
                        # Aterriza en la posición inicial
                        self.vel_z = 0.
                        self.STATE = 'HOVERING'
            elif self.STATE == 'SET_HEIGHT':
                if self.z_pos < self.hover_height - 0.1:
                    self.vel_z = 0.1
                elif self.z_pos > self.hover_height + 0.1:
                    self.vel_z = -0.1
                else:
                    self.vel_z = 0.
                    self.STATE = 'HOVERING'

        new_cmd_msg = Twist()

        new_cmd_msg.linear.x = self.vel_x
        new_cmd_msg.linear.y = self.vel_y
        new_cmd_msg.linear.z = self.vel_z
        new_cmd_msg.angular.x = 0.
        new_cmd_msg.angular.y = 0.
        new_cmd_msg.angular.z = self.vel_yaw

        self.publisher_.publish(new_cmd_msg)

def main(args=None):
    rclpy.init(args=args)

    node = HoveringNode()

    rclpy.spin(node)

    rclpy.shutdown()


if __name__ == '__main__':
    main()
