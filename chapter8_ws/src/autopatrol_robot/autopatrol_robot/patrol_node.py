import rclpy
from geometry_msgs.msg import PoseStamped, Pose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from rclpy.duration import Duration
from autopatrol_interfaces.srv import SpeachText
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class PatrolNode(BasicNavigator):
    def __init__(self, node_name='patrol_node'):
        super().__init__(node_name)
        # 导航相关定义
        self.declare_parameter('initial_point', [0.0, 0.0, 0.0])
        self.declare_parameter('target_points', [0.0, 0.0, 0.0, 1.0, 1.0, 1.57])
        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points_ = self.get_parameter('target_points').value
        self.buffer_ = Buffer()
        # 注意：不要用 spin_thread=True，那会让 TF 线程和 BasicNavigator 抢同一个节点的执行器；
        # TF 数据在导航/服务调用的 spin 过程中接收，get_current_pose 中也会主动 spin_once
        self.listener_ = TransformListener(self.buffer_, self)
        
        self.speach_client_ = self.create_client(SpeachText, 'speech_text')
        
        self.declare_parameter('image_save_path', '')
        self.image_save_path = self.get_parameter('image_save_path').value
        self.bridge = CvBridge()
        self.latest_image = None
        self.subscription_image = self.create_subscription(
            Image, '/camera_sensor/image_raw', self.image_callback, 10)

        # 图片保存路径：优先使用参数 image_save_path，未设置时使用默认路径
        if not self.image_save_path:
            self.image_save_path = os.path.join(
                os.path.expanduser('~'),
                'chap8_ws', 'src', 'autopatrol_robot', 'result'
            )
        os.makedirs(self.image_save_path, exist_ok=True)


    def image_callback(self, msg):
        """
        将最新的消息放到 latest_image 中
        """
        self.latest_image = msg

    def record_image(self):
        if self.latest_image is not None:
            pose = self.get_current_pose()
            if pose is None:
                self.get_logger().warn('未获取到当前位姿，跳过图像记录')
                return
            cv_image = self.bridge.imgmsg_to_cv2(self.latest_image)
            filename = f'image_{pose.translation.x:3.2f}_{pose.translation.y:3.2f}.png'
            cv2.imwrite(os.path.join(self.image_save_path, filename), cv_image)
            self.get_logger().info(f'保存: {filename}')
        
    def speach_text(self, text):
        """
        调用服务播放语音
        """
        while not self.speach_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语合成服务未上线，等待中...')

        request = SpeachText.Request()
        request.text = text
        future = self.speach_client_.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            result = future.result().result
            if result:
                self.get_logger().info(f'语音合成成功：{text}')
            else:
                self.get_logger().warn(f'语音合成失败：{text}')
        else:
            self.get_logger().warn('语音合成服务请求失败')

    def get_pose_by_xyyaw(self, x, y, yaw):
        """
        通过 x,y,yaw 合成 PoseStamped
        """
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        rotation_quat = quaternion_from_euler(0, 0, yaw)
        pose.pose.orientation.x = rotation_quat[0]
        pose.pose.orientation.y = rotation_quat[1]
        pose.pose.orientation.z = rotation_quat[2]
        pose.pose.orientation.w = rotation_quat[3]
        return pose

    def init_robot_pose(self):
        """
        初始化机器人位姿
        """
        # 从参数获取初始化点
        self.initial_point_ = self.get_parameter('initial_point').value
        # 合成位姿并进行初始化
        self.setInitialPose(self.get_pose_by_xyyaw(
            self.initial_point_[0], self.initial_point_[1], self.initial_point_[2]))
        # 等待直到导航激活
        self.waitUntilNav2Active()
        

    def get_target_points(self):
        """
        通过参数值获取目标点集合
        """
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        for index in range(int(len(self.target_points_)/3)):
            x = self.target_points_[index*3]
            y = self.target_points_[index*3+1]
            yaw = self.target_points_[index*3+2]
            points.append([x, y, yaw])
            self.get_logger().info(f'获取到目标点：{index}->({x},{y},{yaw})')
        return points
        

    def nav_to_pose(self, target_pose):
        """
        导航到指定位姿
        """
        target_pose.header.stamp = self.get_clock().now().to_msg()
        if not self.goToPose(target_pose):
            self.get_logger().error('导航目标被拒绝或发送失败')
            return False
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if feedback:
                self.get_logger().info(f'预计：{Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9} s 后到达')
        # 最终结果判断
        result = self.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('导航结果：成功')
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('导航结果：被取消')
        elif result == TaskResult.FAILED:
            self.get_logger().error('导航结果：失败')
        else:
            self.get_logger().error('导航结果：返回状态无效')
        return result == TaskResult.SUCCEEDED
    

    def get_current_pose(self, max_attempts=50):
        """
        通过TF获取当前位姿
        """
        for _ in range(max_attempts):
            if not rclpy.ok():
                break
            try:
                # 非阻塞查询最新变换；节点不在后台 spin，阻塞等待没有意义
                tf = self.buffer_.lookup_transform(
                    'map', 'base_footprint', rclpy.time.Time())
                transform = tf.transform
                rotation_euler = euler_from_quaternion([
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                    transform.rotation.w ])
                self.get_logger().info(f'平移:{transform.translation}, 旋转四元数:{transform.rotation}: 旋转欧拉角:{rotation_euler}')
                return transform
            except Exception as e:
                self.get_logger().warn(f'不能够获取坐标变换，原因：{str(e)}')
                # 主动处理回调，让 TF 监听器收到新数据
                rclpy.spin_once(self, timeout_sec=0.1)
        return None


def main():
    rclpy.init()
    patrol = PatrolNode()
    patrol.speach_text(text='正在初始化位置')
    patrol.init_robot_pose()
    patrol.speach_text(text='位置初始化完成')

    while rclpy.ok():
        for point in patrol.get_target_points():
            x, y, yaw = point[0], point[1], point[2]
            # 导航到目标点
            target_pose = patrol.get_pose_by_xyyaw(x, y, yaw)
            patrol.speach_text(text=f'准备前往目标点{x},{y}')
            if not patrol.nav_to_pose(target_pose):
                patrol.speach_text(text=f'前往目标点{x},{y}失败，跳过')
                continue

            patrol.speach_text(text=f"已到达目标点{x},{y}，准备记录图像")
            patrol.record_image()
            patrol.speach_text(text=f"图像记录完成")
    rclpy.shutdown()