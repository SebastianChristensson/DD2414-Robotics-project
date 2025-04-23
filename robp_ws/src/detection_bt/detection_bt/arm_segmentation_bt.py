import py_trees
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class ArmSegmentationBT(py_trees.behaviour.Behaviour):
    def __init__(self, shared_node: Node, name="arm_segmentation_bt"):
        super().__init__(name)
        
        self.node = shared_node
        self.object_found = None

    def setup(self, **kwargs):
        """ Initialize ROS publishers and subscribers. """
        # Subscribe to clustering result
        self.result_sub = self.node.create_subscription(
            Bool, "/arm_camera/result", self.result_callback, 10)

        # Publish to request clustering
        self.request_pub = self.node.create_publisher(Bool, "/arm_camera/request", 10)

    def initialise(self):
        self.object_found = None
        msg = Bool()
        msg.data = True
        self.request_pub.publish(msg)
        self.node.get_logger().warn(f"Resetting arm camera segmentation")

    def update(self):
        if self.object_found is None:
            return py_trees.common.Status.RUNNING
        return py_trees.common.Status.SUCCESS if self.object_found else py_trees.common.Status.FAILURE

    def terminate(self, new_status: py_trees.common.Status):
        pass

    def result_callback(self, msg):
        self.object_found = msg.data

