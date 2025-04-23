import py_trees
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class NavigateToGoal(py_trees.behaviour.Behaviour): # this class is a py_tree node and a ros node
    def __init__(self, shared_node:Node, motion_node:Node, name="NavigateToGoal"):
        super().__init__(name=name)
        
        self.node = shared_node
        self.motion_node = motion_node
        self.fine = False
        self.motion_node.mode = 1

    def setup(self, **kwargs):
        """ Setup fcn to Hardware or driver initialisation, Middleware initialisation (e.g. ROS pubs/subs/services) or
        a parallel checking for a valid policy configuration after children have been added or removed"""
        self.node.create_subscription(
            Bool, "/motion/fine", self.fine_callback, 
            rclpy.qos.QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def initialise(self):
        """ When is this called? The first time your behaviour is ticked and anytime the
        status is not RUNNING thereafter."""  
        self.node.get_logger().info("Motion behavior initialized")
        self.motion_node.path_reached, self.motion_node.goal_reached_flag, self.motion_node.do_adjust_yaw = False, False, False # FRANCISCO CHANGED
        self.fine=False
        

    def update(self):
        """ Behavior Tree execution step. Called whenever the node is ticked """
        #self.node.get_logger().info(f"Is goal: {self.motion_node.is_goal}, Goal reached: {self.motion_node.goal_reached_flag}")
        #self.node.get_logger().info(f"Is path: {self.motion_node.is_path}, Path reached: {self.motion_node.path_reached}")
        
        if self.motion_node.is_path:
            if self.motion_node.path_reached:
                self.motion_node.is_path = False
                return py_trees.common.Status.SUCCESS
            else:
                return py_trees.common.Status.RUNNING if self.motion_node.navigate_to_goal(fine=self.fine) else py_trees.common.Status.FAILURE
        elif self.motion_node.is_goal:
            if self.motion_node.goal_reached_flag:
                #self.motion_node.is_goal = False
                return py_trees.common.Status.SUCCESS
            else:
                return py_trees.common.Status.RUNNING if self.motion_node.navigate_to_goal(fine=self.fine) else py_trees.common.Status.FAILURE
        else: 
            #self.node.get_logger().info(f"Is goal: {self.motion_node.is_goal}, Goal reached: {self.motion_node.goal_reached_flag}")

            return py_trees.common.Status.FAILURE
    
    def terminate(self, new_status: py_trees.common.Status):
        """
        Minimal termination implementation.
        When is this called? Whenever your behaviour switches to a non-running state.
            - SUCCESS || FAILURE : your behaviour's work cycle has finished
            - INVALID : a higher priority branch has interrupted, or shutting down
        """
        # self.node.get_logger().info(f"Terminating Motion behavior")
        pass

    def fine_callback(self, msg:Bool):
        self.fine = msg.data