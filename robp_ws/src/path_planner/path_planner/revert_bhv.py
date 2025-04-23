import py_trees
import rclpy
from rclpy.node import Node


class Revert(py_trees.behaviour.Behaviour, Node): # this class is a py_tree node and a ros node
    def __init__(self, shared_node:Node, motion_node:Node, name="Revert"):
        super().__init__(name=name)
        self.node = shared_node
        self.motion_node = motion_node

    def setup(self, **kwargs):
        """ Setup fcn to Hardware or driver initialisation, Middleware initialisation (e.g. ROS pubs/subs/services) or
        a parallel checking for a valid policy configuration after children have been added or removed"""
        pass

    def initialise(self):
        """ When is this called? The first time your behaviour is ticked and anytime the
        status is not RUNNING thereafter."""  

    def update(self):
        """ Behavior Tree execution step. Called whenever the node is ticked """
        return py_trees.common.Status.SUCCESS if self.motion_node.reverse(0.3) else py_trees.common.Status.RUNNING

    def terminate(self, new_status: py_trees.common.Status):
        """
        Minimal termination implementation.
        When is this called? Whenever your behaviour switches to a non-running state.
            - SUCCESS || FAILURE : your behaviour's work cycle has finished
            - INVALID : a higher priority branch has interrupted, or shutting down
        """
        # self.node.get_logger().info(f"Terminating Motion behavior")
        pass