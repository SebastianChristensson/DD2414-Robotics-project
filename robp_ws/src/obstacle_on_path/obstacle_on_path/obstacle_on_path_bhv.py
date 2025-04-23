#!/usr/bin/env python
import py_trees
import rclpy
from rclpy.node import Node


class ObstacleOnPath(py_trees.behaviour.Behaviour):
    def __init__(self, shared_node:Node, obstacle_check_node:Node, name="CheckPathInBT"):
        super().__init__(name=name)
        self.node = shared_node
        self.check_path = obstacle_check_node

    def setup(self, **kwargs):
        """ Setup function, called once before the first update. """  

    def initialise(self):
        """ Called when the behavior starts (on the first tick). """
        

    def update(self):
        """ Behavior Tree update step. Called every tick of the BT. """
        clear_path = self.check_path.behaviour()
        if clear_path:
            return py_trees.common.Status.RUNNING
        else:
            self.node.get_logger().info(f"Found obstacle on path")
            return py_trees.common.Status.FAILURE
            

    def terminate(self, new_status: py_trees.common.Status):
        """ Called when the behavior finishes or is interrupted. """
        
