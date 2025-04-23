#!/usr/bin/env python
import py_trees
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class PathPlan(py_trees.behaviour.Behaviour):
    def __init__(self, shared_node:Node, plan_node:Node, name="PathPlannerBT"):
        super().__init__(name=name)
        self.node = shared_node
        self.path_planner = plan_node

    def setup(self, **kwargs):
        """ Setup function, called once before the first update. """
        self.next_goal_type_pub = self.node.create_subscription(String,'/goal_type', self.goal_type_callback, 10)
        self.goal_type = "Object"

    def initialise(self):
        """ Called when the behavior starts (on the first tick). """
        self.node.get_logger().info("Path planner behavior initialized")

    def update(self):
        """ Behavior Tree update step. Called every tick of the BT. """
        if self.goal_type == "Box":
            goal_threash = 4
        else:
            goal_threash = 3
        return py_trees.common.Status.SUCCESS if self.path_planner.path_plan(goal_threash) else py_trees.common.Status.FAILURE

    def terminate(self, new_status: py_trees.common.Status):
        """ Called when the behavior finishes or is interrupted. """
        pass

    def goal_type_callback(self,msg:String):
        self.goal_type = msg.data