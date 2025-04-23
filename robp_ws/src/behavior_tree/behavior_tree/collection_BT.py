#!/usr/bin/env python
import rclpy
import py_trees
import py_trees_ros
from rclpy.node import Node
from py_trees_ros.trees import BehaviourTree
from rclpy.executors import MultiThreadedExecutor
import os
import time

# nodes
from path_planner.motion import MotionNode
from path_planner.A_star import Planner_A_star
from obstacle_on_path.obstacle_on_path import CheckPath

# bhvs
from .customTimer_BT import CustomTimer
from detection_bt.arm_segmentation_bt import ArmSegmentationBT
from detection_bt.cluster_collection_bt import ClusterBT
from handle_objects.pick_objects import SetArm, ArmIK, Place
from .collection_bhv  import UpdateObjectList, Adjust
from path_planner.motion_bhv_collection import NavigateToGoal
from path_planner.revert_bhv import Revert
from path_planner.rotate_bhv import Rotate
from path_planner.pathPlanning_bhv_collection import PathPlan
from obstacle_on_path.obstacle_on_path_bhv import ObstacleOnPath

class CollectionBT():
    def __init__(self) -> None:
        relative_path_to_file = os.path.join("/home/group3-robot/robp_group3/robp_ws/src/behavior_tree", "map_1.tsv")
        self.filename = os.path.realpath(relative_path_to_file) #introduce name of the text file
        self.objs_list, self.box_list = self.create_lists()

        # -------------------- Behaviors Parameters ------------------------------
        self.detect_and_adjust_num_reps = 3
        self.pick_and_lift_num_reps = 6
        # ----------------------------------------------------------------------
        self.executor = MultiThreadedExecutor()

        # Shared node for behaviors
        self.shared_bt_node = rclpy.create_node("shared_bt_node")

        # Real ROS nodes
        self.motion_node = MotionNode()
        self.plan_node = Planner_A_star()
        self.obstacle_node = CheckPath()

        # Behaviors that can access the shared bt node

        self.next_object_bhv = UpdateObjectList(self.shared_bt_node, self.objs_list, self.box_list, "next_object")
        # Arm movements
        self.tuck_arm = SetArm(self.shared_bt_node, 'tuck_arm', [1000,12000,2000,20000,12000,12000], 200)
        self.pick_object = ArmIK(self.shared_bt_node)
        self.lift = SetArm(self.shared_bt_node, 'lift', [10000,12000,12000,12000,12000,12000], 200)
        self.lift_after_placing = SetArm(self.shared_bt_node, 'lift_after_placing', [10000,12000,12000,12000,12000,12000], 200)
        self.place = Place(self.shared_bt_node)

        #Perception
        self.first_detect_object = ArmSegmentationBT(self.shared_bt_node, name="first_arm_segmentation")
        self.detect_object = ArmSegmentationBT(self.shared_bt_node)
        self.final_detect_object = ArmSegmentationBT(self.shared_bt_node, name = "final_arm_segmentation_bt")
        self.new_object_detected = ClusterBT(self.shared_bt_node, new_request=True, name="new_cluster")
        self.object_detected = ClusterBT(self.shared_bt_node, new_request=False, name="cluster")

        # Motion
        self.adjust = Adjust(self.shared_bt_node)
        self.navigate_to_goal = NavigateToGoal(self.shared_bt_node, self.motion_node)
        self.revert = Revert(self.shared_bt_node, self.motion_node)
        self.rotate = Rotate(self.shared_bt_node, self.motion_node)

        #Planning
        self.path_plan = PathPlan(self.shared_bt_node, self.plan_node)
        self.obstacle_on_path = ObstacleOnPath(self.shared_bt_node, self.obstacle_node)


        self.tree = self.create_tree()
        self.create_executor()

    def create_tree(self): 
        """ merge behaviors with composites """
        detect_and_adjust = py_trees.composites.Sequence( 
            name = 'Detect_and_Adjust', 
            children = [py_trees.timers.Timer("Timer", duration=2), self.detect_object, py_trees.timers.Timer("Timer", duration=1), self.adjust], #TODO: if working fine, make this sequence with adjust first
            memory = True)       
        repeat_detect_and_adjust = py_trees.decorators.Retry( # TODO introduce selector between retry and a behavior that return success, if needed
            name = 'Repeat_Detect&Adjust', 
            child = detect_and_adjust, 
            num_failures = self.detect_and_adjust_num_reps)
        fail_is_sucess =  py_trees.decorators.FailureIsSuccess(
            name = " Fail is Success (Repeat_Detect&Adjust)",
            child = repeat_detect_and_adjust
        )
        planA = py_trees.composites.Sequence(
            name="PlanA", 
            children = [self.tuck_arm, py_trees.timers.Timer("Timer", duration=2), self.first_detect_object, fail_is_sucess, py_trees.timers.Timer("Timer", duration=2), self.final_detect_object, py_trees.timers.Timer("Timer", duration=0.5), self.pick_object],
            memory = True)
        
        rotate_guard = py_trees.decorators.EternalGuard(
            name="Rotate Guard",
            child=self.rotate,
            condition=self.IK_failed_condition
        )
        
        planA_or_rotate = py_trees.trees.composites.Selector(
            name='PlanA or Rotate',
            memory=True,
            children=[planA, rotate_guard]
        )

        pick_and_lift = py_trees.composites.Sequence(
            name="Pick&Lift", 
            children = [planA_or_rotate, self.lift, py_trees.timers.Timer("Timer", duration=2)],
            memory = True)
        
        repeat_picklift = py_trees.decorators.Retry(
            name = 'Repeat_Pick&Lift', 
            child = pick_and_lift, 
            num_failures = self.pick_and_lift_num_reps)
        
        return_fail_repeat_picklift = py_trees.decorators.SuccessIsFailure(
            name = "Success is fail (Repeat_Pick&Lift)",
            child = repeat_picklift
        )

        nav_and_check = py_trees.composites.Parallel(
            name = 'Nav and Check Path',
            policy = py_trees.common.ParallelPolicy.SuccessOnOne(),
            children= [self.obstacle_on_path, self.new_object_detected, self.navigate_to_goal]
        )

        retry_cluster = py_trees.decorators.Retry(
            name='Retry Cluster',
            child=self.object_detected,
            num_failures=10 # if change, also change in launch file params
        )

        update_goal = py_trees.composites.Sequence(
            name='Update goal pos',
            memory=True,
            children=[py_trees.timers.Timer(name='Timer Cluster', duration=2), retry_cluster]
        )
        
        # EternalGuard: Ensures that the decorator only runs if new_object_detected is successful
        object_detected_guard = py_trees.decorators.EternalGuard(
            name="Object Detect Guard", 
            child=update_goal,                     
            condition=self.object_detected_condition
        )

        nav_or_update_goal = py_trees.composites.Selector(
            name='Nav or Update goal',
            memory=True,
            children=[nav_and_check, object_detected_guard]
        )

        nav_and_check_seq = py_trees.composites.Sequence(
            name='Plan and Nav',
            children=[self.path_plan, nav_or_update_goal],
            memory=True
        )

        repeat_navigate = py_trees.decorators.Retry(
            name = 'Repeat Plan and Nav',
            child=nav_and_check_seq,
            num_failures= 30000
        )

        place_and_revert = py_trees.composites.Sequence(
            name='Place and Revert',
            children=[self.place, py_trees.timers.Timer(name='place_timer', duration=1), self.lift_after_placing, py_trees.timers.Timer(name='place_timer', duration=1), self.revert],
            memory=True
        )

        pick_or_place = py_trees.composites.Selector(
            name = 'Pick_or_Place', 
            children = [place_and_revert, return_fail_repeat_picklift],
            memory = False)
        
        main_sequence = py_trees.composites.Sequence(
            name = 'Collection bhv',
            children = [self.next_object_bhv, repeat_navigate,  pick_or_place], 
            memory = True
        )

        root = py_trees.composites.Selector(name="Root", memory= False)
        root.add_children([CustomTimer(name='5min Timer', duration=300.0), main_sequence])

        return py_trees_ros.trees.BehaviourTree(root) 
    
    def create_lists(self):
        """ Function to return a list with the objects to collect, as well as the boxes"""
        data = []
        with open(self.filename, 'r') as f:
            for line in f:
                line = line.strip() # remove leading and trailing whitespaces
                words = line.split('\t')
                data.append(words)

        objs_list = [[sublist[0]] + [0.01*float(x) for x in sublist[1:]] for sublist in data if sublist[0] != 'B']
        box_list = [[sublist[0]] + [0.01*float(x) for x in sublist[1:]] for sublist in data if sublist[0] == 'B']

        return objs_list, box_list

    def object_detected_condition(self):
        return self.obstacle_on_path.status == py_trees.common.Status.INVALID
    
    def IK_failed_condition(self):
        return self.pick_object.status != py_trees.common.Status.FAILURE
    

    def create_executor(self):
        # Add nodes to multi threaded executor
        self.executor.add_node(self.shared_bt_node)
        self.executor.add_node(self.plan_node)
        self.executor.add_node(self.motion_node)
        self.executor.add_node(self.obstacle_node)


def main(args=None):
    rclpy.init(args=args)

    # Instantiate BT manager
    bt_manager = CollectionBT()
    # Setup tree with ROS context
    bt_manager.tree.setup(timeout=10.0, node=bt_manager.shared_bt_node)

    # ROS init
    start_time = time.time()
    while time.time() - start_time < 3.0 and rclpy.ok():
        bt_manager.executor.spin_once(timeout_sec=0.1)

    bt_manager.tree.tick_tock(period_ms=50)

    try:
        bt_manager.executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown() 