#!/usr/bin/env python

import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb
from MyBehaviours.Explore import Explore
from MyBehaviours.FindNBV import FindNBV
from MyBehaviours.PlanPath import PlanPath
from MyBehaviours.FollowPath import FollowPath

# from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# from mybehaviors.svc_service_node import CheckPathService

class RetryUntilSuccess(py_trees.decorators.Decorator):
    def __init__(self, child, name="RetryUntilSuccess"):
        super(RetryUntilSuccess, self).__init__(child=child, name=name)

    def update(self):
        child_status = self.decorated.status

        if child_status == py_trees.common.Status.SUCCESS:
            return py_trees.common.Status.SUCCESS
        elif child_status == py_trees.common.Status.FAILURE:
            # If failure, reset the child and retry
            self.decorated.stop(py_trees.common.Status.INVALID)
            return py_trees.common.Status.RUNNING
        else:
            # If running, continue running without stopping/resetting
            return py_trees.common.Status.RUNNING

if __name__ == "__main__":

    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")
    # root = py_trees.composites.Sequence("RootSequence", memory=True)

    # Set up the blackboard
    blackboard = bb.Client(name="blackboard")
    #blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    # blackboard.set("goals",  [[2, 0.7],[3,1]])
    blackboard.set("goals", [])


    # Create pick behaviors.
    # init_map = Explore("Scan")
    scan = Explore("Scan")
    find_nbv = FindNBV("FindNBV") #  ← new node
    plan = PlanPath("PlanPath", blackboard) # name changed to PlanPath from PlanPick
    follow = FollowPath("FollowPath")

    # create a decorator to retry until success.
    explore = py_trees.composites.Sequence("Explore", memory=True)
    explore.add_children([scan,find_nbv, plan, follow])

    repeat_explore = py_trees.decorators.Repeat(
            name="Loop",
            num_success=20,
            child=explore)

    # done_when_empty = py_trees.decorators.FailureIsSuccess(
    #         name="LoopDone",
    #         child=keep_running)

    root = py_trees.composites.Sequence("Root", memory=True)
    root.add_children([repeat_explore]) #

    # root.add_children([explore,plan,follow])

    # Create and setup the behavior tree.
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)
    
    # Optionally, save the tree as an image.
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("hands_on_planning_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)
    
    # Tick the tree until completion.
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass