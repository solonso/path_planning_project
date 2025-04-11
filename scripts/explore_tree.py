#!/usr/bin/env python

import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb
from mybehaviors.FollowPath import FollowPath
from mybehaviors.explore import Explore
# from mybehaviors.GetObject import GetObject
# from mybehaviors.LetObject import LetObject
from mybehaviors.PlanPath import PlanPath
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
    root = py_trees.composites.Sequence("RootSequence", memory=True)
    
    # Set up the blackboard with goals.
    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.set("goals",  [[1.6, 0.7], [-0.1, 3.4], [2.58, 3.15],[-0.1, 3.4], [0.54, 2.36], [-0.1, 3.4]])
    
    # Create pick behaviors.
    # plan_pick = PlanPath("PlanPick", blackboard)
    # follow_pick = FollowPath("FollowPick")
    explore = Explore("Exploration")
    root.add_child(explore)




    # Create and setup the behavior tree.
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)
    
    # Optionally, save the tree as an image.
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("pick_up_objects_task")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)
    
    # Tick the tree until completion.
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS or len(blackboard.get("goals"))==0:
                print("Task complete: all balls have been picked and placed.")
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
