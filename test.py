#!/usr/bin/env python3

import rospy
import py_trees
from pp_behaviors import Explore  # assumes Explore is in behaviors.py

if __name__ == "__main__":
    rospy.init_node("test_explore_tree")
    py_trees.logging.level = py_trees.logging.Level.DEBUG

    # Instantiate the Explore behavior only
    scan = Explore("Scan")

    # Create root and attach scan
    root = py_trees.composites.Sequence(name="Root", memory=True)
    root.add_child(scan)

    # Create the tree
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(timeout=10)

    rospy.loginfo("Starting minimal Explore test tree...")

    rate = rospy.Rate(10)  # 10 Hz
    while not rospy.is_shutdown():
        tree.tick()
        rate.sleep()
