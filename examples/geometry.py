"""Compute and inspect a candidate without issuing motion commands."""
from code_tools import robot

start = [.4, .02, .75]
target = [.5, -.1, .8]
print("displacement (m)", robot.measure_vector(start, target))
print("distance (m)", robot.measure_distance(start, target))
print("top-down TCP candidate", robot.propose_grasps(target))
