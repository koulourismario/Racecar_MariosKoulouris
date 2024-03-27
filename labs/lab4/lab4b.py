"""
Copyright MIT and Harvey Mudd College
MIT License
Summer 2020

Lab 4B - LIDAR Wall Following
"""

########################################################################################
# Imports
########################################################################################

import sys
import cv2 as cv
import numpy as np

sys.path.insert(0, "../../library")
import racecar_core
import racecar_utils as rc_utils

########################################################################################
# Global variables
########################################################################################

rc = racecar_core.create_racecar()

# Add any global variables here

MIN_CONTOUR_AREA = 500
DIST = 80
RECOVER_BLUE = False
RECOVER_RED = False
APPROACH_SPEED = 0.65
TURN_SPEED = 0.50
RECOVER_ANGLE = 0.65
TURN_ANGLE =  0.75
counter = 0.0
hax = 0

LEFT_WINDOW = (260, 280)
RIGHT_WINDOW = (80, 100)
LEFT45_WINDOW = (305, 325)
RIGHT45_WINDOW = (35, 55)

########################################################################################
# Functions
########################################################################################


def start():
    """
    This function is run once every time the start button is pressed
    """
    # Have the car begin at a stop
    rc.drive.stop()

    # Print start message
    print(">> Lab 4B - LIDAR Wall Following")


def update():
    """
    After start() is run, this function is run every frame until the back button
    is pressed
    """

    global speed
    global angle
    global hax
    global leftDist
    global rightDist
    global left45Dist
    global right45Dist

    rc.drive.set_max_speed(0.25)

    hax += rc.get_delta_time()
    print(f"hax: {hax}")

    scan = rc.lidar.get_samples()
    _, leftDist = rc_utils.get_lidar_closest_point(scan, LEFT_WINDOW)
    _, rightDist = rc_utils.get_lidar_closest_point(scan, RIGHT_WINDOW)
    _, left45Dist = rc_utils.get_lidar_closest_point(scan, LEFT45_WINDOW)
    _, right45Dist = rc_utils.get_lidar_closest_point(scan, RIGHT45_WINDOW)

    if left45Dist > right45Dist:
        angle = rc_utils.clamp(right45Dist - left45Dist + 5, -1, 0)
    elif right45Dist > left45Dist:
        angle = rc_utils.clamp(right45Dist - left45Dist - 5, 0, 1)
    elif leftDist > rightDist:
        angle = rc_utils.clamp(rightDist - leftDist + 1, -1, 0)
    elif rightDist > leftDist:
        angle = rc_utils.clamp(rightDist - leftDist - 1, 0, 1)

    speed = rc_utils.clamp(1.25 - angle, -1, 1) if hax < 23.5 or 31 < hax < 35 else .5 if hax < 55 else rc_utils.clamp(1.1 - angle, -1, 1)
    speed = .5 if 23.5 < hax < 31 else rc_utils.clamp(1.1 - angle, -1, 1) if 55 < hax else rc_utils.clamp(1.25 - angle, -1, 1)

    rc.drive.set_speed_angle(speed, angle)


########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update, None)
    rc.go()
