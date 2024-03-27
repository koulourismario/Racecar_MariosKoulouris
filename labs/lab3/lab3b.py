"""
Copyright MIT and Harvey Mudd College
MIT License
Summer 2020

Lab 3B - Depth Camera Cone Parking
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
global contour_center
global MIN_CONTOUR_AREA 
global ORANGE
global kernel_size 
global depth_image
global stoping 
global speed
global stoped


########################################################################################
# Functions
########################################################################################


def start():
    """
    This function is run once every time the start button is pressed
    """
    global depth_image
    global contour_center
    global ORANGE 
    global MIN_CONTOUR_AREA
    global kernel_size
    global stoping
    global speed
    global stoped

    stoped = False
    speed = 0
    stoping = False
    depth_image = None
    MIN_CONTOUR_AREA = 30
    contour_center = None
    ORANGE = ((10, 100, 100), (20, 255, 255))
    kernel_size = 5
    # Have the car begin at a stop
    rc.drive.stop()

    # Print start message
    print(">> Lab 3B - Depth Camera Cone Parking")

def update():
    """
    After start() is run, this function is run every frame until the back button
    is pressed
    """
    global depth_image
    global contour_center
    global ORANGE
    global stoping
    global speed
    global stoped

    rt = rc.controller.get_trigger(rc.controller.Trigger.RIGHT)
    lt = rc.controller.get_trigger(rc.controller.Trigger.LEFT)

    if not stoping and not stoped:
        speed = rt-lt
    # TODO: Park the car 30 cm away from the closest orange cone.


    kernel_size = 5

    image = rc.camera.get_color_image()
    depth_image = rc.camera.get_depth_image()

    depth_image=cv.GaussianBlur(depth_image,(kernel_size,kernel_size),0)
    if image is None:
        contour_center = None
    else:
        # Find all of the orange contours
        contours = rc_utils.find_contours(image, ORANGE[0], ORANGE[1])

        # Select the largest contour
        contour = rc_utils.get_largest_contour(contours, MIN_CONTOUR_AREA)

        if contour is not None:
            # Calculate contour information
            contour_center = rc_utils.get_contour_center(contour)


        else:
            contour_center = None
        rc_utils.draw_circle(image,contour_center)
        rc.display.show_depth_image(image)
    # Use both color and depth information to handle cones of multiple sizes.
    # You may wish to copy some of your code from lab2b.py
    angle= rc_utils.remap_range(contour_center[1],0,640,-1,1)
    distance=rc_utils.get_pixel_average_distance(depth_image,contour_center,kernel_size)
    

    if distance > 31 and distance <= 70:
        stoping = True
        speed = 0.3
        rc.drive.set_speed_angle(speed,angle)
    elif distance > 50:
        speed = 1
        rc.drive.set_speed_angle(speed,angle)
    elif distance < 29:
        stoping = True
        speed = -0.3
        rc.drive.set_speed_angle(speed,angle)
    elif distance > 29 and distance < 31:
        stoped = True
        speed = 0
        angle = 0 
        rc.drive.set_speed_angle(speed,angle)
########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update, None)
    rc.go()
