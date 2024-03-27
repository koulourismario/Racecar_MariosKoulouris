"""
Copyright MIT and Harvey Mudd College
MIT License
Fall 2020

Final Challenge - Time Trial
"""

########################################################################################
# Imports
########################################################################################

import sys
import cv2 as cv
import numpy as np
from enum import IntEnum

sys.path.insert(0, "../../library")
import racecar_core
import racecar_utils as rc_utils

########################################################################################
# Global variables
########################################################################################

rc = racecar_core.create_racecar()

# Add any global variables here
class State(IntEnum):
    lineFollowing = 0
    laneFollowing = 1
    coneSlaloming = 2
    wallFollowing = 3

# TODO: class coneSlalomingStates(IntEnum):


potentialColors = [
    #((110, 59, 50), (165, 255, 255), "purple"),
    ((130, 100, 100), (165, 255, 255), "purple"),
    #((10, 50, 50), (20, 255, 255), "orange"),
    ((10, 100, 100), (20, 255, 255), "orange"),
    ((170, 50, 50), (10, 255, 255), "red"),
    ((40, 50, 50), (80, 255, 255), "green"),
    ((100, 150, 50), (110, 255, 255), "blue")
]

CROP_FLOOR = ((300, 0), (rc.camera.get_height(), rc.camera.get_width()))

#PURPLE = ((110, 59, 50), (165, 255, 255))
PURPLE = ((130, 150, 150), (140, 255, 255))
#ORANGE = ((10, 50, 50), (20, 255, 255))
ORANGE = ((10, 100, 100), (20, 255, 255))
RED = ((170, 50, 50), (10, 255, 255))
GREEN = ((35, 50, 50), (80, 255, 255))
BLUE = ((100, 150, 50), (110, 255, 255))

# Necessary
speed = 0
angle = 0
curState = None

# Line Following
priorityColor = None
priorityColor2 = None

# Lane Following
laneColor = None
switchLane = None
angleP = None
angleO = None
largestContourO = None
largestContourOSize = 0
secondLargestContourO = None
secondLargestContourOSize = 0
largestContourP = None
largestContourPSize = 0
secondLargestContourP = None
secondLargestContourPSize = 0
### HAX - VERY IMPORTANT ###
hax = 0
### HAX - VERY IMPORTANT - END ###
curLaneColor = None



########################################################################################
# Functions
########################################################################################

def followLine():

    print("FOLLOW LINE")

    global speed
    global angle
    global priorityColor

    rc.drive.set_max_speed(0.4)

    colorImg = rc.camera.get_color_image()

    if colorImg is None:
        contourCenter = None
    else:
        colorImg = rc_utils.crop(colorImg, CROP_FLOOR[0], CROP_FLOOR[1])

        contourR = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, RED[0], RED[1]))
        contourG = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, GREEN[0], GREEN[1]))
        contourB = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, BLUE[0], BLUE[1]))

        if priorityColor == 'red' and contourR is not None:
            contour = contourR
        elif priorityColor == 'green' and contourG is not None:
            contour = contourG
        elif priorityColor == 'blue' and contourB is not None:
            contour = contourB
        else:
            contour = None

        if contour is not None:
            contourCenter = rc_utils.get_contour_center(contour)

            rc_utils.draw_contour(colorImg, contour)
            rc_utils.draw_circle(colorImg, contourCenter)
        else:
            contourCenter = None
        
        rc.display.show_color_image(colorImg)
        
        if contourCenter is not None:
            angle = rc_utils.remap_range(contourCenter[1], 0, 640, -1, 1, True)
        
        if angle > 0:
            speed = rc_utils.clamp(1 - angle, -1, 1)
        else:
            speed = rc_utils.clamp(1 + angle, -1, 1)

def followLane():

    print("FOLLOW LANE")
    rc.drive.set_max_speed(0.35)

    global speed
    global angle
    global laneColor
    global switchLane
    global largestContourO
    global largestContourOSize
    global secondLargestContourO
    global secondLargestContourOSize
    global largestContourP
    global largestContourPSize
    global secondLargestContourP
    global secondLargestContourPSize
    global angleP
    global angleO
    global curLaneColor

    print("curLaneColor:", curLaneColor)

    colorImg = rc.camera.get_color_image()

    contourCenterP1 = None
    contourCenterP2 = None
    contourCenterO1 = None
    contourCenterO2 = None

    contourCenterP = None
    contourCenterO = None

    contourSizeP = None
    contourSizeO = None

    if colorImg is None:
        contourCenter = None
    else:
        colorImg = rc_utils.crop(colorImg, CROP_FLOOR[0], CROP_FLOOR[1])

        contoursP = rc_utils.find_contours(colorImg, PURPLE[0], PURPLE[1])
        contoursO = rc_utils.find_contours(colorImg, ORANGE[0], ORANGE[1])

        ### IF THERE IS A PURPLE LANE, FIND THE 2 PURPLE LINES, FIND THEIR CENTER, AND FOLLOW IT ###
        if contoursP is not None and len(contoursP) >= 2:
            print("PURPLE")

            largestContourP = None
            largestContourPSize = 0
            secondLargestContourP = None
            secondLargestContourPSize = 0


            ### FIND THE 2 LINES ###
            for i in range(len(contoursP)):
                if rc_utils.get_contour_area(contoursP[i]) > largestContourPSize:
                    secondLargestContourP = largestContourP
                    secondLargestContourPSize = largestContourPSize
                    largestContourP = contoursP[i]
                    largestContourPSize = rc_utils.get_contour_area(contoursP[i])
            ### FIND THE 2 LINES - END ###


            contourCenterP1 = rc_utils.get_contour_center(largestContourP)
            contourCenterP2 = rc_utils.get_contour_center(secondLargestContourP)
            print("First Purple Contour Center:", contourCenterP1, "Second Purple Contour Center:", contourCenterP2)
            

            ### FIND THE CENTER OF THE 2 LINES ###
            if contourCenterP1 is not None and contourCenterP2 is not None and not (None in contourCenterP1) and not (None in contourCenterP2):
                contourCenterP = ((contourCenterP1[0] + contourCenterP2[0]) / 2, (contourCenterP1[1] + contourCenterP2[1]) / 2)
                print("Purple Contour Center:", contourCenterP)

                # Draw the center of the lanes
                rc_utils.draw_circle(colorImg, contourCenterP1)
                rc_utils.draw_circle(colorImg, contourCenterP2)
                #rc_utils.draw_circle(colorImg, contourCenterP)
            else:
                contourCenterP = None
            ### FIND THE CENTER OF THE 2 LINES - END ###


            rc.display.show_color_image(colorImg)

            ### CALCULATE THE ANGLE BASED ON THE CENTER OF THE 2 LINES ###
            if contourCenterP is not None:
                angleP = rc_utils.remap_range(contourCenterP[1], 0, 640, -1, 1, True)
                print("Angle P:", angleP)
            ### CALCULATE THE ANGLE BASED ON THE CENTER OF THE 2 LINES - END ###

        ### IF THERE IS A ORANGE LANE, FIND THE 2 PURPLE LINES, FIND THEIR CENTER, AND FOLLOW IT ###
        if contoursO is not None and len(contoursO) >= 2:
            print("ORANGE")

            largestContourO = None
            largestContourOSize = 0
            secondLargestContourO = None
            secondLargestContourOSize = 0


            ### FIND THE 2 LINES ###
            for i in range(len(contoursO)):
                if rc_utils.get_contour_area(contoursO[i]) > largestContourOSize:
                    secondLargestContourO = largestContourO
                    secondLargestContourOSize = largestContourOSize
                    largestContourO = contoursO[i]
                    largestContourOSize = rc_utils.get_contour_area(contoursO[i])
            ### FIND THE 2 LINES - END ###

                
            contourCenterO1 = rc_utils.get_contour_center(largestContourO)
            contourCenterO2 = rc_utils.get_contour_center(secondLargestContourO)
            print("First Orange Contour Center:", contourCenterO1, "Second Orange Contour Center:", contourCenterO2)


            ### FIND THE CENTER OF THE 2 LINES ###
            if contourCenterO1 is not None and contourCenterO2 is not None and not (None in contourCenterO1) and not (None in contourCenterO2):
                contourCenterO = ((contourCenterO1[0] + contourCenterO2[0]) / 2, (contourCenterO1[1] + contourCenterO2[1]) / 2)
                print("Orange Contour Center:", contourCenterO)
                
                # Draw the center of the lanes
                rc_utils.draw_circle(colorImg, contourCenterO1)
                rc_utils.draw_circle(colorImg, contourCenterO2)
                #rc_utils.draw_circle(colorImg, contourCenterO)
            else:
                contourCenterO = None
            ### FIND THE CENTER OF THE 2 LINES - END ###

            rc.display.show_color_image(colorImg)


            ### CALCULATE THE ANGLE BASED ON THE CENTER OF THE 2 LINES ###
            if contourCenterO is not None:
                angleO = rc_utils.remap_range(contourCenterO[1], 0, 640, -1, 1, True)
                print("Angle O:", angleO)
            ### CALCULATE THE ANGLE BASED ON THE CENTER OF THE 2 LINES - END ###

    ### ANGLE ###
    if switchLane == None:
        print("Largest Purple Contour Size:", largestContourPSize, "Largest Orange Contour Size:", largestContourOSize)
        if laneColor == "purple":
            if largestContourPSize >= largestContourOSize+800 and angleP is not None:
                curLaneColor = "purple"
                angle = angleP
            elif largestContourPSize < largestContourOSize+800 and angleO is not None:
                curLaneColor = "orange"
                angle = angleO
        else:
            if largestContourPSize+800 >= largestContourOSize and angleP is not None:
                curLaneColor = "purple"
                angle = angleP
            elif largestContourPSize+800 < largestContourOSize and angleO is not None:
                curLaneColor = "orange"
                angle = angleO
    else:
        # Angle when the car is switching lanes
        if switchLane == "left":
            angle = -0.15
        else:
            angle = 0.15

    ### SPEED ###
    if angle > 0:
        speed = rc_utils.clamp(1 - angle, -1, 1)
    else:
        speed = rc_utils.clamp(1 + angle, -1, 1)
    ### SPEED - END ###

    if switchLane == None and curLaneColor != laneColor:
        if angle > 0:
            angle = 0.9
            speed = 0.75
        elif angle < -0.15:
            angle = -0.9
            speed = 0.75
    ### ANGLE - END ###

    #if curLaneColor == laneColor:
    #    speed = rc_utils.clamp(1 - angle, -1, 1)
    #else:
    #    # Limiting the range => limiting the maximum speed
    #    speed = rc_utils.clamp(1 - angle, -0.35, 0.35)


    print("ANGLE:", angle)
    print("SPEED:", speed)

def slalomCones():
    print("SLALOM CONES")

def followWalls():
    print("FOLLOW WALLS")

def start():
    """
    This function is run once every time the start button is pressed
    """
    global speed
    global angle

    speed = 0
    angle = 0

    # Have the car begin at a stop
    rc.drive.stop()

    # Print start message
    print(">> Final Challenge - Time Trial")


def update():
    """
    After start() is run, this function is run every frame until the back button
    is pressed
    """
    global speed
    global angle
    global curState
    global priorityColor
    global priorityColor2
    global laneColor
    global switchLane
    global hax

    if curState == State.lineFollowing:
        followLine()
    elif curState == State.laneFollowing:
        followLane()
    elif curState == State.coneSlaloming:
        slalomCones()
    elif curState == State.wallFollowing:
        followWalls()
        
    image = rc.camera.get_color_image()
    depthImg = rc.camera.get_depth_image()
    markers = rc_utils.get_ar_markers(image)

    # If the car should switch lane, this will change when it looks for AR Markers
    switchLane = None

    for marker in markers:
        marker.detect_colors(image, potentialColors)

        print(marker)

        mkId = marker.get_id()
        mkColor = marker.get_color()
        mkCorners = marker.get_corners()
        mkOrientation = marker.get_orientation()

        # Marker indicating the start of Line Following
        if mkId == 0 and mkOrientation == rc_utils.Orientation.LEFT:
            if priorityColor is None:
                priorityColor = mkColor
            curState = State.lineFollowing

        # Marker indicating which color is NOT the second priorityColor
        if mkId == 0 and mkOrientation == rc_utils.Orientation.RIGHT:
            if {mkColor, priorityColor} == {"blue", "red"}:
                priorityColor2 = "green"
            if {mkColor, priorityColor} == {"green", "red"}:
                priorityColor2 = "blue"
            if {mkColor, priorityColor} == {"blue", "green"}:
                priorityColor2 = "red"

        # Marker indicating the start of Lane Following
        elif mkId == 1 and mkOrientation == rc_utils.Orientation.UP:
            # Change priority color
            # The line changes color when the car can see this AR Marker
            priorityColor = priorityColor2

            # When the car is close enough to the marker it starts Lane Following
            if depthImg[mkCorners[0][0]][mkCorners[0][1]] < 200:
                laneColor = mkColor
                curState = State.laneFollowing 
        
        # Marker indicating to switch lane
        elif mkId == 199 and depthImg[mkCorners[0][0]][mkCorners[0][1]] < 180:
            # Count how many seconds have passed after starting to switch lane
            hax = 0
            if mkOrientation == rc_utils.Orientation.LEFT:
                switchLane = 'left'
            else:
                switchLane = 'right'
        
        # Marker indicating to start Cone Slaloming
        elif mkId == 2:
            #if depthImg[mkCorners[0][0]][mkCorners[0][1]] < 220 and depthImg[mkCorners[0][0]][mkCorners[0][1]] > 1:
            #    curPart = State.coneSlaloming
            curPart = State.coneSlaloming

        # Marker indicating to start Wall Following
        elif mkId == 3 and mkOrientation == rc_utils.Orientation.UP:
            if depthImg[mkCorners[0][0]][mkCorners[0][1]] < 90:
                curPart = State.wallFollowing

    # If the car is switching lane, start counting
    if switchLane is not None:
        hax += rc.get_delta_time()

        if hax > 1:
            switchLane = None
    
    # Make the car move
    rc.drive.set_speed_angle(speed, angle)

########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update, None)
    rc.go()

