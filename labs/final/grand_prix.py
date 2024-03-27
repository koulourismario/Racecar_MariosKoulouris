"""
Copyright MIT and Harvey Mudd College
MIT License
Fall 2020

Final Challenge - Grand Prix
"""

########################################################################################
# Imports
########################################################################################

import sys
import cv2 as cv
import numpy as np
import enum

sys.path.insert(0, "../../library")
import racecar_core
import racecar_utils as rc_utils

########################################################################################
# Global variables
########################################################################################

rc = racecar_core.create_racecar()
speed = 0.0
angle = 0.0
contour_center = None
contour_area = 0
color_image = None
cropped_image = None
depth_image = None
ar_markers = None
flag = False
marker = None

PURPLE = ((130, 150, 150), (140, 255, 255))
ORANGE = ((10, 150, 150), (20, 255, 255))
RED = ((170, 150, 150), (10, 255, 255))
GREEN = ((55, 150, 150), (65, 255, 255))
BLUE = ((100, 100, 100), (110, 255, 255))

potentialColors = [
    ((130, 150, 150), (140, 255, 255), "purple"),
    ((10, 50, 50), (20, 255, 255), "orange"),
    ((170, 50, 50), (10, 255, 255), "red"),
    ((40, 50, 50), (80, 255, 255), "green"),
    ((100, 150, 50), (110, 255, 255), "blue")
]

CONE_RED = ((165, 0, 0),(179, 255, 255))
CONE_BLUE = ((100, 175, 200), (130, 255, 255))

CROP_FLOOR = ((360, 0), (rc.camera.get_height(), rc.camera.get_width()))
LEFT45_WINDOW = (305, 325)
RIGHT45_WINDOW = (35, 55)
TURN_ANGLE = 4.9

CAMERA_HEIGHT = rc.camera.get_height()
CAMERA_WIDTH = rc.camera.get_width()
CAMERA_HEIGHTd2 = CAMERA_HEIGHT >> 1
CAMERA_WIDTHd2 = CAMERA_WIDTH >> 1

CROP_FLOOR_LINE = ((300, 0), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_RIGHT = ((300, CAMERA_WIDTHd2), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_LEFT = ((300, 0), (CAMERA_HEIGHT, CAMERA_WIDTHd2))

#CONE SLALOMING
MIN_CONTOUR_AREA = 800
#Distance threshold before turning
DIST = 80
# Cone recovery
RECOVER_BLUE = False
RECOVER_RED = False
#Speed constants
APPROACH_SPEED = 1
TURN_SPEED = 0.65
#Angle constants
#RECOVER_ANGLE = 0.95
RECOVER_ANGLE = 1
TURN_ANGLE =  1
### HAX2,3 - VERY IMPORTANT - START ###
hax2 = 0
hax3 = 0

class State(enum.IntEnum):
    LineFollowing = 0
    WallFollowing = 1
    LaneFollowing = 2
    ArMarkers = 3
    Elevator = 4
    ConeSlaloming = 5
    TrainEvading = 6
    TileAvoiding = 7
    LaneFollowingAccelerated = 9

class Mode(enum.IntEnum):
    Normal = 0
    Left = 1
    Right = 2

class coneSlalomingStates(enum.IntEnum):
    search  = 0
    approachRed = 1
    approachBlue = 2
    turnRed = 3
    turnBlue = 4  

curConeSlalomingState: coneSlalomingStates = coneSlalomingStates.search 

cur_state = State.LineFollowing
cur_mode = Mode.Normal

laneColor = None
curLaneColor = None

changeLaneCoutner = 0

hax1 = 0
_angle = 0

firstTurn = False

########################################################################################
# Functions
########################################################################################

# Done
def lineFollowing():
    global speed
    global angle

    if contour_center is not None:
        angle = rc_utils.remap_range(contour_center[1], 0, rc.camera.get_width(), -1, 1)

    speed = 1
# Done
def wallFollowing():
    global speed
    global angle
    global LEFT45_WINDOW
    global RIGHT45_WINDOW

    scan = rc.lidar.get_samples()
    _, left45Dist = rc_utils.get_lidar_closest_point(scan, LEFT45_WINDOW)
    _, right45Dist = rc_utils.get_lidar_closest_point(scan, RIGHT45_WINDOW)

    if left45Dist > right45Dist:
        angle = rc_utils.clamp(right45Dist - left45Dist + 5, -1, 0)
    else:
        angle = rc_utils.clamp(right45Dist - left45Dist - 5, 0, 1)

    speed = rc_utils.clamp(1.25 - angle, -1, 1)
# Done
def detectContours(colorImg):
    global laneColor

    if colorImg is None:
        print("**COLOR IMAGE IS NONE**")
    else:
        contourP = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, PURPLE[0], PURPLE[1]))
        contourO = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, ORANGE[0], ORANGE[1]))

        if contourP is not None:
            contourSizeP = rc_utils.get_contour_area(contourP)
        else:
            contourSizeP = None
        if contourO is not None:
            contourSizeO = rc_utils.get_contour_area(contourO)
        else:
            contourSizeO = None

        if contourSizeP is not None and contourSizeO is not None:
            if laneColor == "purple":
                return (rc_utils.get_contour_center(contourP), rc_utils.get_contour_center(contourO), contourSizeP > contourSizeO+200)
            else:
                return (rc_utils.get_contour_center(contourP), rc_utils.get_contour_center(contourO), contourSizeP+200 > contourSizeO)
        elif contourSizeP is None:
            return (None, rc_utils.get_contour_center(contourO), False)
        elif contourSizeO is None:
            return (rc_utils.get_contour_center(contourP), None, True)
        else:
            print("**CONTOUR IS NONE**")
            return (None, None, None)
# Done
def detectContours2(colorImg):
    global laneColor

    if colorImg is None:
        print("**COLOR IMAGE IS NONE**")
    else:
        contour = rc_utils.get_largest_contour(rc_utils.find_contours(colorImg, BLUE[0], BLUE[1]))
        return contour
# Done
def laneFollowing():
    global speed
    global angle

    global speed
    global angle
    global laneColor
    global curLaneColor
    global changeLaneCoutner
    global hax1
    global _angle
    global firstTurn

    speed = 1

    image = rc.camera.get_color_image()

    colorImg1 = rc_utils.crop(image, CROP_RIGHT[0], CROP_RIGHT[1])
    colorImg2 = rc_utils.crop(image, CROP_LEFT[0], CROP_LEFT[1])
    colorImg3 = rc_utils.crop(image, CROP_FLOOR_LINE[0], CROP_FLOOR_LINE[1])
    (contourCenterP1, contourCenterO1, contourPBiggerThanContourO1) = detectContours(colorImg1) #right
    (contourCenterP2, contourCenterO2, contourPBiggerThanContourO2) = detectContours(colorImg2) #left

    if curLaneColor == None:
        curLaneColor = laneColor

    # If the lane that the car is following (or should follow) is purple
    if curLaneColor == "purple":
        # If there are 2 purple lines detected
        if contourCenterP1 is not None and contourCenterP2 is not None and not (None in contourCenterP1) and not (None in contourCenterP2):
            # The angles for the 2 images (The color image is cut in half)
            angle1 = rc_utils.remap_range(contourCenterP1[1], 0, CAMERA_WIDTHd2, -1, 1)
            angle2 = rc_utils.remap_range(contourCenterP2[1], 0, CAMERA_WIDTHd2, -1, 1)

            rc_utils.draw_circle(colorImg3, (contourCenterP1[0], contourCenterP1[1]+(CAMERA_WIDTH//2)))
            rc_utils.draw_circle(colorImg3, contourCenterP2)

            rc.display.show_color_image(colorImg3)

            angle = rc_utils.clamp(angle1 + angle2, -1, 1)
            #speed = rc_utils.clamp(1 - 0.5*abs(angle), -1, 1)

        # If 2 purple lines are not detected
        elif (contourCenterP1 is None or (None in contourCenterP1)) or (contourCenterP2 is None or (None in contourCenterP2)):
            #print("Less than 2 purple lines detected")
            # If atleast 1 orange line is detected, make the car follow the oragne lane
            if (contourCenterO1 is not None and not (None in contourCenterO1)) or (contourCenterO2 is not None and not (None in contourCenterO2)):
                changeLaneCoutner += 1
                curLaneColor = "orange"
            
    # If the lane that the car is following (or should follow) is orange
    elif curLaneColor == "orange":
        # If there are 2 orange lines detected
        if contourCenterO1 is not None and contourCenterO2 is not None and not (None in contourCenterO1) and not (None in contourCenterO2):
            angle1 = rc_utils.remap_range(contourCenterO1[1], 0, CAMERA_WIDTHd2, -1, 1)
            angle2 = rc_utils.remap_range(contourCenterO2[1], 0, CAMERA_WIDTHd2, -1, 1)

            rc_utils.draw_circle(colorImg3, (contourCenterO1[0], contourCenterO1[1]+(CAMERA_WIDTH//2)))
            rc_utils.draw_circle(colorImg3, contourCenterO2)

            rc.display.show_color_image(colorImg3)
            
            angle = rc_utils.clamp(angle1 + angle2, -1, 1)
            #speed = rc_utils.clamp(1 - 0.5*abs(angle), -1, 1)
    
        # If 2 orange lines are not detected
        elif (contourCenterO1 is None or (None in contourCenterO1)) or (contourCenterO2 is None or (None in contourCenterO2)):
            #print("Less than 2 orange lines detected")
            # If atleast 1 purple line is detected, make the car follow the purple lane
            if (contourCenterP1 is not None and not (None in contourCenterP1)) or (contourCenterP2 is not None and not (None in contourCenterP2)):
                changeLaneCoutner += 1
                curLaneColor = "purple"

    if curLaneColor != laneColor:
        if changeLaneCoutner == 1:
            _angle = 0.9
        if changeLaneCoutner != 1:
            _angle = -0.9

    if _angle:
        hax1 += rc.get_delta_time()
        if not firstTurn:
            if hax1 < 0.25:
                pass
            elif hax1 < 1.6:
                angle = _angle
            else:
                hax1 = 0
                _angle = 0
                firstTurn = True
        else:
            if hax1 < 1.15:
                pass
            elif hax1 < 2.15:
                angle = _angle
            else:
                hax1 = 0
                _angle = 0
#IN PROGRESS
def arMarkers():
    global speed
    global angle 
    global ar_markers
    
    #if ar_markers:

def elevator():
    global speed
    global angle
    global ar_markers

    if ar_markers:
        marker = ar_markers[0]
        corners = marker.get_corners()
        ar_center = ((corners[0][0] + corners[2][0]) >> 1, (corners[0][1] + corners[2][1]) >> 1)
        if depth_image[ar_center[0]][ar_center[1]] < 300:
            ar_markers[0].detect_colors(color_image, potentialColors)
            id = marker.get_id()
            ar_color = marker.get_color()
            if id == 3:
                if ar_color == "blue" or ar_color == "orange":
                    # Move forward
                    speed = 1
                    rc.drive.set_max_speed(1)
                    angle = rc_utils.remap_range(ar_center[1], 0, CAMERA_WIDTH, -1, 1)
                elif ar_color == "red":
                    # Stop
                    speed = 0

def coneSlaloming():
    global angle, speed, RECOVER_BLUE, RECOVER_RED
    global curConeSlalomingState, hax2, hax3
    global DIST, RED, BLUE, MIN_CONTOUR_AREA
    global color_image
    global depth_image  
    global extremeCounter, isInExtreme

    image= color_image
    depthImg=depth_image
    #rc.drive.set_max_speed(0.25)  
    redContour = rc_utils.get_largest_contour(rc_utils.find_contours(image, CONE_RED[0], CONE_RED[1]), MIN_CONTOUR_AREA)
    blueContour = rc_utils.get_largest_contour(rc_utils.find_contours(image, CONE_BLUE[0], CONE_BLUE[1]), MIN_CONTOUR_AREA)

    redCenter = rc_utils.get_contour_center(redContour) if redContour is not None else None
    blueCenter = rc_utils.get_contour_center(blueContour) if blueContour is not None else None
    
    redDepth = depthImg[redCenter[0]][redCenter[1]] if redContour is not None else 0.0
    blueDepth = depthImg[blueCenter[0]][blueCenter[1]] if blueContour is not None else 0.0

    # If the car sees the white ramp, switch state to findGate
    if hax3 < 10:
        hax3 += rc.get_delta_time()
    else:
        centerRow = image[CAMERA_WIDTHd2]
        for i in range(0, CAMERA_WIDTH):
            if centerRow[i][0] > 214 and centerRow[i][1] > 195 and centerRow[i][2] > 175 and depthImg[CAMERA_WIDTHd2][i] < 300:
                curConeSlalomingState = coneSlalomingStates.gate

    # Slalom cones

    if curConeSlalomingState == coneSlalomingStates.search:
        angle = -0.5
        if RECOVER_RED: 
            angle = -RECOVER_ANGLE
        elif RECOVER_BLUE:
            angle = RECOVER_ANGLE
        if redDepth < blueDepth and redDepth!=0:
            curConeSlalomingState = coneSlalomingStates.approachRed
        elif blueDepth < redDepth and blueDepth!=0:
            curConeSlalomingState  = coneSlalomingStates.approachBlue
        elif redDepth != 0:
            curConeSlalomingState = coneSlalomingStates.approachRed
        elif blueDepth !=0:
            curConeSlalomingState = coneSlalomingStates.approachBlue  
    elif curConeSlalomingState == coneSlalomingStates.approachRed:
        if RECOVER_BLUE: RECOVER_BLUE = False
        if redDepth == 0.0: 
            curConeSlalomingState = coneSlalomingStates.search
        elif redDepth < DIST: 
            curConeSlalomingState = coneSlalomingStates.turnRed  
        else:
            rc_utils.draw_circle(image,redCenter)
            angle = rc_utils.remap_range(redCenter[1], 0, CAMERA_WIDTH, -1,1, True) 
    elif curConeSlalomingState == coneSlalomingStates.approachBlue:
        if RECOVER_RED: RECOVER_RED = False
        if blueDepth == 0.0: 
            curConeSlalomingState = coneSlalomingStates.search
        elif blueDepth < DIST: 
            curConeSlalomingState = coneSlalomingStates.turnBlue
        else:
            rc_utils.draw_circle(image, blueCenter)
            angle = rc_utils.remap_range(blueCenter[1], 0, CAMERA_WIDTH, -1,1,True) 
    elif curConeSlalomingState == coneSlalomingStates.turnRed:
        hax2 += rc.get_delta_time()
        if hax2 < 0.85:
            # angle = rc_utils.remap_range(redDepth,150,0,0,1, True)
            angle = TURN_ANGLE
        elif hax2 < 1: 
            angle = 0
        else:
            hax2 = 0
            RECOVER_RED = True
            curConeSlalomingState = coneSlalomingStates.search
    elif curConeSlalomingState == coneSlalomingStates.turnBlue:
        hax2 += rc.get_delta_time()
        if hax2 < 0.85:
            # angle = rc_utils.remap_range(blueDepth,150,0,0,-1, True)
            angle = -TURN_ANGLE
        elif hax2 < 1: 
            angle = 0
        else:
            hax2 = 0
            RECOVER_BLUE = True
            curConeSlalomingState = coneSlalomingStates.search
    if curConeSlalomingState == (coneSlalomingStates.approachBlue or coneSlalomingStates.approachRed or coneSlalomingStates.search):
        speed = APPROACH_SPEED
    else:
        speed = TURN_SPEED

    rc.display.show_color_image(image)

def trainEvading():
    global speed
    global angle
    
    print("TRAIN EVADING")
    speed = angle = 0

def tileAvoiding():
    global speed
    global angle
    
    print("TILE AVOIDING")
    speed = angle = 0

def laneFollowingAccelerated():
    global speed
    global angle

    speed = 1

    image = rc.camera.get_color_image()

    colorImg1 = rc_utils.crop(image, CROP_RIGHT[0], CROP_RIGHT[1])
    colorImg2 = rc_utils.crop(image, CROP_LEFT[0], CROP_LEFT[1])
    colorImg3 = rc_utils.crop(image, CROP_FLOOR_LINE[0], CROP_FLOOR_LINE[1])
    contourCenter1 = detectContours(colorImg1) #right
    contourCenter2 = detectContours(colorImg2) #left

        # If there are 2 purple lines detected
    if contourCenter1 is not None and contourCenter2 is not None and not (None in contourCenter1) and not (None in contourCenter2):
        # The angles for the 2 images (The color image is cut in half)
        angle1 = rc_utils.remap_range(contourCenter1[1], 0, CAMERA_WIDTHd2, -1, 1)
        angle2 = rc_utils.remap_range(contourCenter1[1], 0, CAMERA_WIDTHd2, -1, 1)

        rc_utils.draw_circle(colorImg3, (contourCenter1[0], contourCenter1[1]+(CAMERA_WIDTH//2)))
        rc_utils.draw_circle(colorImg3, contourCenter2)

        rc.display.show_color_image(colorImg3)

        angle = rc_utils.clamp(angle1 + angle2, -1, 1)
        #speed = rc_utils.clamp(1 - 0.5*abs(angle), -1, 1)

# Done
def update_contour():
    """
    Finds contours in the current color image and uses them to update contour_center
    and contour_area
    """
    global contour_center
    global contour_area
    global cropped_image

    if cropped_image is None:
        contour_center = None
        contour_area = 0
    else:
        contour = rc_utils.get_largest_contour(rc_utils.find_contours(cropped_image, GREEN[0], GREEN[1]))
        if contour is not None:
                contour_center = rc_utils.get_contour_center(contour)
                contour_area = rc_utils.get_contour_area(contour)

                rc_utils.draw_contour(cropped_image, contour)
                rc_utils.draw_circle(cropped_image, contour_center)
        else:
            contour_center = None
            contour_area = 0
# Done
def start():
    global speed
    global angle
    global cur_state
    global cur_mode
    global color_image
    global cropped_image
    global depth_image
    global corner
    global timer
    global marker
    global flag

    cur_state = State.LineFollowing
    cur_mode = Mode.Normal
    speed = 0
    angle = 0
    color_image = None
    cropped_image = None
    depth_image = None
    marker = None
    timer = 0
    flag = False
    corner = None
    rc.drive.stop()

    print(">> Final Challenge - Grand Prix")
# Done
def update():
    global speed
    global angle
    global cur_state
    global color_image
    global cropped_image
    global depth_image
    global ar_markers
    global marker
    global corner
    global timer
    global flag
    global laneColor

    color_image = rc.camera.get_color_image()
    cropped_image = rc_utils.crop(color_image, CROP_FLOOR[0], CROP_FLOOR[1])
    depth_image = rc.camera.get_depth_image()
    ar_markers = rc_utils.get_ar_markers(color_image)

    update_contour()
    if cur_state == State.LineFollowing:
        rc.drive.set_max_speed(0.3)
        lineFollowing()
        if ar_markers:
            marker = ar_markers[0]
            corners = marker.get_corners()
            ar_center = ((corners[0][0] + corners[2][0]) >> 1, (corners[0][1] + corners[2][1]) >> 1)
            if depth_image[ar_center[0]][ar_center[1]] < 80:
                id = marker.get_id()
                if id == 0:
                    timer = 0
                    if flag:
                        #cur_state = State.ArMarkers
                        pass
                    else:
                        cur_state = State.WallFollowing
                        flag = True
                
                elif id == 1:
                    cur_state = State.LaneFollowing
                elif id == 3:
                    cur_state = State.Elevator
                elif id == 4:
                    cur_state = State.ConeSlaloming
                elif id == 5:
                    cur_state = State.TrainEvading
                elif id == 6:
                    cur_state = State.TileAvoiding
                elif id == 8:
                    cur_state = State.LaneFollowingAccelerated
            elif depth_image[ar_center[0]][ar_center[1]] < 300:
                id = marker.get_id()
                if id == 3:
                    cur_state = State.Elevator
    # Done
    elif cur_state == State.WallFollowing:
        rc.drive.set_max_speed(0.35)
        timer += rc.get_delta_time()
        if timer > 1:
            if contour_center is None:
                wallFollowing()
            else:
                timer = 0
                cur_state = State.LineFollowing
        else:
            speed = 1
            angle = 0
    elif cur_state == State.ArMarkers:
        #rc.drive.set_max_speed(0.25)
        #timer += rc.get_delta_time()
        #if timer > 1:
        #    if contour_center is None:
        #        arMarkers()
        #    else:
        #        timer = 0
        #        cur_state = State.LineFollowing
        #else:
        #    speed = 1
        #    angle = 0
        lineFollowing()
    # Done
    elif cur_state == State.LaneFollowing:
        rc.drive.set_max_speed(0.25)
        if ar_markers:
            ar_markers[0].detect_colors(color_image, potentialColors)
            laneColor = ar_markers[0].get_color()
        timer += rc.get_delta_time()
        if timer > 1:
            if contour_center is None:
                laneFollowing()
            elif timer > 4:
                timer = 0
                cur_state = State.LineFollowing
        else:
            speed = 1
            angle = 0
    elif cur_state == State.Elevator:
        rc.drive.set_max_speed(0.25)
        elevator()
        timer += rc.get_delta_time()
        if timer > 7:
            if contour_center is not None:
                timer = 0
                cur_state = State.LineFollowing
    elif cur_state == State.ConeSlaloming:
        rc.drive.set_max_speed(0.25)
        timer += rc.get_delta_time()
        if timer > 2:
            if contour_center is None:
                coneSlaloming()
            else:
                timer = 0
                cur_state = State.LineFollowing
        else:
            speed = 1
            angle = 0.25
        #lineFollowing()
        #rc.drive.set_max_speed(0.25)
        #cur_state = State.LineFollowing
    elif cur_state == State.TrainEvading:
        rc.drive.set_max_speed(0.25)
        #trainEvading()
        lineFollowing()
    elif cur_state == State.TileAvoiding:
        rc.drive.set_max_speed(0.25)
        #tileAvoiding()
        lineFollowing()
    # TODO: incomplete
    elif cur_state == State.LaneFollowingAccelerated:
        rc.drive.set_max_speed(0.4)
        timer += rc.get_delta_time()
        if contour_center is None or timer < 7:
            laneFollowingAccelerated()
        else:
            timer = 0
            cur_state = State.LineFollowing
        
    print(cur_state, timer)
    rc.drive.set_speed_angle(speed, angle)

########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update, None)
    rc.go()
