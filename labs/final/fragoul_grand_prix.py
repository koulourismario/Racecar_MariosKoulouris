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

CROP_FLOOR = ((200, 0), (rc.camera.get_height(), rc.camera.get_width()))
LEFT45_WINDOW = (305, 325)
RIGHT45_WINDOW = (35, 55)
TURN_ANGLE = 4.9

CAMERA_HEIGHT = rc.camera.get_height()
CAMERA_WIDTH = rc.camera.get_width()
CAMERA_HEIGHTd2 = CAMERA_HEIGHT >> 1
CAMERA_WIDTHd2 = CAMERA_WIDTH >> 1

CROP_FLOOR_LINE = ((300, 0), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_FLOOR_LANE_ACCEL = ((200, 0), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_RIGHT = ((300, CAMERA_WIDTHd2), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_LEFT = ((300, 0), (CAMERA_HEIGHT, CAMERA_WIDTHd2))
CROP_RIGHT_ACCELERATED = ((0, CAMERA_WIDTHd2), (CAMERA_HEIGHT, CAMERA_WIDTH))
CROP_LEFT_ACCELERATED = ((0, 0), (CAMERA_HEIGHT, CAMERA_WIDTHd2))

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

class LaneState(enum.IntEnum):
    FollowNormalLane = 0
    TurnExtreme = 1
    GoToSecondary = 2

cur_state = State.LineFollowing
cur_mode = Mode.Normal
cur_lane_state = LaneState.FollowNormalLane

laneColor = None
curLaneColor = None

change_lane_counter = 0

hax1 = 0
_angle = 0

firstTurn = False
override = False
turn_right = True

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

    return (contourP, contourO)


# Done NOT
"""
def laneFollowing():
    global speed
    global angle
    global laneColor
    global curLaneColor
    global changeLaneCoutner
    global hax1
    global _angle
    global firstTurn
    global override

    speed = 1

    image = rc.camera.get_color_image()

    colorImg1 = rc_utils.crop(image, CROP_RIGHT[0], CROP_RIGHT[1])
    colorImg2 = rc_utils.crop(image, CROP_LEFT[0], CROP_LEFT[1])
    colorImg3 = rc_utils.crop(image, CROP_FLOOR_LINE[0], CROP_FLOOR_LINE[1])
    (contourP, contourO) = detectContours(image)
    (contourP1, contourO1) = detectContours(colorImg1) # right
    (contourP2, contourO2) = detectContours(colorImg2) # left
    (contourCenterP1, contourCenterP2, contourCenterO1, contourCenterO2) = (rc_utils.get_contour_center(contourP1), rc_utils.get_contour_center(contourP2), rc_utils.get_contour_center(contourO1), rc_utils.get_contour_center(contourO2))

    if curLaneColor == None:
        curLaneColor = laneColor

    # If the lane that the car is following (or should follow) is purple
    if curLaneColor == "purple":
        # If there are 2 purple lines detected
        if contourCenterP1 is not None and contourCenterP2 is not None and not (None in contourCenterP1) and not (None in contourCenterP2):
            # The angles for the 2 images (The color image is cut in half)
            angle1 = rc_utils.remap_range(contourCenterP1[1], 0, CAMERA_WIDTHd2, -1, 1)
            angle2 = rc_utils.remap_range(contourCenterP2[1], 0, CAMERA_WIDTHd2, -1, 1)

            rc_utils.draw_circle(colorImg3, (contourCenterP1[0], contourCenterP1[1]+CAMERA_WIDTHd2))
            rc_utils.draw_circle(colorImg3, contourCenterP2)

            rc.display.show_color_image(colorImg3)

            angle = rc_utils.clamp(angle1 + angle2, -1, 1)

        # If 2 purple lines are not detected
        else:
            #print("Less than 2 purple lines detected")
            # If at least 1 orange line is detected, make the car follow the oragne lane
            if (contourCenterO1 is not None and not (None in contourCenterO1)) or (contourCenterO2 is not None and not (None in contourCenterO2)):
                changeLaneCoutner += 1
                curLaneColor = "orange"
                print("1 ORANGE")
                #override = True
            
    # If the lane that the car is following (or should follow) is orange
    elif curLaneColor == "orange":
        # If there are 2 orange lines detected
        if contourCenterO1 is not None and contourCenterO2 is not None and not (None in contourCenterO1) and not (None in contourCenterO2):
            angle1 = rc_utils.remap_range(contourCenterO1[1], 0, CAMERA_WIDTHd2, -1, 1)
            angle2 = rc_utils.remap_range(contourCenterO2[1], 0, CAMERA_WIDTHd2, -1, 1)

            rc_utils.draw_circle(colorImg3, (contourCenterO1[0], contourCenterO1[1]+CAMERA_WIDTHd2))
            rc_utils.draw_circle(colorImg3, contourCenterO2)

            rc.display.show_color_image(colorImg3)
            
            angle = rc_utils.clamp(angle1 + angle2, -1, 1)
    
        # If 2 orange lines are not detected
        else:
            #print("Less than 2 orange lines detected")
            # If at least 1 purple line is detected, make the car follow the purple lane
            if (contourCenterP1 is not None and not (None in contourCenterP1)) or (contourCenterP2 is not None and not (None in contourCenterP2)):
                changeLaneCoutner += 1
                curLaneColor = "purple"
                print("1 PURPLE")
                #override = True


    
    #override = override or curLaneColor != laneColor
        
    if override:
        #if contourCenterP1 and contourCenterP2 in same contour or ...O1 and ...O2 in same contour:
        #   angle = 1 if changeLaneCoutner == 1 else -1
        #else:
        #   override = False
        angle = .75 if 0 < changeLaneCoutner < 7 else -.75
        print("OVERRIDE")
        if contourP is not None and contourCenterP1 is not None and contourCenterP2 is not None and cv.pointPolygonTest(contourP, (contourCenterP1[1], contourCenterP1[0]), False) >= 0 and cv.pointPolygonTest(contourP, (contourCenterP2[1], contourCenterP2[0]), False) >= 0:
            print("SAME PURPLE CONTOUR")
        elif contourO is not None and contourCenterO1 is not None and contourCenterO2 is not None and cv.pointPolygonTest(contourO, (contourCenterO1[1], contourCenterO1[0]), False) >= 0 and cv.pointPolygonTest(contourO, (contourCenterO2[1], contourCenterO2[0]), False) >= 0:
            print("SAME ORANGE CONTOUR")
        else:
            override = False

    if contourP is not None and contourCenterP1 is not None:
        print(f"P, P1: {cv.pointPolygonTest(contourP, (contourCenterP1[1], contourCenterP1[0]), False)}")
    if contourP is not None and contourCenterP2 is not None:
        print(f"P, P2: {cv.pointPolygonTest(contourP, (contourCenterP2[1], contourCenterP2[0]), False)}")
    if contourO is not None and contourCenterO1 is not None:
        print(f"O, O1: {cv.pointPolygonTest(contourO, (contourCenterO1[1], contourCenterO1[0]), False)}")
    if contourO is not None and contourCenterO2 is not None:
        print(f"O, O2: {cv.pointPolygonTest(contourO, (contourCenterO2[1], contourCenterO2[0]), False)}")
    print(f"changeLaneCoutner: {changeLaneCoutner}")
    print(contourP)
    print(contourO)
"""

def laneFollowing():
    global speed, angle, curLaneColor, laneColor, change_lane_counter, cur_lane_state, turn_right, cur_state
    speed = .8

    color_image_lane = rc.camera.get_color_image()
    depth_image_lane = rc.camera.get_depth_image()
    contours_purple = rc_utils.find_contours(color_image_lane, PURPLE[0], PURPLE[1])
    contours_purple_list = []
    contours_orange = rc_utils.find_contours(color_image_lane, ORANGE[0], ORANGE[1])
    contours_orange_list = []

    for contour in contours_purple:
        if rc_utils.get_contour_area(contour) > 400:
            contours_purple_list.append(contour)
    
    for contour in contours_orange:
        if rc_utils.get_contour_area(contour) > 400:
            contours_orange_list.append(contour)
    
    contours_purple = tuple(contours_purple_list)
    contours_orange = tuple(contours_orange_list)

    def get_largest_contour_lane():
        global laneColor
        nonlocal contours_purple, contours_orange
        largest_contour = None

        if laneColor == "purple":
            largest_contour = rc_utils.get_largest_contour(contours_purple)
            if largest_contour is not None:
                contours_purple = tuple([x for x in contours_purple if (x.all() != largest_contour.all())])
                return rc_utils.get_contour_center(largest_contour)
            else:
                return None
        else:
            largest_contour = rc_utils.get_largest_contour(contours_orange)
            if largest_contour is not None:
                contours_orange = tuple([x for x in contours_orange if (x.all() != largest_contour.all())])
                return rc_utils.get_contour_center(largest_contour)
            else:
                return None
            
    def get_contour_centers(contours):
        return [rc_utils.get_contour_center(contour) for contour in contours]

    if cur_lane_state == LaneState.FollowNormalLane:
        largest_contour_center = get_largest_contour_lane()
        second_largest_contour_center = get_largest_contour_lane()
        if largest_contour_center is not None:
            if second_largest_contour_center is not None:
                mid_contour_center = ((largest_contour_center[0] + second_largest_contour_center[0])>>1, (largest_contour_center[1] + second_largest_contour_center[1])>>1)
                angle = rc_utils.remap_range(mid_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
            else:
                angle = rc_utils.remap_range(largest_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
        else:
            if second_largest_contour_center is not None:
                angle = rc_utils.remap_range(second_largest_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
        
        if laneColor == "purple" and contours_orange is not None:
            for contour in contours_orange:
                if contour is not None:
                    c_center = rc_utils.get_contour_center(contour)
                    if c_center is not None and depth_image_lane[c_center[0]][c_center[1]] < 50:
                        cur_lane_state = LaneState.TurnExtreme
        if laneColor == "orange" and contours_purple is not None:
            for contour in contours_purple:
                if contour is not None:
                    c_center = rc_utils.get_contour_center(contour)
                    if c_center is not None and depth_image_lane[c_center[0]][c_center[1]] < 50:
                        cur_lane_state = LaneState.TurnExtreme
        angle *= 1.2
    
    elif cur_lane_state == LaneState.TurnExtreme:
        if turn_right:
            angle = 1
        else:
            angle = -1

        there_are_close = False
        if laneColor == "purple" and contours_orange is not None:
            for contour in contours_orange:
                if contour is not None:
                    c_center = rc_utils.get_contour_center(contour)
                    if c_center is not None and depth_image_lane[c_center[0]][c_center[1]] < 50:
                        there_are_close = True
        if laneColor == "orange" and contours_purple is not None:
            for contour in contours_purple:
                if contour is not None:
                    c_center = rc_utils.get_contour_center(contour)
                    if c_center is not None and depth_image_lane[c_center[0]][c_center[1]] < 50:
                        there_are_close = True
        
        if turn_right and not there_are_close:
            cur_lane_state = LaneState.GoToSecondary
        if not turn_right:
            if (laneColor == "purple" and contours_orange is None or not len(contours_orange) or min([depth_image[c_center[0]][c_center[1]] for c_center in get_contour_centers(contours_orange)]) > 500) or \
                (laneColor == "orange" and contours_purple is None or not len(contours_purple) or min([depth_image[c_center[0]][c_center[1]] for c_center in get_contour_centers(contours_purple)]) > 500):
                contour_center_green = rc_utils.get_contour_center(rc_utils.get_largest_contour(rc_utils.find_contours(color_image_lane, GREEN[0], GREEN[1])))
                if contour_center_green is not None and contour_center_green != (None, None) and depth_image_lane[contour_center_green[0]][contour_center_green[1]] < 200:
                    angle = rc_utils.remap_range(contour_center_green[1], 0, CAMERA_WIDTH, -1, 1)
                    #if depth_image_lane[contour_center_green[0]][contour_center_green[1]] < 50:
                    #    cur_state = State.LineFollowing
                    cur_state = State.LineFollowing
    
    elif cur_lane_state == LaneState.GoToSecondary:
        turn_right = False
        if curLaneColor == "purple":
            largest_secondary_contour_center = rc_utils.get_contour_center(rc_utils.get_largest_contour(contours_orange))
        else:
            largest_secondary_contour_center = rc_utils.get_contour_center(rc_utils.get_largest_contour(contours_purple))
        if largest_secondary_contour_center is None or largest_secondary_contour_center == (None, None):
            #cur_lane_state = LaneState.TurnExtreme
            #turn_right = False
            pass
        else:
            angle = rc_utils.remap_range(largest_secondary_contour_center[1] + 200, 0, CAMERA_WIDTH, -1, 1, True)
            #if depth_image_lane[largest_secondary_contour_center[0]][largest_secondary_contour_center[1]] < 32 or (len(contours_orange) < 2 if laneColor == "purple" else len(contours_purple) < 2):
            if laneColor == "purple":
                if len(contours_orange) == 0:
                    angle = .25
                elif len(contours_orange) == 1:
                    c_center = rc_utils.get_contour_center(contours_orange[0])
                    if depth_image[c_center[0]][c_center[1]] < 50:
                        cur_lane_state = LaneState.TurnExtreme

            else:
                if len(contours_purple) == 0:
                    angle = .25
                elif len(contours_purple) == 1:
                    c_center = rc_utils.get_contour_center(contours_purple[0])
                    if depth_image[c_center[0]][c_center[1]] < 50:
                        cur_lane_state = LaneState.TurnExtreme
                                    
    
    print(cur_lane_state, angle)
    #print(len(contours_purple) if laneColor == "orange" else len(contours_orange))
    contours_green = rc_utils.find_contours(color_image_lane, GREEN[0], GREEN[1])
    for contour in contours_green:
        rc_utils.draw_contour(color_image_lane, contour)

    angle = rc_utils.clamp(angle, -1, 1)
    rc.display.show_color_image(color_image_lane)
    if len(contours_orange):
        print(f"min orange: {min([depth_image[c_center[0]][c_center[1]] for c_center in get_contour_centers(contours_orange)])}")
    if len(contours_purple):
        print(f"min purple: {min([depth_image[c_center[0]][c_center[1]] for c_center in get_contour_centers(contours_purple)])}")
                    


    """
    color_image_lane = rc.camera.get_color_image()
    color_image_left = rc_utils.crop(color_image_lane, CROP_LEFT)
    color_image_right = rc_utils.crop(color_image_lane, CROP_RIGHT)
    (purple_contour_left, orange_contour_left) = detectContours(color_image_left)
    (purple_contour_right, orange_contour_right) = detectContours(color_image_right)
    (purple_contour_left_center, purple_contour_right_center, orange_contour_left_center, orange_contour_right_center) = (rc_utils.get_contour_center(purple_contour_left), rc_utils.get_contour_center(purple_contour_right), rc_utils.get_contour_center(orange_contour_left), rc_utils.get_contour_center(orange_contour_right))

    if curLaneColor is None:
        curLaneColor = laneColor
    
    if curLaneColor == "purple":
        if purple_contour_left_center is not None and purple_contour_right_center is not None: # sees 2 purple contours
            rc_utils.draw_circle(color_image_lane, (purple_contour_right_center[0], purple_contour_right_center[1]+CAMERA_WIDTHd2))
            rc_utils.draw_circle(color_image_lane, purple_contour_left_center)
            rc.display.show_color_image(color_image_lane)
        elif orange_contour_left_center is not None or orange_contour_right_center is not None: # sees >=1 orange contours
            change_lane_counter += 1

    if curLaneColor == "orange":
        if orange_contour_left_center is not None and orange_contour_right_center is not None: # sees 2 orange contours
            rc_utils.draw_circle(color_image_lane, (orange_contour_right_center[0], orange_contour_right_center[1]+CAMERA_WIDTHd2))
            rc_utils.draw_circle(color_image_lane, orange_contour_left_center)
            rc.display.show_color_image(color_image_lane)
        elif purple_contour_left_center is not None or purple_contour_right_center is not None: # sees >=1 purple contours
            change_lane_counter += 1
    """

"""
def laneFollowing():
    global speed, angle, laneColor, seen_secondary_color_lane, been_in_diff_lane_color_largest, been_in_diff_lane_color_second
    speed = 1
    override = False

    color_image_lane = rc.camera.get_color_image()
    contours_purple = rc_utils.find_contours(color_image_lane, PURPLE[0], PURPLE[1])
    contours_orange = rc_utils.find_contours(color_image_lane, ORANGE[0], ORANGE[1])

    def get_largest_contour_lane():
        nonlocal contours_purple, contours_orange
        largest_contour, largest_contour_color, largest_contour_center = None, None, None

        largest_purple_contour_center = None
        largest_orange_contour_center = None

        largest_purple_contour = rc_utils.get_largest_contour(contours_purple)
        largest_orange_contour = rc_utils.get_largest_contour(contours_orange)

        if largest_purple_contour is not None:
            largest_purple_contour_center = rc_utils.get_contour_center(largest_purple_contour)
            while largest_purple_contour is not None and depth_image[largest_purple_contour_center[0]][largest_purple_contour_center[1]] > 1000:
                contours_purple = tuple([x for x in contours_purple if x.all() != largest_contour.all()])
                largest_purple_contour = rc_utils.get_largest_contour(contours_purple)
                largest_purple_contour_center = rc_utils.get_contour_center(largest_purple_contour)

        if largest_orange_contour is not None:
            largest_orange_contour_center = rc_utils.get_contour_center(largest_orange_contour)
            while largest_orange_contour is not None and depth_image[largest_orange_contour_center[0]][largest_orange_contour_center[1]] > 1000:
                contours_orange = tuple([x for x in contours_orange if x.all() != largest_contour.all()])
                largest_orange_contour = rc_utils.get_largest_contour(contours_orange)
                largest_orange_contour_center = rc_utils.get_contour_center(largest_orange_contour)


        if largest_purple_contour is not None:
            if largest_orange_contour is not None:
                if rc_utils.get_contour_area(largest_purple_contour) > rc_utils.get_contour_area(largest_orange_contour):
                    largest_contour = largest_purple_contour
                    largest_contour_color = "purple"
                    largest_contour_center = largest_purple_contour_center
                    contours_purple = tuple([x for x in contours_purple if x.all() != largest_contour.all()])
                else:
                    largest_contour = largest_orange_contour
                    largest_contour_color = "orange"
                    largest_contour_center = largest_orange_contour_center
                    contours_orange = tuple([x for x in contours_orange if x.all() != largest_contour.all()])
            else:
                largest_contour = largest_purple_contour
                largest_contour_color = "purple"
                largest_contour_center = largest_purple_contour_center
                contours_purple = tuple([x for x in contours_purple if x.all() != largest_contour.all()])
        elif largest_orange_contour is not None:
            largest_contour = largest_orange_contour
            largest_contour_color = "orange"
            largest_contour_center = largest_orange_contour_center
            contours_orange = tuple([x for x in contours_orange if x.all() != largest_contour.all()])

        return largest_contour, largest_contour_color, largest_contour_center

    largest_contour, largest_contour_color, largest_contour_center = get_largest_contour_lane()

    if largest_contour is not None and not (None in largest_contour):
        if largest_contour_color != laneColor and depth_image[largest_contour_center[0]][largest_contour_center[1]] < 100:
            angle = -1 if seen_secondary_color_lane else 1
            print(f"OVERRIDEN with seen_secondary_color_lane = {seen_secondary_color_lane} and angle = {angle}")
            been_in_diff_lane_color_largest = True
            override = True
        elif been_in_diff_lane_color_largest and not seen_secondary_color_lane:
            seen_secondary_color_lane = True
        
        angle1 = rc_utils.remap_range(largest_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
        rc_utils.draw_circle(color_image_lane, largest_contour_center)
        second_largest_contour, second_largest_contour_color, second_largest_contour_center = get_largest_contour_lane()
        if second_largest_contour is not None and not (None in second_largest_contour):
            if second_largest_contour_color != laneColor and depth_image[second_largest_contour_center[0]][second_largest_contour_center[1]] < 100:
                angle = -1 if seen_secondary_color_lane else 1
                print(f"OVERRIDEN with seen_secondary_color_lane = {seen_secondary_color_lane} and angle = {angle}")
                been_in_diff_lane_color_second = True
                override = True
            elif been_in_diff_lane_color_second and not seen_secondary_color_lane:
                seen_secondary_color_lane = True
            
            angle2 = rc_utils.remap_range(second_largest_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
            if not override:
                angle = (angle1 + angle2)/2
            rc_utils.draw_circle(color_image_lane, second_largest_contour_center)
        else:
            angle = angle1
    
    angle = rc_utils.clamp(angle, -1, 1)
    rc.display.show_color_image(color_image_lane)
"""


def arMarkers():
    pass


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
                    rc.drive.set_max_speed(0.8)
                    angle = rc_utils.remap_range(ar_center[1], 0, CAMERA_WIDTH, -1, 1)
                elif ar_color == "red":
                    # Stop
                    speed = 0
                    angle = rc_utils.remap_range(ar_center[1], 0, CAMERA_WIDTH, -1, 1)

def coneSlaloming():
    global speed
    global angle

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
    global speed, angle, timer

    color_image_new = rc.camera.get_color_image()
    cropped_image_new = rc_utils.crop(color_image_new, CROP_FLOOR_LANE_ACCEL[0], CROP_FLOOR_LANE_ACCEL[1])
    speed = 1
    contours = rc_utils.find_contours(cropped_image_new, BLUE[0], BLUE[1])
    contour_blue = rc_utils.get_largest_contour(contours, 600)
    if contour_blue is not None and not (None in contour_blue):
        contour_center_blue = rc_utils.get_contour_center(contour_blue)
        angle1 = rc_utils.remap_range(contour_center_blue[1], 0, CAMERA_WIDTH, -1, 1)
        contours = tuple([x for x in contours if x.all() != contour_blue.all()]) #contours.remove(contour_blue)
        rc_utils.draw_circle(cropped_image_new, contour_center_blue)

        contour_blue_second = rc_utils.get_largest_contour(contours, 600)
        if contour_blue_second is not None and not (None in contour_blue_second):
            contour_center_blue_second = rc_utils.get_contour_center(contour_blue_second)
            angle2 = rc_utils.remap_range(contour_center_blue_second[1], 0, CAMERA_WIDTH, -1, 1)
            rc_utils.draw_circle(cropped_image_new, contour_center_blue_second)
            #mid_contour_center = ((contour_center_blue[0] + contour_center_blue_second[0])>>1, (contour_center_blue[1] + contour_center_blue_second[1])>>1)
            #rc_utils.draw_circle(cropped_image_new, mid_contour_center)
            #angle = rc_utils.remap_range(mid_contour_center[1], 0, CAMERA_WIDTH, -1, 1)
            if timer < 12:
                angle = angle1*.4 + angle2*.6
            else:
                angle = angle1*.6 + angle2*.4
        else:
            #angle = rc_utils.remap_range(contour_center_blue[1], 0, CAMERA_WIDTH, -1, 1)
            if timer < 12:
                angle = -angle1
            else:
                angle = angle1

    angle = rc_utils.clamp(angle, -1, 1)
    rc.display.show_color_image(cropped_image_new)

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
        rc.drive.set_max_speed(0.25)
        lineFollowing()
        if ar_markers:
            marker = ar_markers[0]
            corners = marker.get_corners()
            ar_center = ((corners[0][0] + corners[2][0]) >> 1, (corners[0][1] + corners[2][1]) >> 1)
            if depth_image[ar_center[0]][ar_center[1]] < 80:
                id = marker.get_id()
                if id == 0:
                    timer = 0
                    #if flag:
                    cur_state = State.ArMarkers                       
                    #else:
                        #cur_state = State.WallFollowing
                        #flag = True
                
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
        rc.drive.set_max_speed(0.28)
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
        rc.drive.set_max_speed(.25)
        if ar_markers:
            ar_markers[0].detect_colors(color_image, potentialColors)
            laneColor = ar_markers[0].get_color()
        timer += rc.get_delta_time()
        if timer > 1:
            laneFollowing()
            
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
        #rc.drive.set_max_speed(0.25)
        #timer += rc.get_delta_time()
        #if timer > 2:
        #    if contour_center is None:
        #        coneSlaloming()
        #    else:
        #        timer = 0
        #        cur_state = State.LineFollowing
        #else:
        #    speed = 1
        #    angle = 0.25
        lineFollowing()
        rc.drive.set_max_speed(0.15)
        cur_state = State.LineFollowing
    elif cur_state == State.TrainEvading:
        rc.drive.set_max_speed(0.25)
        #trainEvading()
        lineFollowing()
    elif cur_state == State.TileAvoiding:
        rc.drive.set_max_speed(0.25)
        #tileAvoiding()
        lineFollowing()
    # TODO: incomplete
    #KALOUMENE HELPPPP
    elif cur_state == State.LaneFollowingAccelerated:
        timer += rc.get_delta_time()
        
        if timer > 16:
            rc.drive.set_max_speed(.8)
            if contour_center is not None and depth_image[contour_center[0]][contour_center[1]] < 100:
                cur_state = State.LineFollowing
        
        laneFollowingAccelerated()
        
    rc.drive.set_speed_angle(speed, angle)

########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update, None)
    rc.go()