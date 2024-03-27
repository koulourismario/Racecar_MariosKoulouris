"""
Copyright MIT and Harvey Mudd College
MIT License
Summer 2020
 
Lab 1 - Driving in Shapes
"""
 
########################################################################################
# Imports
########################################################################################
 
import sys
 
sys.path.insert(1, "../../library")
import racecar_core
import racecar_utils as rc_utils
 
########################################################################################
# Global variables
########################################################################################
 
rc = racecar_core.create_racecar()
 
########################################################################################
# Functions
########################################################################################
 
 
def start():
    """
    This function is run once every time the start button is pressed
    """
    global speed
    global counter
    global InCircle
    global InSquare
    global InFigureEight
    global InTriangle
 
    speed = 0
    counter = 0
    InCircle = False
    InSquare = False
    InFigureEight = False
    InTriangle = False
 
    # Begin at a full stop
    rc.drive.stop()
 
    # Print start message
    print(
        ">> Lab 1 - Driving in Shapes\n"
        "\n"
        "Controls:\n"
        "    Right trigger = accelerate forward\n"
        "    Left trigger = accelerate backward\n"
        "    Left joystick = turn front wheels\n"
        "    A button = drive in a circle\n"
        "    B button = drive in a square\n"
        "    X button = drive in a figure eight\n"
        "    Y button = drive in a triangle\n"
    )
 
 
 
def update():
 
    global speed
    global counter
    global InCircle
    global InSquare
    global InFigureEight
    global InTriangle
 
    speed = 0    
    
 
    (x, y) = rc.controller.get_joystick(rc.controller.Joystick.LEFT)
 
    if rc.controller.get_trigger(rc.controller.Trigger.RIGHT) > 0:
        speed = rc.controller.get_trigger(rc.controller.Trigger.RIGHT)
        rc.drive.set_speed_angle(speed, x)
    
 
    if rc.controller.get_trigger(rc.controller.Trigger.LEFT) > 0:
        speed = -rc.controller.get_trigger(rc.controller.Trigger.LEFT)
        rc.drive.set_speed_angle(speed, x)
 
    rc.drive.set_speed_angle(speed, x)
 
 
 
    if rc.controller.was_pressed(rc.controller.Button.A):
        InCircle = True
        InSquare = False
        InFigureEight = False
        InTriangle = False
        counter = 0
    
 
    if InCircle:
        counter += rc.get_delta_time()
 
        if counter < 5.5:
            speed = 1
            x = 1
            rc.drive.set_speed_angle(speed, x)
        else:
            rc.drive.stop()
            InCircle = False

 
 

    if rc.controller.was_pressed(rc.controller.Button.B):
        InSquare = True
        InCircle = False
        InFigureEight = False
        InTriangle = False
        counter = 0
 
 
    if InSquare:
        counter += rc.get_delta_time()
 
        if counter < 1.5:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 3:
            rc.drive.set_speed_angle(0.75, 1)

        elif counter < 4:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 5.75:
            rc.drive.set_speed_angle(0.75, 1)


        elif counter < 7:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 8.75:
            rc.drive.set_speed_angle(0.75, 1)


        elif counter < 9.25:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 10:
            rc.drive.set_speed_angle(0.75, 1)

        else:
            rc.drive.stop()
            InSquare = False

    
    if rc.controller.was_pressed(rc.controller.Button.X):
        InFigureEight = True
        InCircle = False
        InSquare = False
        InTriangle = False
        counter = 0
 
    if InFigureEight:
        counter += rc.get_delta_time()
 
        if counter < 3:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 6.5:
            rc.drive.set_speed_angle(1, 1)
        elif counter < 8.5:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 11.5:
            rc.drive.set_speed_angle(1, -1)
        elif counter < 12:
            rc.drive.set_speed_angle(-1, 0)
        else:
            InFigureEight = False
            rc.drive.stop()

    if rc.controller.was_pressed(rc.controller.Button.Y):
        InSquare = False
        InCircle = False
        InFigureEight = False
        InTriangle = True
        counter = 0
 
 
    if InTriangle:
        counter += rc.get_delta_time()
 
        if counter < 3:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 5.5:
            rc.drive.set_speed_angle(0.75, 1)
        elif counter < 8.5:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 10:
            rc.drive.set_speed_angle(0.75, 1)
        elif counter < 13:
            rc.drive.set_speed_angle(1, 0)
        elif counter < 14.5:
            rc.drive.set_speed_angle(0.75, 1)
        else:
            rc.drive.stop()
            InTriangle = False

    
            
             

    
########################################################################################
# DO NOT MODIFY: Register start and update and begin execution
########################################################################################

if __name__ == "__main__":
    rc.set_start_update(start, update)
    rc.go()