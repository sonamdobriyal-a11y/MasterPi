#!/usr/bin/python3
# coding=utf8
import sys
sys.path.append('/home/pi/MasterPi/')
import cv2
import time
import math
import signal
import Camera
import threading
import numpy as np
import common.pid as PID
import common.misc as Misc
import common.mecanum as mecanum
import common.yaml_handle as yaml_handle
from kinematics.transform import *

# Color picker:
# 1. detect a configured color block
# 2. drive the chassis until the object is centered in the camera frame
# 3. convert the centered image coordinate to the arm coordinate system
# 4. use inverse kinematics to pick the object up

if sys.version_info.major == 2:
    print('Please run this program with python3!')
    sys.exit(0)

car = mecanum.MecanumChassis()

range_rgb = {
    'red': (0, 0, 255),
    'blue': (255, 0, 0),
    'green': (0, 255, 0),
    'black': (0, 0, 0),
    'white': (255, 255, 255),
    'purple': (128, 0, 128),
}

DEFAULT_TARGET_COLORS = ('red', 'green', 'blue')
MIN_AREA = 1500
CENTER_TOLERANCE_X = 30
CENTER_TOLERANCE_Y = 30
CENTER_STABLE_FRAMES = 8

GRIPPER_CLOSED = 1500
GRIPPER_OPEN = 2000
APPROACH_Z = 10
PICK_Z = 2
LIFT_Z = 10
CARRY_POSITION = (0, 8, 12)

lab_data = None


def load_config():
    global lab_data

    lab_data = yaml_handle.get_yaml_data(yaml_handle.lab_file_path)


__target_color = DEFAULT_TARGET_COLORS


def _normalize_target_color(target_color):
    if isinstance(target_color, str):
        target_color = (target_color,)
    if len(target_color) == 1 and isinstance(target_color[0], (list, tuple, set)):
        target_color = tuple(target_color[0])
    target_color = tuple(c for c in target_color if isinstance(c, str))
    return target_color if target_color else DEFAULT_TARGET_COLORS


# 设置检测颜色(set the target color)
def setTargetColor(target_color):
    global __target_color

    __target_color = _normalize_target_color(target_color)
    print("COLOR_PICKER", __target_color)
    return (True, ())


# 找出面积最大的轮廓(find the contour with the largest area)
def getAreaMaxContour(contours):
    contour_area_max = 0
    areaMaxContour = None
    for c in contours:
        contour_area_temp = math.fabs(cv2.contourArea(c))
        if contour_area_temp > contour_area_max:
            contour_area_max = contour_area_temp
            if contour_area_temp > 300:
                areaMaxContour = c
    return areaMaxContour, contour_area_max


def initMove():
    board.pwm_servo_set_position(0.8, [[1, GRIPPER_CLOSED]])
    AK.setPitchRangeMoving((0, 6, 18), 0, -90, 90, 1500)


def MotorStop():
    car.set_velocity(0, 90, 0)


def set_rgb(color):
    if color == "red":
        board.set_rgb([[1, 255, 0, 0], [2, 255, 0, 0]])
    elif color == "green":
        board.set_rgb([[1, 0, 255, 0], [2, 0, 255, 0]])
    elif color == "blue":
        board.set_rgb([[1, 0, 0, 255], [2, 0, 0, 255]])
    elif color == "purple":
        board.set_rgb([[1, 128, 0, 128], [2, 128, 0, 128]])
    else:
        board.set_rgb([[1, 0, 0, 0], [2, 0, 0, 0]])


x_pid = PID.PID(P=0.15, I=0.001, D=0.0001)
y_pid = PID.PID(P=0.28, I=0.1, D=0.05)

_stop = False
__isRunning = False
detect_color = 'None'
draw_color = range_rgb['black']
center_count = 0
start_pick_up = False
pick_in_progress = False
pick_done = False
pick_result = 'Idle'
cooldown_until = 0
last_center = (0, 0)
last_world = (0, 20)


def reset(reset_target=False):
    global _stop
    global __target_color
    global detect_color
    global draw_color
    global center_count
    global start_pick_up
    global pick_in_progress
    global pick_done
    global pick_result
    global cooldown_until
    global last_center
    global last_world

    x_pid.clear()
    y_pid.clear()
    _stop = False
    detect_color = 'None'
    draw_color = range_rgb['black']
    center_count = 0
    start_pick_up = False
    pick_in_progress = False
    pick_done = False
    pick_result = 'Idle'
    cooldown_until = 0
    last_center = (0, 0)
    last_world = (0, 20)
    if reset_target:
        __target_color = DEFAULT_TARGET_COLORS


def init():
    print("ColorPicker Init")
    load_config()
    reset(reset_target=True)
    initMove()


def start():
    global __isRunning

    reset(reset_target=False)
    __isRunning = True
    print("ColorPicker Start")


def stop():
    global _stop
    global __isRunning

    _stop = True
    __isRunning = False
    MotorStop()
    set_rgb('None')
    print("ColorPicker Stop")


def exit():
    global _stop
    global __isRunning

    _stop = True
    __isRunning = False
    MotorStop()
    set_rgb('None')
    print("ColorPicker Exit")


def _find_target(frame_lab):
    color_area_max = None
    area_max_contour = None
    max_area = 0
    target_colors = __target_color if __target_color else DEFAULT_TARGET_COLORS

    for color in target_colors:
        if color not in lab_data:
            continue
        frame_mask = cv2.inRange(
            frame_lab,
            (
                lab_data[color]['min'][0],
                lab_data[color]['min'][1],
                lab_data[color]['min'][2],
            ),
            (
                lab_data[color]['max'][0],
                lab_data[color]['max'][1],
                lab_data[color]['max'][2],
            ),
        )
        opened = cv2.morphologyEx(frame_mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        contours = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
        areaMaxContour, area = getAreaMaxContour(contours)
        if areaMaxContour is not None and area > max_area:
            max_area = area
            color_area_max = color
            area_max_contour = areaMaxContour

    return color_area_max, area_max_contour, max_area


def _set_chassis_follow_speed(center_x, center_y, img_w, img_h):
    if abs(center_x - img_w / 2.0) < 15:
        x_pid.SetPoint = center_x
    else:
        x_pid.SetPoint = img_w / 2.0
    x_pid.update(center_x)
    x_speed = -int(x_pid.output)
    x_speed = Misc.setRange(x_speed, -20, 20)

    if abs(center_y - img_h / 2.0) < 10:
        y_pid.SetPoint = center_y
    else:
        y_pid.SetPoint = img_h / 2.0
    y_pid.update(center_y)
    y_speed = int(y_pid.output)
    y_speed = Misc.setRange(y_speed, -20, 20)

    car.translation(x_speed, y_speed)


def _move_arm(coordinate, movetime):
    result = AK.setPitchRangeMoving(coordinate, -90, -90, 0, movetime)
    if result is False:
        return False
    time.sleep(result[2] / 1000.0)
    return True


def _pick_target(world_x, world_y, color):
    global pick_done
    global pick_result
    global cooldown_until

    x = round(Misc.setRange(world_x, -10, 10), 2)
    y = round(Misc.setRange(world_y, 8, 20), 2)

    pick_result = 'Picking %s at %.1f, %.1f' % (color, x, y)
    set_rgb(color)
    board.set_buzzer(1900, 0.1, 0.9, 1)
    MotorStop()

    if not _move_arm((x, y, APPROACH_Z), 1000):
        pick_result = 'IK failed: approach'
        cooldown_until = time.time() + 2
        return

    board.pwm_servo_set_position(0.5, [[1, GRIPPER_OPEN]])
    time.sleep(0.6)

    if not _move_arm((x, y, PICK_Z), 800):
        pick_result = 'IK failed: pick'
        board.pwm_servo_set_position(0.5, [[1, GRIPPER_CLOSED]])
        cooldown_until = time.time() + 2
        return

    board.pwm_servo_set_position(0.5, [[1, GRIPPER_CLOSED]])
    time.sleep(0.7)

    if not _move_arm((x, y, LIFT_Z), 800):
        pick_result = 'IK failed: lift'
        cooldown_until = time.time() + 2
        return

    _move_arm(CARRY_POSITION, 1200)
    pick_done = True
    pick_result = 'Picked %s' % color


def move():
    global _stop
    global start_pick_up
    global pick_in_progress

    while True:
        if __isRunning:
            if start_pick_up and not pick_in_progress and not pick_done:
                pick_in_progress = True
                start_pick_up = False
                _pick_target(last_world[0], last_world[1], detect_color)
                pick_in_progress = False
            else:
                time.sleep(0.01)
        else:
            if _stop:
                _stop = False
                initMove()
            time.sleep(0.01)


th = threading.Thread(target=move)
th.daemon = True
th.start()


size = (640, 480)


def run(img):
    global detect_color
    global draw_color
    global center_count
    global start_pick_up
    global last_center
    global last_world
    global pick_result

    img_copy = img.copy()
    img_h, img_w = img.shape[:2]

    if not __isRunning:
        return img

    if pick_in_progress or pick_done:
        MotorStop()
        cv2.putText(img, pick_result, (10, img_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.65, draw_color, 2)
        return img

    frame_resize = cv2.resize(img_copy, size, interpolation=cv2.INTER_NEAREST)
    frame_gb = cv2.GaussianBlur(frame_resize, (3, 3), 3)
    frame_lab = cv2.cvtColor(frame_gb, cv2.COLOR_BGR2LAB)

    color, contour, area = _find_target(frame_lab)
    if contour is None or area < MIN_AREA or time.time() < cooldown_until:
        detect_color = 'None'
        draw_color = range_rgb['black']
        center_count = 0
        MotorStop()
        cv2.putText(img, pick_result, (10, img_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.65, draw_color, 2)
        return img

    (center_x, center_y), radius = cv2.minEnclosingCircle(contour)
    center_x = int(Misc.map(center_x, 0, size[0], 0, img_w))
    center_y = int(Misc.map(center_y, 0, size[1], 0, img_h))
    radius = int(Misc.map(radius, 0, size[0], 0, img_w))

    if radius > 120:
        MotorStop()
        return img

    detect_color = color
    draw_color = range_rgb.get(color, range_rgb['white'])
    last_center = (center_x, center_y)
    last_world = convertCoordinate(center_x, center_y, (img_w, img_h))

    cv2.circle(img, (center_x, center_y), radius, draw_color, 2)
    cv2.circle(img, (center_x, center_y), 4, draw_color, -1)
    cv2.putText(
        img,
        "Color: %s  Arm: %.1f, %.1f" % (detect_color, last_world[0], last_world[1]),
        (10, img_h - 10),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        draw_color,
        2,
    )

    x_error = center_x - img_w / 2.0
    y_error = center_y - img_h / 2.0
    if abs(x_error) <= CENTER_TOLERANCE_X and abs(y_error) <= CENTER_TOLERANCE_Y:
        center_count += 1
        MotorStop()
        if center_count >= CENTER_STABLE_FRAMES:
            pick_result = 'Centered'
            start_pick_up = True
    else:
        center_count = 0
        _set_chassis_follow_speed(center_x, center_y, img_w, img_h)

    return img


def Stop(signum, frame):
    global __isRunning

    __isRunning = False
    print('关闭中...')
    MotorStop()


if __name__ == '__main__':
    from kinematics.arm_move_ik import *
    from common.ros_robot_controller_sdk import Board

    board = Board()
    AK = ArmIK()
    AK.board = board

    init()
    start()
    signal.signal(signal.SIGINT, Stop)
    cap = cv2.VideoCapture('http://127.0.0.1:8080?action=stream')
    while __isRunning:
        ret, img = cap.read()
        if ret:
            frame = img.copy()
            Frame = run(frame)
            frame_resize = cv2.resize(Frame, (320, 240))
            cv2.imshow('frame', frame_resize)
            key = cv2.waitKey(1)
            if key == 27:
                break
        else:
            time.sleep(0.01)
    cv2.destroyAllWindows()
