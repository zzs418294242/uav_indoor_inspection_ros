#!/usr/bin/env python3

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

# ------------------ 参数 ------------------
ALTITUDE = 0.3
SAFE_DISTANCE = 1.0
SAFE_DISTANCE_AVOID = 0.6
AVOID_GAIN = 2.0
MAX_REPULSE = 1.0
MIN_RESPONSE_THRESHOLD = 0.25
SMOOTH_ALPHA = 0.15

# 8方向扇区角度（ENU坐标系：X=东，Y=北；0号为正前方=Y+）
sector_angles = [
    np.pi/2,    # 0: front
    np.pi/4,    # 1: front-right
    0.0,        # 2: right
    -np.pi/4,   # 3: back-right
    -np.pi/2,   # 4: back
    -3*np.pi/4, # 5: back-left
    np.pi,      # 6: left
    3*np.pi/4   # 7: front-left
]

# ------------------ 全局变量 ------------------
current_state = State()
local_pos = Odometry()
current_obstacles = [999.0] * 8
wall_distances = None  # [front, back, left, right]
room_initialized = False
smooth_repulse_x = 0.0
smooth_repulse_y = 0.0

# ------------------ 回调函数 ------------------
def state_cb(msg):
    global current_state
    current_state = msg

def local_pos_cb(msg):
    global local_pos
    local_pos = msg

def obstacle_cb(msg):
    global current_obstacles
    if len(msg.data) >= 8:
        current_obstacles = list(msg.data[:8])

def wall_distance_cb(msg):
    global wall_distances, room_initialized
    if len(msg.data) >= 4 and not room_initialized:
        wall_distances = [msg.data[0], msg.data[1], msg.data[2], msg.data[3]]  # front, back, left, right
        room_initialized = True
        L = wall_distances[2] + wall_distances[3]  # left + right
        W = wall_distances[0] + wall_distances[1]  # front + back
        rospy.loginfo("Room Size Initialized: L=%.2f, W=%.2f", L, W)

# ------------------ 工具函数 ------------------
def get_current_xy():
    return (
        local_pos.pose.pose.position.x,
        local_pos.pose.pose.position.y
    )

def distance_curise():
    """计算巡航步长"""
    global move_f_b, move_l_r, house_length, house_width
    front, back, left, right = wall_distances
    house_width = front + back          # X 方向总长（前后）
    house_length = left + right         # Y 方向总长（左右）
    move_f_b = house_width - 2 * SAFE_DISTANCE
    move_l_r = (house_length - 2 * SAFE_DISTANCE) / 5.0

def update_cruise_target(cruise_index, local_x, local_y):
    """根据索引返回目标点"""
    targets = {
        0:  (local_x + move_f_b, local_y),
        1:  (local_x + move_f_b, local_y + move_l_r),
        2:  (local_x,            local_y + move_l_r),
        3:  (local_x,            local_y + 2*move_l_r),
        4:  (local_x + move_f_b, local_y + 2*move_l_r),
        5:  (local_x + move_f_b, local_y + 3*move_l_r),
        6:  (local_x,            local_y + 3*move_l_r),
        7:  (local_x,            local_y + 4*move_l_r),
        8:  (local_x + move_f_b, local_y + 4*move_l_r),
        9:  (local_x + move_f_b, local_y + 5*move_l_r),
        10: (local_x,            local_y + 5*move_l_r),
    }
    return targets.get(cruise_index, (local_x, local_y))

def fly_to_point_with_avoidance(pub, tx, ty, tz, rate):
    global smooth_repulse_x, smooth_repulse_y
    while not rospy.is_shutdown():
        cur_x, cur_y = get_current_xy()
        dx, dy = tx - cur_x, ty - cur_y

        # --- 避障计算 ---
        raw_repulse_x, raw_repulse_y = 0.0, 0.0
        avoidance_active = False

        for i in range(8):
            dist = current_obstacles[i]
            if dist < (SAFE_DISTANCE_AVOID + 0.1):
                avoidance_active = True
                force = (SAFE_DISTANCE_AVOID + 0.1 - dist) * AVOID_GAIN
                angle = sector_angles[i]
                raw_repulse_x -= np.cos(angle) * force
                raw_repulse_y -= np.sin(angle) * force

        raw_norm = np.hypot(raw_repulse_x, raw_repulse_y)

        if avoidance_active and raw_norm > 1e-3:
            # 最小响应增强
            if raw_norm < MIN_RESPONSE_THRESHOLD and raw_norm < MAX_REPULSE * 0.5:
                scale = MIN_RESPONSE_THRESHOLD / raw_norm
                raw_repulse_x *= scale
                raw_repulse_y *= scale
            # 最大限制
            if raw_norm > MAX_REPULSE:
                scale = MAX_REPULSE / raw_norm
                raw_repulse_x *= scale
                raw_repulse_y *= scale
        else:
            raw_repulse_x, raw_repulse_y = 0.0, 0.0

        # --- 平滑滤波 ---
        smooth_repulse_x = (1.0 - SMOOTH_ALPHA) * smooth_repulse_x + SMOOTH_ALPHA * raw_repulse_x
        smooth_repulse_y = (1.0 - SMOOTH_ALPHA) * smooth_repulse_y + SMOOTH_ALPHA * raw_repulse_y

        # --- 无障碍时衰减 ---
        if not avoidance_active:
            smooth_repulse_x *= 0.9
            smooth_repulse_y *= 0.9

        # --- 发布设定点 ---
        sp = PoseStamped()
        sp.header.stamp = rospy.Time.now()
        sp.header.frame_id = "map"
        sp.pose.position.z = tz
        sp.pose.orientation = local_pos.pose.pose.orientation

        if avoidance_active or abs(smooth_repulse_x) > 0.05 or abs(smooth_repulse_y) > 0.05:
            sp.pose.position.x = cur_x + smooth_repulse_x
            sp.pose.position.y = cur_y + smooth_repulse_y
        else:
            sp.pose.position.x = tx
            sp.pose.position.y = ty

        pub.publish(sp)

        # --- 到达判断 ---
        if np.hypot(dx, dy) < 0.2:
            smooth_repulse_x, smooth_repulse_y = 0.0, 0.0
            return True

        rate.sleep()

# ------------------ 主程序 ------------------
def main():
    rospy.init_node('uav_avoidance_mission', anonymous=True)

    # Publishers & Subscribers
    local_pos_pub = rospy.Publisher('mavros/setpoint_position/local', PoseStamped, queue_size=10)
    rospy.Subscriber('mavros/state', State, state_cb)
    rospy.Subscriber('/mavros/local_position/odom', Odometry, local_pos_cb)
    rospy.Subscriber('/wall_distance/sectors', Float32MultiArray, obstacle_cb)
    rospy.Subscriber('/wall_distance/distance', Float32MultiArray, wall_distance_cb)

    # Services
    rospy.wait_for_service('mavros/cmd/arming')
    rospy.wait_for_service('mavros/set_mode')
    arming_client = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)
    set_mode_client = rospy.ServiceProxy('mavros/set_mode', SetMode)

    rate = rospy.Rate(50)

    # Wait for FCU connection
    while not rospy.is_shutdown() and not current_state.connected:
        rate.sleep()

    # Send initial setpoints
    pose = PoseStamped()
    pose.pose.position.z = ALTITUDE
    for _ in range(100):
        local_pos_pub.publish(pose)
        rate.sleep()

    # Set OFFBOARD and arm
    last_request = rospy.Time.now()
    while not rospy.is_shutdown():
        if current_state.mode != "OFFBOARD" and (rospy.Time.now() - last_request > rospy.Duration(5.0)):
            set_mode_client(custom_mode="OFFBOARD")
            last_request = rospy.Time.now()
        elif not current_state.armed and (rospy.Time.now() - last_request > rospy.Duration(5.0)):
            arming_client(value=True)
            last_request = rospy.Time.now()
        if abs(local_pos.pose.pose.position.z - ALTITUDE) < 0.1:
            break
        local_pos_pub.publish(pose)
        rate.sleep()

    # ------------------ Mission 0-3: Go to bottom-right corner ------------------
    local_x, local_y = get_current_xy()
    start_time = rospy.Time.now()
    mission_num = 0

    while not rospy.is_shutdown():
        if mission_num == 0:
            pose.pose.position.y = local_y - wall_distances[3] + SAFE_DISTANCE  # right = index 3
            mission_num = 99
        elif mission_num == 99:
            if rospy.Time.now() - start_time > rospy.Duration(2.0):
                distance_curise()
                mission_num = 1
        elif mission_num == 1:
            if wall_distances[3] < SAFE_DISTANCE + 0.2:  # right wall close enough
                local_x, local_y = get_current_xy()
                mission_num = 2
        elif mission_num == 2:
            pose.pose.position.x = local_x - wall_distances[1] + SAFE_DISTANCE  # back = index 1
            mission_num = 3
        elif mission_num == 3:
            if wall_distances[1] < SAFE_DISTANCE + 0.2:  # back wall close enough
                local_x, local_y = get_current_xy()
                break  # exit to cruise

        pose.header.stamp = rospy.Time.now()
        local_pos_pub.publish(pose)
        rate.sleep()

    # ------------------ Cruise Phase ------------------
    cruise_index = 0
    cruise_rate = rospy.Rate(20)

    while not rospy.is_shutdown() and cruise_index < 11:
        tx, ty = update_cruise_target(cruise_index, local_x, local_y)
        rospy.loginfo("Going to Cruise Point %d: (%.2f, %.2f)", cruise_index, tx, ty)
        if fly_to_point_with_avoidance(local_pos_pub, tx, ty, ALTITUDE, cruise_rate):
            rospy.loginfo("Point %d Reached", cruise_index)
            cruise_index += 1
            local_x, local_y = get_current_xy()  # update start for next segment

    # ------------------ Land ------------------
    try:
        set_mode_client(custom_mode="AUTO.LAND")
        rospy.loginfo("Mission Finished. Landing.")
    except rospy.ServiceException as e:
        rospy.logerr("Landing failed: %s", e)

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
