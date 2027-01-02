# Frame FLIGHT of the drone (protocol v2). NaN: the drone does not know it.
std_msgs/Header header

uint8 MODE_ACRO=0
uint8 MODE_ANGLE=1
uint8 MODE_ALT_HOLD=2
uint8 MODE_POS_HOLD=3

uint8 AUTO_NONE=0
uint8 AUTO_TAKEOFF=1
uint8 AUTO_LAND=2
uint8 AUTO_RTH=3
uint8 AUTO_HOLD=4
uint8 AUTO_FAILSAFE=5
uint8 AUTO_LAUNCH=6
uint8 AUTO_FLIP=7
uint8 AUTO_STAND=8
uint8 AUTO_GUIDED=9

uint8 INPUT_NONE=0
uint8 INPUT_APP=1
uint8 INPUT_RADIO=2

uint8 FAILSAFE_APP_LINK=1
uint8 FAILSAFE_RADIO=2
uint8 FAILSAFE_BATTERY=4
uint8 FAILSAFE_GEOFENCE=8
uint8 FAILSAFE_GPS=16
uint8 FAILSAFE_FLOW=32

bool armed
bool in_air
bool landed
bool arm_blocked
uint8 mode
uint8 automatic
uint8 input
uint8 failsafes          # sum of FAILSAFE_*
float32 flight_time      # s
float32 altitude         # m above the take-off point
float32 climb_rate       # m/s, + up
float32 ground_speed     # m/s
float32 heading          # rad, clockwise from north, 0 to 2 pi (a compass heading, not a ROS yaw)
float32 home_distance    # m
