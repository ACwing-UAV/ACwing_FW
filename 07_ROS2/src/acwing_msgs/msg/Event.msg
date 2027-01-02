# Event of the drone. Codes: HANDOVER_FW.md of the app, section 11.
std_msgs/Header header
uint8 INFO=0
uint8 WARN=1
uint8 ERROR=2
uint8 CRITICAL=3
uint8 level
uint16 code
int32 arg
string text
