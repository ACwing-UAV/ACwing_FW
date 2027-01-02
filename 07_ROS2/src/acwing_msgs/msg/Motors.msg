# One entry per motor, M1 first (1 rear right, 2 front right, 3 rear left, 4 front left). NaN: no telemetry.
std_msgs/Header header
float32[] rpm
float32[] temperature    # degC, of the ESC
float32[] output         # 0 to 1, commanded
