import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/c/Users/zpgma/Documents/GitHub/Robotics_Major/CS4023-robotics-major-project/code/p2_robot/install/p2_robot'
