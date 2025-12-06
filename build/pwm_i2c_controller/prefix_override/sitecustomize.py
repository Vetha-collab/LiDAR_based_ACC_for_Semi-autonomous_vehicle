import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/sridharan/rplidar_ws/install/pwm_i2c_controller'
