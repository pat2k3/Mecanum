import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rcbk/ws_mecanum_bot/install/mecanum_bot_controller'
