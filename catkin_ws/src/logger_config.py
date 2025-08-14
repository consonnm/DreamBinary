# logger_config.py
import logging
import os
from datetime import datetime
# import rospy

# os.makedirs("/user_log", exist_ok=True)

log_file = f"/user_log/vln_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
# log_file = f"/Users/consonnm/Documents/Drone/logs/vln_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"

vln_logger = logging.getLogger('vln_custom')
vln_logger.setLevel(logging.INFO)

file_handler = logging.FileHandler(log_file)
file_handler.setLevel(logging.INFO)
file_handler.setFormatter(logging.Formatter('%(asctime)s - %(message)s'))
vln_logger.addHandler(file_handler)


def log(msg, *args):
    formatted_msg = msg % args if args else msg
    # rospy.loginfo(formatted_msg)
    vln_logger.info(formatted_msg)
