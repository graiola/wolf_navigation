#!/usr/bin/env python
import rospy
from task_interface.srv import *

load_service_name = '/task_manager_node/load_task'
unload_service_name = '/task_manager_node/unload_task'

def load(plugin, name, priority):
    rospy.wait_for_service(load_service_name, timeout=10.0)
    success = False
    try:
        load_task = rospy.ServiceProxy(load_service_name, TaskInfo, persistent=False)
        req = TaskInfoRequest()
        req.plugin = plugin
        req.name = name
        req.priority = priority
        res = load_task(req)
        success = res.success
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    return success

def usage():
    return "%s [plugin name priority]"%sys.argv[0]


if __name__ == "__main__":
    if len(sys.argv) == 4:
        plugin = sys.argv[1]
        name = sys.argv[2]
        priority = int(sys.argv[3])
    else:
        print(usage())
        sys.exit(1)
    print("Loading %s with name %s and priority %i"%(plugin, name, priority))
    if load(plugin, name, priority):
        print("Plugin successfully loaded")
        sys.exit(0)
    else:
        print("Plugin not loaded")
        sys.exit(1)

