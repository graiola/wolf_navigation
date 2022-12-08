#!/usr/bin/env python
import rospy
from task_interface.srv import *

load_service_name = '/task_manager_node/load_task'
unload_service_name = '/task_manager_node/unload_task'

loading = True

def load(plugin, name, priority):
    rospy.wait_for_service(load_service_name, timeout=10.0)
    success = False
    try:
        load_task = rospy.ServiceProxy(load_service_name, TaskInfo)
        req = TaskInfoRequest()
        req.plugin = plugin
        req.name = name
        req.priority = priority
        res = load_task(req)
        success = res.success
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    return success

def unload(name):
    rospy.wait_for_service(unload_service_name, timeout=10.0)
    success = False
    try:
        unload_task = rospy.ServiceProxy(unload_service_name, TaskName)
        req = TaskNameRequest()
        req.name = name
        res = unload_task(req)
        success = res.success
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    return success

def usage():
    return "Load and unload WoLF navigation task plugins:\n  -To load:   %s [plugin name priority]\n  -To unload: %s [name]"%(sys.argv[0],sys.argv[0])


if __name__ == "__main__":
    if len(sys.argv) == 4:
        plugin = sys.argv[1]
        name = sys.argv[2]
        priority = int(sys.argv[3])
        loading = True
    elif len(sys.argv) == 2:
        name = sys.argv[1]
        loading = False
    else:
        print(usage())
        sys.exit(1)
    if loading:
        print("Loading %s with name %s and priority %i"%(plugin, name, priority))
        if load(plugin, name, priority):
            print("Plugin successfully loaded")
            sys.exit(0)
        else:
            print("Plugin not loaded")
            sys.exit(1)
    else:
        print("Unloading task %s "%(name))
        if unload(name):
            print("Plugin successfully unloaded")
            sys.exit(0)
        else:
            print("Can not unload plugin")
            sys.exit(1)

