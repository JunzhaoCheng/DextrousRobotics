#!/usr/bin/env python
import numpy as np
from pymodbus.client.sync import ModbusTcpClient as ModbusClient
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadDecoder
import actionlib
import numpy as np

import control_msgs.msg
from geometry_msgs.msg import Wrench

import rospy
def validator_int16(instance):
    if not instance.isError():
        '''.isError() implemented in pymodbus 1.4.0 and above.'''
        decoder = BinaryPayloadDecoder.fromRegisters(
            instance.registers,
            byteorder=Endian.Big, wordorder=Endian.Little
        )
        return float('{0:.2f}'.format(decoder.decode_16bit_int()))

    else:
        # Error handling.
        print("Error: Connection to the registers could not be established.")
        return None

#------------------------------------------------------------------------------------------------------------------#
# Get all the sensor readings (6 values) and combine them into a state vector x:

def publish_FT(left_pub,right_pub): #get the tangential force values 
    global client
    
    left_ft_msg = Wrench() # TODO: Update to be WrenchStamped
    right_ft_msg = Wrench()
    
    left_ft_msg.force.x = abs(validator_int16(client.read_holding_registers(259, 1, unit=65)))/10
    left_ft_msg.force.y = abs(validator_int16(client.read_holding_registers(260, 1, unit=65)))/10
    left_ft_msg.force.z = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10    
    left_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(262, 1, unit=65)))/100
    left_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(263, 1, unit=65)))/100
    left_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/100 
    
    right_ft_msg.force.x  = abs(validator_int16(client.read_holding_registers(268, 1, unit=65)))/10 #divide by 10 for conversion from sensor units to usable units
    right_ft_msg.force.y  = abs(validator_int16(client.read_holding_registers(269, 1, unit=65)))/10
    right_ft_msg.force.z  = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    right_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(271, 1, unit=65)))/100
    right_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(272, 1, unit=65)))/100
    right_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/100 
    
    left_pub.publish(left_ft_msg)
    right_pub.publish(right_ft_msg)
    
    # FtR = np.sqrt(FxR**2 + FyR**2) #computing the value from right and left sensors
    # FtL = np.sqrt(FxL**2 + FyL**2) ##computing the value from right and left sensors

    # Ft = (FtR+FtL)/2

    # return (Ft+0.05)  #calibration parameter


def getFn():  #get the normal force
    global client
    FnR = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    FnL = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10

    Fn = (FnR+FnL)/2  #combine the right and left sensor readings

    return (abs(Fn)) 

def getTz(): #get the torque
 
    TzR = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/10
    TzL = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/10
    Tz = (TzR+TzL)/2 #combine the right and left sensor readings

    return (Tz+0.05)  #calibration parameter


# Get current width

def getCurrentWidth():  #get the width of the gripper
    global client

    current_width = (validator_int16(client.read_holding_registers(280, 1, unit=65)))

    return (current_width/10)  # divide by 10 to convert values from griper software to usable units

#------------------------------------------------------------------------------------------------------------------#
# Operate gripper with desired width and force
def operate_gripper(grip_width_mm, grip_force_N):  #arguements- griper width and gripper force
    global client

    # 1 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1:  #keeping running this while loop until the gripper becomes free
        isBusy = client.read_holding_registers(281, 1, unit=65)

    # 2 set target width and force in registers, multiply with ten to convert it to data that the gripper understands
    client.write_register(3, int(grip_width_mm*10), unit=65)
    client.write_register(2, int(grip_force_N*10), unit=65)
    # 3 execute gripper command
    client.write_register(4, 1, unit=65)
    # Save the force passed

    # 4 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1: #keeping running this while loop until the gripper becomes free *****why?
        isBusy = client.read_holding_registers(281, 1, unit=65)

    return True

class GripperControlAction(object):
    # create messages that are used to publish feedback/result
    _feedback = control_msgs.msg.GripperCommandFeedback()
    _result = control_msgs.msg.GripperCommandResult()
    _goal = control_msgs.msg.GripperCommandGoal()

    def __init__(self):
        box_ip = "192.168.1.1"  # O#!/usr/bin/env python
import numpy as np
from pymodbus.client.sync import ModbusTcpClient as ModbusClient
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadDecoder
import actionlib
import numpy as np

import control_msgs.msg
from geometry_msgs.msg import Wrench

import rospy
def validator_int16(instance):
    if not instance.isError():
        '''.isError() implemented in pymodbus 1.4.0 and above.'''
        decoder = BinaryPayloadDecoder.fromRegisters(
            instance.registers,
            byteorder=Endian.Big, wordorder=Endian.Little
        )
        return float('{0:.2f}'.format(decoder.decode_16bit_int()))

    else:
        # Error handling.
        print("Error: Connection to the registers could not be established.")
        return None

#------------------------------------------------------------------------------------------------------------------#
# Get all the sensor readings (6 values) and combine them into a state vector x:

def publish_FT(left_pub,right_pub): #get the tangential force values 
    global client
    
    left_ft_msg = Wrench() # TODO: Update to be WrenchStamped
    right_ft_msg = Wrench()
    
    left_ft_msg.force.x = abs(validator_int16(client.read_holding_registers(259, 1, unit=65)))/10
    left_ft_msg.force.y = abs(validator_int16(client.read_holding_registers(260, 1, unit=65)))/10
    left_ft_msg.force.z = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10    
    left_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(262, 1, unit=65)))/100
    left_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(263, 1, unit=65)))/100
    left_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/100 
    
    right_ft_msg.force.x  = abs(validator_int16(client.read_holding_registers(268, 1, unit=65)))/10 #divide by 10 for conversion from sensor units to usable units
    right_ft_msg.force.y  = abs(validator_int16(client.read_holding_registers(269, 1, unit=65)))/10
    right_ft_msg.force.z  = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    right_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(271, 1, unit=65)))/100
    right_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(272, 1, unit=65)))/100
    right_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/100 
    
    left_pub.publish(left_ft_msg)
    right_pub.publish(right_ft_msg)
    
    # FtR = np.sqrt(FxR**2 + FyR**2) #computing the value from right and left sensors
    # FtL = np.sqrt(FxL**2 + FyL**2) ##computing the value from right and left sensors

    # Ft = (FtR+FtL)/2

    # return (Ft+0.05)  #calibration parameter


def getFn():  #get the normal force
    global client
    FnR = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    FnL = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10

    Fn = (FnR+FnL)/2  #combine the right and left sensor readings

    return (abs(Fn)) 

def getTz(): #get the torque
 
    TzR = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/10
    TzL = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/10
    Tz = (TzR+TzL)/2 #combine the right and left sensor readings

    return (Tz+0.05)  #calibration parameter


# Get current width

def getCurrentWidth():  #get the width of the gripper
    global client

    current_width = (validator_int16(client.read_holding_registers(280, 1, unit=65)))

    return (current_width/10)  # divide by 10 to convert values from griper software to usable units

#------------------------------------------------------------------------------------------------------------------#
# Operate gripper with desired width and force
def operate_gripper(grip_width_mm, grip_force_N):  #arguements- griper width and gripper force
    global client#!/usr/bin/env python
import numpy as np
from pymodbus.client.sync import ModbusTcpClient as ModbusClient
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadDecoder
import actionlib
import numpy as np

import control_msgs.msg
from geometry_msgs.msg import Wrench

import rospy
def validator_int16(instance):
    if not instance.isError():
        '''.isError() implemented in pymodbus 1.4.0 and above.'''
        decoder = BinaryPayloadDecoder.fromRegisters(
            instance.registers,
            byteorder=Endian.Big, wordorder=Endian.Little
        )
        return float('{0:.2f}'.format(decoder.decode_16bit_int()))

    else:
        # Error handling.
        print("Error: Connection to the registers could not be established.")
        return None

#------------------------------------------------------------------------------------------------------------------#
# Get all the sensor readings (6 values) and combine them into a state vector x:

def publish_FT(left_pub,right_pub): #get the tangential force values 
    global client
    
    left_ft_msg = Wrench() # TODO: Update to be WrenchStamped
    right_ft_msg = Wrench()
    
    left_ft_msg.force.x = abs(validator_int16(client.read_holding_registers(259, 1, unit=65)))/10
    left_ft_msg.force.y = abs(validator_int16(client.read_holding_registers(260, 1, unit=65)))/10
    left_ft_msg.force.z = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10    
    left_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(262, 1, unit=65)))/100
    left_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(263, 1, unit=65)))/100
    left_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/100 
    
    right_ft_msg.force.x  = abs(validator_int16(client.read_holding_registers(268, 1, unit=65)))/10 #divide by 10 for conversion from sensor units to usable units
    right_ft_msg.force.y  = abs(validator_int16(client.read_holding_registers(269, 1, unit=65)))/10
    right_ft_msg.force.z  = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    right_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(271, 1, unit=65)))/100
    right_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(272, 1, unit=65)))/100
    right_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/100 
    
    left_pub.publish(left_ft_msg)
    right_pub.publish(right_ft_msg)
    
    # FtR = np.sqrt(FxR**2 + FyR**2) #computing the value from right and left sensors
    # FtL = np.sqrt(FxL**2 + FyL**2) ##computing the value from right and left sensors

    # Ft = (FtR+FtL)/2

    # return (Ft+0.05)  #calibration parameter


def getFn():  #get the normal force
    global client
    FnR = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    FnL = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10

    Fn = (FnR+FnL)/2  #combine the right and left sensor readings

    return (abs(Fn)) 

def getTz(): #get the torque
 
    TzR = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/10
    TzL = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/10
    Tz = (TzR+TzL)/2 #combine the right and left sensor readings

    return (Tz+0.05)  #calibration parameter


# Get current width

def getCurrentWidth():  #get the width of the gripper
    global client

    current_width = (validator_int16(client.read_holding_registers(280, 1, unit=65)))

    return (current_width/10)  # divide by 10 to convert values from griper software to usable units

#------------------------------------------------------------------------------------------------------------------#
# Operate gripper with desired width and force
def operate_gripper(grip_width_mm, grip_force_N):  #arguements- griper width and gripper force
    global client

    # 1 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1:  #keeping running this while loop until the gripper becomes free
        isBusy = client.read_holding_registers(281, 1, unit=65)

    # 2 set target width and force in registers, multiply with ten to convert it to data that the gripper understands
    client.write_register(3, int(grip_width_mm*10), unit=65)
    client.write_register(2, int(grip_force_N*10), unit=65)
    # 3 execute gripper command
    client.write_register(4, 1, unit=65)
    # Save the force passed

    # 4 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1: #keeping running this while loop until the gripper becomes free *****why?
        isBusy = client.read_holding_registers(281, 1, unit=65)

    return True

class GripperControlAction(object):
    # create messages that are used to publish feedback/result
    _feedback = control_msgs.msg.GripperCommandFeedback()
    _result = control_msgs.msg.GripperCommandResult()
    _goal = control_msgs.msg.GripperCommandGoal()

    def __init__(self):#!/usr/bin/env python
import numpy as np
from pymodbus.client.sync import ModbusTcpClient as ModbusClient
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadDecoder
import actionlib
import numpy as np

import control_msgs.msg
from geometry_msgs.msg import Wrench

import rospy
def validator_int16(instance):
    if not instance.isError():
        '''.isError() implemented in pymodbus 1.4.0 and above.'''
        decoder = BinaryPayloadDecoder.fromRegisters(
            instance.registers,
            byteorder=Endian.Big, wordorder=Endian.Little
        )
        return float('{0:.2f}'.format(decoder.decode_16bit_int()))

    else:
        # Error handling.
        print("Error: Connection to the registers could not be established.")
        return None

#------------------------------------------------------------------------------------------------------------------#
# Get all the sensor readings (6 values) and combine them into a state vector x:

def publish_FT(left_pub,right_pub): #get the tangential force values 
    global client
    
    left_ft_msg = Wrench() # TODO: Update to be WrenchStamped
    right_ft_msg = Wrench()
    
    left_ft_msg.force.x = abs(validator_int16(client.read_holding_registers(259, 1, unit=65)))/10
    left_ft_msg.force.y = abs(validator_int16(client.read_holding_registers(260, 1, unit=65)))/10
    left_ft_msg.force.z = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10    
    left_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(262, 1, unit=65)))/100
    left_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(263, 1, unit=65)))/100
    left_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/100 
    
    right_ft_msg.force.x  = abs(validator_int16(client.read_holding_registers(268, 1, unit=65)))/10 #divide by 10 for conversion from sensor units to usable units
    right_ft_msg.force.y  = abs(validator_int16(client.read_holding_registers(269, 1, unit=65)))/10
    right_ft_msg.force.z  = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    right_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(271, 1, unit=65)))/100
    right_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(272, 1, unit=65)))/100
    right_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/100 
    
    left_pub.publish(left_ft_msg)
    right_pub.publish(right_ft_msg)
    
    # FtR = np.sqrt(FxR**2 + FyR**2) #computing the value from right and left sensors
    # FtL = np.sqrt(FxL**2 + FyL**2) ##computing the value from right and left sensors

    # Ft = (FtR+FtL)/2#!/usr/bin/env python
import numpy as np
from pymodbus.client.sync import ModbusTcpClient as ModbusClient
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadDecoder
import actionlib
import numpy as np

import control_msgs.msg
from geometry_msgs.msg import Wrench

import rospy
def validator_int16(instance):
    if not instance.isError():
        '''.isError() implemented in pymodbus 1.4.0 and above.'''
        decoder = BinaryPayloadDecoder.fromRegisters(
            instance.registers,
            byteorder=Endian.Big, wordorder=Endian.Little
        )
        return float('{0:.2f}'.format(decoder.decode_16bit_int()))

    else:
        # Error handling.
        print("Error: Connection to the registers could not be established.")
        return None

#------------------------------------------------------------------------------------------------------------------#
# Get all the sensor readings (6 values) and combine them into a state vector x:

def publish_FT(left_pub,right_pub): #get the tangential force values 
    global client
    
    left_ft_msg = Wrench() # TODO: Update to be WrenchStamped
    right_ft_msg = Wrench()
    
    left_ft_msg.force.x = abs(validator_int16(client.read_holding_registers(259, 1, unit=65)))/10
    left_ft_msg.force.y = abs(validator_int16(client.read_holding_registers(260, 1, unit=65)))/10
    left_ft_msg.force.z = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10    
    left_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(262, 1, unit=65)))/100
    left_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(263, 1, unit=65)))/100
    left_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/100 
    
    right_ft_msg.force.x  = abs(validator_int16(client.read_holding_registers(268, 1, unit=65)))/10 #divide by 10 for conversion from sensor units to usable units
    right_ft_msg.force.y  = abs(validator_int16(client.read_holding_registers(269, 1, unit=65)))/10
    right_ft_msg.force.z  = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    right_ft_msg.torque.x = abs(validator_int16(client.read_holding_registers(271, 1, unit=65)))/100
    right_ft_msg.torque.y = abs(validator_int16(client.read_holding_registers(272, 1, unit=65)))/100
    right_ft_msg.torque.z = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/100 
    
    left_pub.publish(left_ft_msg)
    right_pub.publish(right_ft_msg)
    
    # FtR = np.sqrt(FxR**2 + FyR**2) #computing the value from right and left sensors
    # FtL = np.sqrt(FxL**2 + FyL**2) ##computing the value from right and left sensors

    # Ft = (FtR+FtL)/2

    # return (Ft+0.05)  #calibration parameter


def getFn():  #get the normal force
    global client
    FnR = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    FnL = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10

    Fn = (FnR+FnL)/2  #combine the right and left sensor readings

    return (abs(Fn)) 

def getTz(): #get the torque
 
    TzR = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/10
    TzL = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/10
    Tz = (TzR+TzL)/2 #combine the right and left sensor readings

    return (Tz+0.05)  #calibration parameter


# Get current width

def getCurrentWidth():  #get the width of the gripper
    global client

    current_width = (validator_int16(client.read_holding_registers(280, 1, unit=65)))

    return (current_width/10)  # divide by 10 to convert values from griper software to usable units

#------------------------------------------------------------------------------------------------------------------#
# Operate gripper with desired width and force
def operate_gripper(grip_width_mm, grip_force_N):  #arguements- griper width and gripper force
    global client

    # 1 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1:  #keeping running this while loop until the gripper becomes free
        isBusy = client.read_holding_registers(281, 1, unit=65)

    # 2 set target width and force in registers, multiply with ten to convert it to data that the gripper understands
    client.write_register(3, int(grip_width_mm*10), unit=65)
    client.write_register(2, int(grip_force_N*10), unit=65)
    # 3 execute gripper command
    client.write_register(4, 1, unit=65)
    # Save the force passed

    # 4 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1: #keeping running this while loop until the gripper becomes free *****why?
        isBusy = client.read_holding_registers(281, 1, unit=65)

    return True

class GripperControlAction(object):
    # create messages that are used to publish feedback/result
    _feedback = control_msgs.msg.GripperCommandFeedback()
    _result = control_msgs.msg.GripperCommandResult()
    _goal = control_msgs.msg.GripperCommandGoal()

    def __init__(self):
        box_ip = "192.168.1.1"  # OnRobot computebox IP address
        global client
        client = ModbusClient(box_ip, port=502)  # Creates a client in this program that uses the box ip and port 502 (as per standard for modbus)
        return_val = client.connect()  # Tries to connect to the computebox
        print("Established connection to compute box?: ", return_val)  # prints in console if a connection is established
        if return_val:
            # init publishers
            print("Connection established")
        else:
            print("Catastrophic error please check yo self!!")
        self._action_name = "/rg2_gripper/gripper_action"
        self._as = actionlib.SimpleActionServer(self._action_name, control_msgs.msg.GripperCommandAction, execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

    def execute_cb(self, goal):
        # helper variables
        r = rospy.Rate(1)
        success = True

        # publish info to the console for the user
        rospy.loginfo('%s: Executing, goal %f' % (self._action_name, goal.command.position))
        operate_gripper(goal.command.position,goal.command.max_effort)
        if success:
            self._result.position = self._feedback.position
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)

if __name__ == '__main__':
    rospy.init_node('Gripper_Server')
    gripper_control_action_server = GripperControlAction()
    left_ft_publisher = rospy.Publisher('/rg2_gripper/left_FT', Wrench, queue_size=1)
    right_ft_publisher = rospy.Publisher('/rg2_gripper/right_FT', Wrench, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        publish_FT(left_ft_publisher,right_ft_publisher)
        rate.sleep()

    # return (Ft+0.05)  #calibration parameter


def getFn():  #get the normal force
    global client
    FnR = abs(validator_int16(client.read_holding_registers(270, 1, unit=65)))/10
    FnL = abs(validator_int16(client.read_holding_registers(261, 1, unit=65)))/10

    Fn = (FnR+FnL)/2  #combine the right and left sensor readings

    return (abs(Fn)) 

def getTz(): #get the torque
 
    TzR = abs(validator_int16(client.read_holding_registers(273, 1, unit=65)))/10
    TzL = abs(validator_int16(client.read_holding_registers(264, 1, unit=65)))/10
    Tz = (TzR+TzL)/2 #combine the right and left sensor readings

    return (Tz+0.05)  #calibration parameter


# Get current width

def getCurrentWidth():  #get the width of the gripper
    global client

    current_width = (validator_int16(client.read_holding_registers(280, 1, unit=65)))

    return (current_width/10)  # divide by 10 to convert values from griper software to usable units

#------------------------------------------------------------------------------------------------------------------#
# Operate gripper with desired width and force
def operate_gripper(grip_width_mm, grip_force_N):  #arguements- griper width and gripper force
    global client

    # 1 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1:  #keeping running this while loop until the gripper becomes free
        isBusy = client.read_holding_registers(281, 1, unit=65)

    # 2 set target width and force in registers, multiply with ten to convert it to data that the gripper understands
    client.write_register(3, int(grip_width_mm*10), unit=65)
    client.write_register(2, int(grip_force_N*10), unit=65)
    # 3 execute gripper command
    client.write_register(4, 1, unit=65)
    # Save the force passed

    # 4 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1: #keeping running this while loop until the gripper becomes free *****why?
        isBusy = client.read_holding_registers(281, 1, unit=65)

    return True

class GripperControlAction(object):
    # create messages that are used to publish feedback/result
    _feedback = control_msgs.msg.GripperCommandFeedback()
    _result = control_msgs.msg.GripperCommandResult()
    _goal = control_msgs.msg.GripperCommandGoal()

    def __init__(self):
        box_ip = "192.168.1.1"  # OnRobot computebox IP address
        global client
        client = ModbusClient(box_ip, port=502)  # Creates a client in this program that uses the box ip and port 502 (as per standard for modbus)
        return_val = client.connect()  # Tries to connect to the computebox
        print("Established connection to compute box?: ", return_val)  # prints in console if a connection is established
        if return_val:
            # init publishers
            print("Connection established")
        else:
            print("Catastrophic error please check yo self!!")
        self._action_name = "/rg2_gripper/gripper_action"
        self._as = actionlib.SimpleActionServer(self._action_name, control_msgs.msg.GripperCommandAction, execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

    def execute_cb(self, goal):
        # helper variables
        r = rospy.Rate(1)
        success = True

        # publish info to the console for the user
        rospy.loginfo('%s: Executing, goal %f' % (self._action_name, goal.command.position))
        operate_gripper(goal.command.position,goal.command.max_effort)
        if success:
            self._result.position = self._feedback.position
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)

if __name__ == '__main__':
    rospy.init_node('Gripper_Server')
    gripper_control_action_server = GripperControlAction()
    left_ft_publisher = rospy.Publisher('/rg2_gripper/left_FT', Wrench, queue_size=1)
    right_ft_publisher = rospy.Publisher('/rg2_gripper/right_FT', Wrench, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        publish_FT(left_ft_publisher,right_ft_publisher)
        rate.sleep()
        box_ip = "192.168.1.1"  # OnRobot computebox IP address
        global client
        client = ModbusClient(box_ip, port=502)  # Creates a client in this program that uses the box ip and port 502 (as per standard for modbus)
        return_val = client.connect()  # Tries to connect to the computebox
        print("Established connection to compute box?: ", return_val)  # prints in console if a connection is established
        if return_val:
            # init publishers
            print("Connection established")
        else:
            print("Catastrophic error please check yo self!!")
        self._action_name = "/rg2_gripper/gripper_action"
        self._as = actionlib.SimpleActionServer(self._action_name, control_msgs.msg.GripperCommandAction, execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

    def execute_cb(self, goal):
        # helper variables
        r = rospy.Rate(1)
        success = True

        # publish info to the console for the user
        rospy.loginfo('%s: Executing, goal %f' % (self._action_name, goal.command.position))
        operate_gripper(goal.command.position,goal.command.max_effort)
        if success:
            self._result.position = self._feedback.position
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)

if __name__ == '__main__':
    rospy.init_node('Gripper_Server')
    gripper_control_action_server = GripperControlAction()
    left_ft_publisher = rospy.Publisher('/rg2_gripper/left_FT', Wrench, queue_size=1)
    right_ft_publisher = rospy.Publisher('/rg2_gripper/right_FT', Wrench, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        publish_FT(left_ft_publisher,right_ft_publisher)
        rate.sleep()

    # 1 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1:  #keeping running this while loop until the gripper becomes free
        isBusy = client.read_holding_registers(281, 1, unit=65)

    # 2 set target width and force in registers, multiply with ten to convert it to data that the gripper understands
    client.write_register(3, int(grip_width_mm*10), unit=65)
    client.write_register(2, int(grip_force_N*10), unit=65)
    # 3 execute gripper command
    client.write_register(4, 1, unit=65)
    # Save the force passed

    # 4 wait for gripper to not be busy
    isBusy = client.read_holding_registers(281, 1, unit=65)
    while isBusy == 1: #keeping running this while loop until the gripper becomes free *****why?
        isBusy = client.read_holding_registers(281, 1, unit=65)

    return True

class GripperControlAction(object):
    # create messages that are used to publish feedback/result
    _feedback = control_msgs.msg.GripperCommandFeedback()
    _result = control_msgs.msg.GripperCommandResult()
    _goal = control_msgs.msg.GripperCommandGoal()

    def __init__(self):
        box_ip = "192.168.1.1"  # OnRobot computebox IP address
        global client
        client = ModbusClient(box_ip, port=502)  # Creates a client in this program that uses the box ip and port 502 (as per standard for modbus)
        return_val = client.connect()  # Tries to connect to the computebox
        print("Established connection to compute box?: ", return_val)  # prints in console if a connection is established
        if return_val:
            # init publishers
            print("Connection established")
        else:
            print("Catastrophic error please check yo self!!")
        self._action_name = "/rg2_gripper/gripper_action"
        self._as = actionlib.SimpleActionServer(self._action_name, control_msgs.msg.GripperCommandAction, execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

    def execute_cb(self, goal):
        # helper variables
        r = rospy.Rate(1)
        success = True

        # publish info to the console for the user
        rospy.loginfo('%s: Executing, goal %f' % (self._action_name, goal.command.position))
        operate_gripper(goal.command.position,goal.command.max_effort)
        if success:
            self._result.position = self._feedback.position
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)

if __name__ == '__main__':
    rospy.init_node('Gripper_Server')
    gripper_control_action_server = GripperControlAction()
    left_ft_publisher = rospy.Publisher('/rg2_gripper/left_FT', Wrench, queue_size=1)
    right_ft_publisher = rospy.Publisher('/rg2_gripper/right_FT', Wrench, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        publish_FT(left_ft_publisher,right_ft_publisher)
        rate.sleep()nRobot computebox IP address
        global client
        client = ModbusClient(box_ip, port=502)  # Creates a client in this program that uses the box ip and port 502 (as per standard for modbus)
        return_val = client.connect()  # Tries to connect to the computebox
        print("Established connection to compute box?: ", return_val)  # prints in console if a connection is established
        if return_val:
            # init publishers
            print("Connection established")
        else:
            print("Catastrophic error please check yo self!!")
        self._action_name = "/rg2_gripper/gripper_action"
        self._as = actionlib.SimpleActionServer(self._action_name, control_msgs.msg.GripperCommandAction, execute_cb=self.execute_cb, auto_start=False)
        self._as.start()

    def execute_cb(self, goal):
        # helper variables
        r = rospy.Rate(1)
        success = True

        # publish info to the console for the user
        rospy.loginfo('%s: Executing, goal %f' % (self._action_name, goal.command.position))
        operate_gripper(goal.command.position,goal.command.max_effort)
        if success:
            self._result.position = self._feedback.position
            rospy.loginfo('%s: Succeeded' % self._action_name)
            self._as.set_succeeded(self._result)

if __name__ == '__main__':
    rospy.init_node('Gripper_Server')
    gripper_control_action_server = GripperControlAction()
    left_ft_publisher = rospy.Publisher('/rg2_gripper/left_FT', Wrench, queue_size=1)
    right_ft_publisher = rospy.Publisher('/rg2_gripper/right_FT', Wrench, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        publish_FT(left_ft_publisher,right_ft_publisher)
        rate.sleep()
