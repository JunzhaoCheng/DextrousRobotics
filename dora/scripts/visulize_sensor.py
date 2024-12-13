import rospy
import matplotlib.pyplot as plt
from geometry_msgs.msg import Wrench
from collections import deque
import numpy as np

class Visualiser:
    def __init__(self):
        self.fig, self.ax = plt.subplots()
        self.force_x_data = deque(maxlen=100)  # Buffer for force x-component data
        self.force_y_data = deque(maxlen=100)  # Buffer for force y-component data
        self.torque_z_data = deque(maxlen=100)  # Buffer for torque z-component data
        self.time_data = deque(maxlen=100)  # Buffer for time data
        self.ln_force, = self.ax.plot([], [], 'r-', label='Force X')
        self.ln_torque, = self.ax.plot([], [], 'b-', label='Torque Z')
        self.ax.legend()

    def plot_init(self):
        self.ax.set_xlim(0, 10)  # Adjust the limits based on your data
        self.ax.set_ylim(-10, 10)  # Adjust the limits based on your data
        return self.ln_force, self.ln_torque

    def wrench_callback(self, msg):
        # Extract force and torque components
        force_x = msg.force.x
        force_y = msg.force.y
        torque_z = msg.torque.z

        # Append data to buffers
        self.force_x_data.append(force_x)
        self.force_y_data.append(force_y)
        self.torque_z_data.append(torque_z)
        self.time_data.append(rospy.get_time())  # Record current time

        # Update the plot
        self.update_plot()

    def update_plot(self):
        self.ln_force.set_data(self.time_data, self.force_x_data)
        self.ln_torque.set_data(self.time_data, self.torque_z_data)
        self.ax.relim()  # Update the limits of the axes
        self.ax.autoscale_view()  # Autoscale the view
        plt.draw()
        plt.pause(0.001)

def main():
    rospy.init_node('wrench_visual_node')
    vis = Visualiser()
    sub = rospy.Subscriber('/force_sensor_data', Wrench, vis.wrench_callback)
    ani = vis.fig.canvas.new_timer(interval=100)  # Timer for updating the plot
    ani.add_callback(vis.update_plot)
    ani.start()
    plt.show()

if __name__ == "__main__":
    main()
