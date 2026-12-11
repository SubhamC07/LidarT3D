#!/usr/bin/env python3
"""Single-crank control for the coupled four-bar visualization."""
import math
import tkinter as tk
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class CrankControl(Node):
    def __init__(self):
        super().__init__('nodding_lidar_crank_control')
        self.pub = self.create_publisher(Float64, 'crank_angle_command', 10)

    def set_angle(self, degrees):
        msg = Float64()
        msg.data = math.radians(float(degrees))
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CrankControl()
    root = tk.Tk()
    root.title('Nodding lidar — single motor crank')
    tk.Label(root, text='Motor crank angle (relative to neutral)', padx=20, pady=10).pack()
    tk.Scale(root, from_=0, to=360, resolution=0.25, orient=tk.HORIZONTAL,
             length=450, command=node.set_angle).pack(padx=20, pady=10)
    tk.Label(root, text='Rocker and coupler follow automatically.').pack(pady=10)

    def spin_once():
        if rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            root.after(20, spin_once)
        else:
            root.quit()

    root.after(20, spin_once)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
