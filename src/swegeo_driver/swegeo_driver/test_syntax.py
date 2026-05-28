import rclpy
try:
    from rtd100_driver import rtd100_driver
    print("Import successful")
    rclpy.init()
    node = rtd100_driver()
    print("Instantiation successful")
    print(f"Default Binary Mode: {node.isBinary}")
    node.destroy_node()
    rclpy.shutdown()
except Exception as e:
    print(f"Error: {e}")
