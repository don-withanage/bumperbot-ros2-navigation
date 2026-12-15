import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionServer
from bumperbot_msgs.action import Fibonacci

class SimpleActionServer(Node):
    def __init__(self):
        super().__init__("simple_action_server")

        # We had to update bumperbot_msgs and created action folder and then Fibonacci file inside it
        # then updated the package.xml and cmakelists and last Fibonacci was added to the action server here
        # thats the second parameter and it is used as the interface to interacte with the server
        self.action_server = ActionServer(self, Fibonacci, "fibonacci", self.goalCallBack)
        self.get_logger().info("Starting the action server")

    def goalCallBack(self, goal_handle):
        self.get_logger().info("Rcieved goal request with order %d" % goal_handle.request.order)
        # Here we create an instance of a Fibonacci msg that we created earlier in bumperbot_msgs Fibonacci.action
        feedback_msg = Fibonacci.Feedback()
        # This is the first 2 elements of fibonacci sequence
        feedback_msg.partial_sequence = [0, 1]

        for i in range(1, goal_handle.request.order):
            # Summed i element and previous one together
            feedback_msg.partial_sequence.append(feedback_msg.partial_sequence[i] + feedback_msg.partial_sequence[i-1])
            # Prints the array
            self.get_logger().info("Feedback: {0}".format(feedback_msg.partial_sequence))
            goal_handle.publish_feedback(feedback_msg)
            # pause the loop for 1 second
            time.sleep(1)

        goal_handle.succeed()
        result = Fibonacci.Result()
        result.sequence = feedback_msg.partial_sequence
        return result

def main():
    rclpy.init()
    simple_action_server = SimpleActionServer()
    rclpy.spin(simple_action_server)
    rclpy.shutdown()

if __name__ == "__main__":
    main()


