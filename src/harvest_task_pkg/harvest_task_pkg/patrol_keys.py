"""Optional terminal client; never opens hardware or owns a control state."""
import select
import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main(args=None):
    if not sys.stdin.isatty():
        raise RuntimeError('Run patrol_keys in a terminal')
    # Keep the context alive long enough to send a stop on terminal Ctrl+C.
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=Node('patrol_keys')
    publisher=node.create_publisher(String,'/patrol/key',1)
    stationary_client=node.create_client(Trigger,'/patrol/confirm_stationary')
    stationary_future=None
    previous=termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print('f=confirm fixed/stationary base; s=start; h=observe clicked fruit (5s/view); '
        'c=return after aim confirmed; b=return after no aim; Space=stop; r=clear; q=stop and quit',flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.03)
            if stationary_future is not None and stationary_future.done():
                try:
                    response=stationary_future.result()
                    print(f"confirm_stationary: success={response.success} message={response.message}",flush=True)
                except Exception as exc:
                    print(f'confirm_stationary call failed: {exc}',flush=True)
                stationary_future=None
            if select.select([sys.stdin],[],[],0)[0]:
                key=sys.stdin.read(1)
                if key.lower()=='q':
                    publisher.publish(String(data=' '))
                    rclpy.spin_once(node,timeout_sec=.1)
                    break
                if key.lower()=='f':
                    if stationary_future is not None:
                        print('confirm_stationary request is still pending',flush=True)
                    elif not stationary_client.service_is_ready():
                        print('/patrol/confirm_stationary is unavailable; start the patrol launch first',flush=True)
                    else:
                        stationary_future=stationary_client.call_async(Trigger.Request())
                        print('confirm_stationary request sent',flush=True)
                    continue
                if key.lower() in ('s','c','r','h','b') or key==' ':
                    publisher.publish(String(data=key.lower()))
    except KeyboardInterrupt:
        publisher.publish(String(data=' '))
        rclpy.spin_once(node,timeout_sec=.1)
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,previous)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
