#!/usr/bin/env python3
"""Autonomous reference path only; no legacy evaluator or metrics."""
import math
import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.action import ActionClient
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus


class ReferenceTask(Node):
    def __init__(self):
        super().__init__('local_task')
        self.xy=self.declare_parameter('path_xy',Parameter.Type.DOUBLE_ARRAY).value or []
        self.declare_parameter('timeout',120.)
        self.spacing=0.05
        self.frame=self.declare_parameter('global_frame','odom').value
        odom=self.declare_parameter('odom_topic','/odom').value
        topic=self.declare_parameter('path_topic','/experiment/path').value
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # desired path (latched, so RViz started later still shows it) and the executed trail
        self.pub=self.create_publisher(Path,topic,latched)
        self.trail_pub=self.create_publisher(Path,self.declare_parameter('actual_path_topic','/experiment/actual_path').value,latched)
        self.trail=Path();self.trail.header.frame_id=self.frame
        self.client=ActionClient(self,FollowPath,'/reference/follow_path')
        self.have_odom=False;self.sent=False;self.retry_at=None
        # experiments: send the path only once the bag recorder subscribes, so the
        # recording contains the whole run from the start pose
        self.wait_for_recorder=self.declare_parameter('wait_for_recorder',False).value
        # experiments: fixed simulator start time (0 = start as soon as ready). Without it the
        # start depended on when the recorder subscribed (wall-clock startup), 2.8-15.8 s sim in
        # step 3, so the two methods of a pair met the humans at different points of their walk.
        self.start_sim_time=float(self.declare_parameter('start_sim_time',0.0).value)
        self.start_logged=False
        self.sub=self.create_subscription(Odometry,odom,self.odom,10)
        self.timer=self.create_timer(.05,self.tick)
    def odom(self,msg):
        self.have_odom=msg.header.frame_id==self.frame
        if not (self.have_odom and self.sent):return
        p=msg.pose.pose.position;last=self.trail.poses[-1].pose.position if self.trail.poses else None
        if last is None or math.hypot(p.x-last.x,p.y-last.y)>=0.05:
            pose=PoseStamped();pose.header=msg.header;pose.pose=msg.pose.pose
            self.trail.poses.append(pose);self.trail.header.stamp=msg.header.stamp;self.trail_pub.publish(self.trail)
    def tick(self):
        if self.sent or not self.have_odom or not self.client.server_is_ready():return
        if self.wait_for_recorder and not self.recorder_ready():return
        if self.retry_at is not None and self.get_clock().now()<self.retry_at:return
        now=self.get_clock().now().nanoseconds*1e-9
        if now<self.start_sim_time:return
        if not self.start_logged:
            self.start_logged=True
            late=now-self.start_sim_time if self.start_sim_time>0 else 0.0
            log=self.get_logger().warning if late>0.5 else self.get_logger().info
            log(f'Reference start: sim t={now:.2f} s (target {self.start_sim_time:.2f} s, late {late:.2f} s)')
        if len(self.xy)<4 or len(self.xy)%2:raise ValueError('path_xy requires at least two points')
        path=Path();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg()
        # RPP needs a dense path: with sparse waypoints the pruned start point
        # can sit behind the robot yet beyond the lookahead, and RPP then turns
        # around toward it.
        pts=[(float(self.xy[i]),float(self.xy[i+1])) for i in range(0,len(self.xy),2)]
        for (x0,y0),(x1,y1) in zip(pts,pts[1:]):
            yaw=math.atan2(y1-y0,x1-x0);steps=max(1,math.ceil(math.hypot(x1-x0,y1-y0)/self.spacing))
            for s in range(steps):
                self.add_pose(path,x0+(x1-x0)*s/steps,y0+(y1-y0)*s/steps,yaw)
        self.add_pose(path,*pts[-1],yaw)
        goal=FollowPath.Goal();goal.path=path;goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
        self.pub.publish(path);self.sent=True
        future=self.client.send_goal_async(goal);future.add_done_callback(self.accepted)
    def recorder_ready(self):
        topic=self.trail_pub.topic_name
        ready=any('record' in info.node_name for info in self.get_subscriptions_info_by_topic(topic))
        if ready and not getattr(self,'_logged',False):
            self._logged=True;self.get_logger().info('Bag recorder subscribed; sending the reference path')
        return ready
    @staticmethod
    def add_pose(path,x,y,yaw):
        pose=PoseStamped();pose.header=path.header
        pose.pose.position.x=x;pose.pose.position.y=y
        pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2);path.poses.append(pose)
    def accepted(self,future):
        handle=future.result()
        if not handle.accepted:self.sent=False;self.get_logger().warning('Reference goal rejected; retrying')
        else:
            self.result_future=handle.get_result_async()
            self.result_future.add_done_callback(self.finished)
    def finished(self,future):
        # An abort (e.g. a transient costmap obstacle while actors spawn) would
        # otherwise leave the reference stopped for the whole run.
        if future.result().status==GoalStatus.STATUS_SUCCEEDED:return
        self.get_logger().warning('Reference goal ended without success; resending in 1 s')
        self.retry_at=self.get_clock().now()+rclpy.duration.Duration(seconds=1.0);self.sent=False


def main():
    rclpy.init();node=ReferenceTask()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
