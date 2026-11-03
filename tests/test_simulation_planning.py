"""Headless fake-only planning integration. Isolated DDS domain 97; no physical devices."""
import os,signal,subprocess,time
import rclpy
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningSceneComponents, CollisionObject, PlanningScene
from moveit_msgs.srv import GetPlanningScene, GetStateValidity, ApplyPlanningScene
from cablebot_interfaces.srv import MoveToPose

def main():
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stub',action='store_true',help='Also test the uncalibrated tool stub/TCP')
    args=parser.parse_args()
    os.environ['ROS_DOMAIN_ID']='97'
    os.environ['ROS_LOCALHOST_ONLY']='1'
    os.environ['ROS_LOG_DIR']='/tmp/cablebot-scene-smoke-logs'
    log=open('/tmp/cablebot-scene-smoke.log','w')
    proc=subprocess.Popen(['scripts/cablebot.sh','sim','launch_rviz:=false',
     'end_effector_stub:='+str(args.stub).lower(),'tcp_link:='+('gripper_tcp' if args.stub else 'tool0')],
     stdout=log,stderr=log,start_new_session=True)
    rclpy.init();node=rclpy.create_node('simulation_scene_smoke')
    latest=[]
    sub=node.create_subscription(JointState,'/joint_states',lambda m:latest.append(m),10)
    def call(client,request,timeout=25):
     assert client.wait_for_service(timeout_sec=45),client.srv_name
     future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
     assert future.done(),client.srv_name+' timeout'
     return future.result()
    try:
     get=node.create_client(GetPlanningScene,'/get_planning_scene')
     request=GetPlanningScene.Request();request.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY|PlanningSceneComponents.ROBOT_STATE
     deadline=time.monotonic()+50
     while time.monotonic()<deadline:
      scene=call(get,request).scene
      ids={o.id for o in scene.world.collision_objects}
      if {'table','backWall','sideWall','frontWall','ceiling'}<=ids and latest:break
      rclpy.spin_once(node,timeout_sec=.2)
     assert {'table','backWall','sideWall','frontWall','ceiling'}<=ids,ids
     print('World objects:',sorted(ids),flush=True)
     check=node.create_client(GetStateValidity,'/check_state_validity')
     req=GetStateValidity.Request();req.robot_state.joint_state=latest[-1];req.group_name='ur_manipulator'
     validity=call(check,req)
     print('Initial fake joint state valid:',validity.valid,[(c.contact_body_1,c.contact_body_2) for c in validity.contacts],flush=True)
     assert validity.valid
     move=node.create_client(MoveToPose,'/motion/move')
     req=MoveToPose.Request();req.target.header.frame_id='base_link';req.target.pose.position.x=.4;req.target.pose.position.y=.1;req.target.pose.position.z=.35;req.target.pose.orientation.x=1.
     response=call(move,req)
     print('Free-space plan:',response.success,response.reason,flush=True)
     assert response.success,response.reason
     req.target.pose.position.y=-.25
     response=call(move,req)
     print('Wall target:',response.success,response.reason,flush=True)
     assert not response.success
     req.target.pose.position.y=.1;req.execute=True
     response=call(move,req);print('Default execution gate:',response.success,response.reason,flush=True)
     assert not response.success and 'Execution disabled' in response.reason
     apply=node.create_client(ApplyPlanningScene,'/apply_planning_scene')
     diff=PlanningScene(is_diff=True);diff.robot_state.is_diff=True
     diff.world.collision_objects=[CollisionObject(id='ceiling',operation=CollisionObject.REMOVE)]
     assert call(apply,ApplyPlanningScene.Request(scene=diff)).success
     req.execute=False
     response=call(move,req);print('Missing-scene gate:',response.success,response.reason,flush=True)
     assert not response.success and 'missing' in response.reason
    finally:
     node.destroy_node();rclpy.shutdown();os.killpg(proc.pid,signal.SIGINT)
     try:proc.wait(timeout=15)
     except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
     log.close()

if __name__=='__main__':
    main()
