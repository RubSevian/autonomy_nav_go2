#!/usr/bin/env python3
## @file nav_drift.py
# @brief Subscriber-only trajectory capture with explicit operator phase marks.
"""Subscriber-only trajectory capture with explicit operator phase marks."""
import argparse,csv,json,math,select,signal,sys,time,shutil,subprocess,os
from ros_shutdown import close_with_timeout
from datetime import datetime
from temperature_capture import TemperatureCapture
from status_capture import StatusCapture,event_signature
from pathlib import Path
from nav_capture_common import atomic,diagnostic_statuses,default_recording_profile,recording_config,LaunchResourceSampler

## @brief Capture bounded passive navigation, mission, localization and resource evidence into a new
#   recording directory.
# @return `0 if clean_shutdown else 70`.
# @details Invokes `(out / 'navigation_profile.yaml').write_text`, `(out /
#   'recording_config.yaml').write_text` on the owned/configured resources.
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path);p.add_argument('--output',type=Path);p.add_argument('--seconds',type=int)
 p.add_argument('--until-shutdown',action='store_true',help='Keep the full mission/return recording until launch shutdown or sample capacity')
 p.add_argument('--sensor-offset-x',type=float);p.add_argument('--sensor-offset-y',type=float);a,ros_args=p.parse_known_args()
 if ros_args and ros_args[0]!='--ros-args':p.error('Unknown recorder arguments: '+str(ros_args))
 a.config=a.config or default_recording_profile();config=recording_config(a.config)
 a.seconds=config['duration_s'] if a.seconds is None else a.seconds
 if not 10<=a.seconds<=config['max_duration_s']:p.error('Duration outside YAML bounds')
 if a.output is None:a.output=Path(config['output_root'])/(config['output_prefix']+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
 config=dict(config,duration_s=a.seconds);shutil.copyfile(a.config,out/'navigation_profile.yaml')
 import yaml
 profile=yaml.safe_load(a.config.read_text())
 for key,value in (('sensor_offset_x_m',a.sensor_offset_x),('sensor_offset_y_m',a.sensor_offset_y)):
  if value is not None:
   if not math.isfinite(value):p.error('sensor offset must be finite')
   profile['robot'][key]=value
 (out/'navigation_profile.yaml').write_text(yaml.safe_dump(profile,sort_keys=False,allow_unicode=True))
 (out/'recording_config.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
 import rclpy
 from rclpy.executors import SingleThreadedExecutor
 from rclpy.node import Node
 from rclpy.event_handler import SubscriptionEventCallbacks
 from rclpy.parameter import Parameter
 from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
 from rclpy.signals import SignalHandlerOptions
 from nav_msgs.msg import Odometry,Path as NavPath
 from geometry_msgs.msg import TwistStamped,TwistWithCovarianceStamped
 from diagnostic_msgs.msg import DiagnosticArray
 from sensor_msgs.msg import PointCloud2,Imu
 from std_msgs.msg import String
 rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
 n=Node('manual_drift_recorder',namespace='/diagnostics',enable_rosout=False,start_parameter_services=False,parameter_overrides=[Parameter('start_type_description_service',value=False)])
 n.destroy_publisher(n._parameter_event_publisher);n._parameter_event_publisher=None
 # Keep the node attached. rclpy.spin_once(node) adds/removes it on every
 # message, rebuilding the executor wait set at sensor rates.
 executor=SingleThreadedExecutor(context=n.context);executor.add_node(n)
 # Logging-only QoS/type events otherwise enlarge every sensor-rate wait set.
 sub_events=SubscriptionEventCallbacks(use_default_callbacks=False)
 rows=[];events=[];streams={};phase='unmarked';stop=False;stop_reason='duration_elapsed';capture_error=None;statusfile=(out/'status.jsonl').open('w')
 resourcefile=(out/'resources.jsonl').open('w',buffering=1);sampler=LaunchResourceSampler();next_resource_sample=time.monotonic()
 velocityfile=(out/'velocity.csv').open('w',buffering=65536)
 velocitywriter=csv.writer(velocityfile)
 velocitywriter.writerow(['receipt_mono_ns','receipt_ros_ns','clock_pair_span_ns','header_ns','frame',
                          'vx','vy','vz','wx','wy','wz',*[f'cov_{i}' for i in range(36)]])
 odometryfile=(out/'odometry.csv').open('w',buffering=65536)
 odometrywriter=csv.writer(odometryfile)
 odometrywriter.writerow(['receipt_mono_ns','header_ns','phase','frame','child','x','y','z','qx','qy','qz','qw','yaw','finite','dds_source_ns','dds_received_ns','receipt_ros_ns','clock_pair_span_ns'])
 velocity_count=0
 temperatures=TemperatureCapture(n,out)
 statuses=StatusCapture(statusfile,config['status_period_s'])
 ## @brief Pair ROS time with the midpoint of two host-monotonic reads and report the pairing span.
 # @return Tuple containing `(before + after) // 2`, `ros`, `after - before`.
 def clocks():
  before=time.monotonic_ns();ros=n.get_clock().now().nanoseconds;after=time.monotonic_ns()
  return (before+after)//2,ros,after-before
 ## @brief Record the received termination signal as the recorder stop reason.
 # @param sig Received operating-system signal number converted into the recorder stop reason.
 # @param frame Unused compatibility argument accepted to match the existing callback, adapter or
 #   regression-fixture signature.
 def interrupted(sig,frame):
  nonlocal stop,stop_reason
  stop=True;stop_reason=signal.Signals(sig).name
 signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
 ## @brief Count stream receipts and track their first/last host-monotonic times and largest
 #   callback gap.
 # @param topic ROS topic name identifying the recorded/queried stream.
 # @param m Unused compatibility argument accepted to match the existing callback, adapter or
 #   regression-fixture signature.
 # @param info Unused compatibility argument accepted to match the existing callback, adapter or
 #   regression-fixture signature.
 def count(topic,m,info=None):
  now=time.monotonic_ns();d=streams.setdefault(topic,{'count':0,'first_ns':now,'last_ns':now,'max_gap_ns':0})
  d['count']+=1;d['max_gap_ns']=max(d['max_gap_ns'],now-d['last_ns']);d['last_ns']=now
 ## @brief Append original odometry, receipt clocks and validity evidence until the pose capacity is
 #   exhausted.
 # @param m Original stamped odometry with pose, frames and source/receipt clock metadata.
 # @param info Original ROS middleware message information associated with the received sample.
 def odom(m,info):
  nonlocal stop,stop_reason
  now,ros,pair_span=clocks();count('odom',m);p=m.pose.pose.position;q=m.pose.pose.orientation
  if len(rows)>=config['pose_capacity']:stop=True;stop_reason='pose_capacity_exhausted';events.append({'mono_ns':now,'error':stop_reason});return
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w,yaw]
  rows.append([now,m.header.stamp.sec*10**9+m.header.stamp.nanosec,phase,m.header.frame_id,m.child_frame_id,*values,all(math.isfinite(v) for v in values) and .5<sum(v*v for v in [q.x,q.y,q.z,q.w])<1.5 and bool(m.header.frame_id),info['source_timestamp'],info['received_timestamp'],ros,pair_span])
  odometrywriter.writerow(rows[-1])
 ## @brief Record measured velocity and covariance with original source and paired receipt clocks.
 # @param m Original stamped velocity/covariance message at the Point-LIO reference frame.
 def velocity(m):
  nonlocal velocity_count,stop,stop_reason
  if velocity_count>=config['pose_capacity']:
   stop=True;stop_reason='velocity_capacity_exhausted';return
  now,ros,pair_span=clocks();v=m.twist.twist.linear;w=m.twist.twist.angular
  velocitywriter.writerow([now,ros,pair_span,m.header.stamp.sec*10**9+m.header.stamp.nanosec,
                           m.header.frame_id,v.x,v.y,v.z,w.x,w.y,w.z,*m.twist.covariance])
  velocity_count+=1;count('/point_lio/velocity',m)
 ## @brief Record mission status transitions and retain its state/session for temperature context.
 # @param m Original serialized mission status used to retain FSM/attempt boundaries and thermal
 #   context.
 def mission(m):
  try:
   data=json.loads(m.data)
   temperatures.mission=(data.get('state','UNKNOWN'),data.get('session_id',''),time.monotonic_ns())
   keys=('observed_ns','session_id','navigation_session_id','goal_revision','state','reason','blockers','state_entered_ns',
         'base_motion_window','grasp_assessment','test_mode','return_to_start','callback_timing',
         'full_attempt','max_full_attempts','attempt_scan_started_ns','attempt_history')
   statuses.record({'mono_ns':time.monotonic_ns(),'topic':'/go2/mission/status',
                    'data':{k:data[k] for k in keys if k in data}},event_signature(data))
  except (ValueError,TypeError):pass
 ## @brief Record serialized diagnostic state using JSON/YAML parsing for semantic transition
 #   signatures.
 # @param topic ROS topic name identifying the recorded/queried stream.
 # @param m Original serialized status message retained with a semantic transition signature.
 def state(topic,m):
  try:data=json.loads(m.data)
  except (ValueError,TypeError):
   try:data=yaml.load(m.data,Loader=getattr(yaml,'CSafeLoader',yaml.SafeLoader))
   except yaml.YAMLError:data={'error':m.data}
  statuses.record({'mono_ns':time.monotonic_ns(),'topic':topic,'data':m.data},event_signature(data))
 subs=[n.create_subscription(Odometry,'/state_estimation',odom,qos_profile_sensor_data,event_callbacks=sub_events)]
 subs.append(n.create_subscription(TwistWithCovarianceStamped,'/point_lio/velocity',velocity,qos_profile_sensor_data,event_callbacks=sub_events))
 subs.append(n.create_subscription(String,'/go2/mission/status',mission,10,event_callbacks=sub_events))
 # Counters need delivery times only, not Python objects/arrays for each cloud.
 for typ,topic in [(PointCloud2,'/utlidar/cloud'),(PointCloud2,'/registered_scan'),(Imu,'/utlidar/imu')]:subs.append(n.create_subscription(typ,topic,lambda m,t=topic:count(t,m),qos_profile_sensor_data,raw=True,event_callbacks=sub_events))
 for topic in ['/go2/locomotion_status','/utlidar/time_alignment','/go2/navigation/status',config['point_lio_timing_topic']]:
  subs.append(n.create_subscription(String,topic,lambda m,t=topic:state(t,m),10,event_callbacks=sub_events))
 ## @brief Count a diagnostic stream and record its normalized status transitions.
 # @param topic ROS topic name identifying the recorded/queried stream.
 # @param m Original diagnostic array normalized into the bounded status capture.
 def diagnostic(topic,m):
  count(topic,m)
  data=diagnostic_statuses(m)
  statuses.record({'mono_ns':time.monotonic_ns(),'topic':topic,'statuses':data},event_signature(data))
 for topic in ['/far/planner_status','/local_planner/status','/path_follower/status']:
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if topic=='/far/planner_status' else 10
  subs.append(n.create_subscription(DiagnosticArray,topic,lambda m,t=topic:diagnostic(t,m),qos,event_callbacks=sub_events))
 ## @brief Record a path's pose count and original header without retaining its entire geometry.
 # @param topic ROS topic name identifying the recorded/queried stream.
 # @param m Original path message whose header and number of poses are recorded.
 def path_record(topic,m):
  count(topic,m)
  statusfile.write(json.dumps({'mono_ns':time.monotonic_ns(),'topic':topic,'poses':len(m.poses),'header_ns':m.header.stamp.sec*10**9+m.header.stamp.nanosec})+'\n')
 for topic in ['/path','/point_lio/path']:
  subs.append(n.create_subscription(NavPath,topic,lambda m,t=topic:path_record(t,m),qos_profile_sensor_data,event_callbacks=sub_events))
 ## @brief Record a stamped candidate velocity request with paired receipt clock evidence.
 # @param topic ROS topic name identifying the recorded/queried stream.
 # @param m Original stamped velocity-candidate message recorded with paired receipt clocks.
 def candidate(topic,m):
  now,ros,pair_span=clocks();count(topic,m)
  statusfile.write(json.dumps({'mono_ns':now,'receipt_ros_ns':ros,'clock_pair_span_ns':pair_span,
      'header_ns':m.header.stamp.sec*10**9+m.header.stamp.nanosec,'frame':m.header.frame_id,
      'topic':topic,'command':[m.twist.linear.x,m.twist.linear.y,m.twist.angular.z]})+'\n')
 for topic in ('/navigation/cmd_vel','/cmd_vel'):
  subs.append(n.create_subscription(TwistStamped,topic,lambda m,t=topic:candidate(t,m),10,event_callbacks=sub_events))
 print(f'Recording: {out}; duration={"until shutdown/capacity" if a.until_shutdown else str(a.seconds)+"s"}; interactive_marks={config["interactive_marks"]}',flush=True)
 if config['interactive_marks']:print('Optional marks: 1=start stationary, 2=moving, 3=return stationary, q=finish.',flush=True)
 begin=time.monotonic()
 next_flush=begin+1.
 try:
  while not stop and (a.until_shutdown or time.monotonic()-begin<a.seconds):
   executor.spin_once(timeout_sec=config['spin_timeout_s'])
   now_mono=time.monotonic_ns()
   if now_mono>=temperatures.next_sample:
    thermal_mono,thermal_ros,_=clocks();temperatures.sample(thermal_mono,thermal_ros)
   statuses.flush(now_mono)
   now=now_mono/1e9
   if now>=next_flush:
    odometryfile.flush();velocityfile.flush();statusfile.flush()
    next_flush=time.monotonic()+1.
   if now>=next_resource_sample:
    try:resourcefile.write(json.dumps(sampler.sample())+'\n')
    except Exception as error:events.append({'mono_ns':time.monotonic_ns(),'resource_sample_error':type(error).__name__+': '+str(error)})
    owners={topic:[bytes(p.endpoint_gid).hex() for p in n.get_publishers_info_by_topic(topic)]
            for topic in ('/state_estimation','/point_lio/velocity')}
    statusfile.write(json.dumps({'mono_ns':time.monotonic_ns(),'topic':'source_owners','data':owners})+'\n')
    next_resource_sample=time.monotonic()+config['resource_period_s']
   if config['interactive_marks'] and sys.stdin.isatty() and select.select([sys.stdin],[],[],0)[0]:
    value=sys.stdin.readline().strip();name={'1':'START_STATIONARY','2':'MOVING','3':'RETURN_STATIONARY'}.get(value)
    if value=='q':stop=True;stop_reason='operator_q'
    if name:phase=name;events.append({'mono_ns':time.monotonic_ns(),'phase':name});print(name,flush=True)
 except Exception as error:
  capture_error=type(error).__name__+': '+str(error);stop_reason='callback_or_recorder_error'
  events.append({'mono_ns':time.monotonic_ns(),'error':capture_error})
  raise
 finally:
  statuses.flush(time.monotonic_ns(),force=True)
  odometryfile.close()
  atomic(out/'marks.json',events);atomic(out/'streams.json',streams)
  atomic(out/'capture.json',{'duration_s':time.monotonic()-begin,'planned_duration_s':None if a.until_shutdown else a.seconds,'until_shutdown':a.until_shutdown,'poses':len(rows),'velocity_samples':velocity_count,'temperature_samples':temperatures.samples,'temperature_period_s':1.0,'file_flush_period_s':1.0,'status_recording':statuses.summary(),'capacity':config['pose_capacity'],'complete':capture_error is None and len(rows)<config['pose_capacity'] and velocity_count<config['pose_capacity'],'stop_reason':stop_reason,'error':capture_error,'recording_config':config,'config_path':str(a.config.resolve()),'own_publishers':[],'own_clients':[],'queue_drops':'NOT_OBSERVABLE','ground_truth':False})
  temperatures.close();velocityfile.close();statusfile.close();resourcefile.close()
  ## @brief Shut down the recorder executor, node and ROS context.
  def close_ros():executor.shutdown();n.destroy_node();rclpy.try_shutdown()
  clean_shutdown=close_with_timeout(close_ros)
  atomic(out/'shutdown.json',dict(dds_cleanup_complete=clean_shutdown,cleanup_timeout_s=5.,files_closed=True))
 if config['analyze_on_finish']:
  subprocess.run([sys.executable,str(Path(__file__).with_name('nav_drift_analyze.py')),str(out)],check=True,timeout=30)
  subprocess.run([sys.executable,str(Path(__file__).with_name('nav_motion_analyze.py')),str(out)],check=True,timeout=30)
 print('Saved recording: '+str(out),flush=True)
 return 0 if clean_shutdown else 70
if __name__=='__main__':
 try:code=main()
 except Exception:
  import traceback
  traceback.print_exc();code=1
 sys.stdout.flush();sys.stderr.flush();os._exit(code)
