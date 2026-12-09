#!/usr/bin/env python3
"""Read-only ROS2 diagnostic collector. Does not publish robot commands."""
import os, sys, time, signal, subprocess, pathlib, json, zipfile, csv, hashlib, shutil
from datetime import datetime

CORE=['/vs/aruco_pose','/robot_state','/des_value','/camera/camera/color/camera_info','/vs/marker_viz']
OPTIONAL=['/tf','/tf_static','/joint_states','/parameter_events','/rosout']
IMAGE='/camera/camera/color/image_raw'

def sample(root):
    import rclpy, cv2
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    from rclpy.executors import ExternalShutdownException
    cv2.setNumThreads(1)
    out=pathlib.Path(root)/'frames'; out.mkdir(exist_ok=True)
    rclpy.init(args=[])
    n=Node('v11_diagnostic_image_sampler'); bridge=CvBridge()
    last=-1e9; count=0
    with (out/'index.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['file','header_stamp_ns','receive_system_ns','receive_monotonic_ns','frame_id','width','height']); f.flush()
        def cb(msg):
            nonlocal last,count
            mono=time.monotonic(); sysns=time.time_ns(); monons=time.monotonic_ns()
            if mono-last<0.2: return
            last=mono
            try:
                im=bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
                stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                name=f'{count:06d}_{stamp}.jpg'
                if cv2.imwrite(str(out/name),im,[cv2.IMWRITE_JPEG_QUALITY,92]):
                    w.writerow([name,stamp,sysns,monons,msg.header.frame_id,msg.width,msg.height]); f.flush(); count+=1
            except Exception as e:
                print('JPEG sample error:',e,flush=True)
        sub=n.create_subscription(Image,IMAGE,cb,qos_profile_sensor_data)
        try: rclpy.spin(n)
        except (KeyboardInterrupt,ExternalShutdownException): pass
        finally:
            n.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
    print('JPEG samples saved:',count,flush=True)

def capture(root, name, args, timeout=8):
    try:
        p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=timeout)
        s=p.stdout; rc=p.returncode
    except Exception as e: s=str(e); rc=-1
    (root/name).write_text(s+f'\n# exit_code={rc}\n',encoding='utf-8')
    return s if rc==0 else ''

def stop(p):
    if p is None or p.poll() is not None: return
    try: os.killpg(p.pid,signal.SIGINT); p.wait(timeout=25)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid,signal.SIGTERM)
        try: p.wait(timeout=5)
        except subprocess.TimeoutExpired: os.killpg(p.pid,signal.SIGKILL); p.wait()
    except ProcessLookupError: pass

def main():
    root=pathlib.Path.home()/('v11_360_diagnostics_'+datetime.now().strftime('%Y%m%d_%H%M%S')); root.mkdir()
    print('Saving to',root,flush=True)
    (root/'environment.json').write_text(json.dumps({k:os.environ.get(k) for k in ['ROS_DISTRO','ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY']},indent=2))
    topics=capture(root,'topic_list.txt',['ros2','topic','list','-t'])
    names={l.split()[0] for l in topics.splitlines() if l.startswith('/')}
    missing=[t for t in CORE[:3] if t not in names]
    if missing: print('WARNING: not yet discovered:',', '.join(missing),'(recording will still request them)',flush=True)
    capture(root,'node_list.txt',['ros2','node','list'])
    for node in ('vs_aruco_node','vs_controller_node'):
        capture(root,node+'_params.yaml',['ros2','param','dump','/'+node],timeout=5)
    for topic in CORE[:3]+[IMAGE]:
        capture(root,topic.strip('/').replace('/','_')+'_info.txt',['ros2','topic','info','-v',topic],timeout=4)
    source=pathlib.Path(__file__).resolve().parent/'twolink_vs/twolink_vs'
    for name in ('vs_aruco_node.py','vs_controller_node.py'):
        p=source/name
        if p.is_file(): shutil.copy2(p,root/name)
    for typ in ('twolink_msgs/msg/XYpos','twolink_msgs/msg/CMD'):
        capture(root,typ.split('/')[-1]+'.msg.txt',['ros2','interface','show',typ])
    # Read-only snapshot of the locally installed serial source, when accessible.
    capture(root,'serial_prefix.txt',['ros2','pkg','prefix','twolink_control'])
    try:
        import importlib.util
        spec=importlib.util.find_spec('twolink_control.serial_interface')
        if spec and spec.origin and pathlib.Path(spec.origin).is_file():
            shutil.copy2(spec.origin, root/'installed_serial_interface.py')
    except Exception as e:
        (root/'serial_source_error.txt').write_text(str(e))
    for node in sorted({line.strip() for line in (root/'node_list.txt').read_text().splitlines() if line.strip().startswith('/') and 'serial' in line.lower()}):
        capture(root,'serial_node_params.yaml',['ros2','param','dump',node],timeout=5)
    fast_source=pathlib.Path(__file__).resolve().parent/'serial_feedback_v11.py'
    if fast_source.is_file(): shutil.copy2(fast_source,root/'bundled_serial_feedback_v11.py')
    record_topics=CORE+[t for t in OPTIONAL if t in names]
    (root/'requested_topics.txt').write_text('\n'.join(record_topics)+'\n')
    bag=None; sampler=None
    try:
        with (root/'sampler.log').open('w') as log:
            if '--no-images' not in sys.argv:
                sampler=subprocess.Popen([sys.executable,__file__,'--sample',str(root)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            bag=subprocess.Popen(['ros2','bag','record','-o',str(root/'bag'),'--topics',*record_topics],start_new_session=True)
            print('\nRecording. Wait for recorder startup, then collect normal tracking. Ctrl+C finishes recording only. Physical stop is separate.',flush=True)
            while bag.poll() is None: time.sleep(.25)
            print('Recorder exited:',bag.returncode,flush=True)
    except KeyboardInterrupt: print('\nFinalizing recording...',flush=True)
    finally: stop(bag); stop(sampler)
    if (root/'bag').exists(): capture(root,'bag_info.txt',['ros2','bag','info',str(root/'bag')],timeout=20)
    dest=root.with_suffix('.zip')
    with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=3,allowZip64=True) as z:
        for p in sorted(root.rglob('*')):
            if p.is_file(): z.write(p,p.relative_to(root.parent),compress_type=zipfile.ZIP_STORED if p.suffix=='.jpg' else zipfile.ZIP_DEFLATED)
    print('\nUPLOAD THIS FILE:',dest,flush=True)
    if not (root/'bag'/'metadata.yaml').exists(): print('WARNING: bag metadata missing; see logs.',flush=True)

if __name__=='__main__':
    if len(sys.argv)>2 and sys.argv[1]=='--sample': sample(sys.argv[2])
    else: main()
