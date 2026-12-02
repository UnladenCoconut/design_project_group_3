#!/usr/bin/python3
"""Move the arm once to the hover (inspection) or pregrasp pose above one detected block.

Default only plans: snapshot -> target -> hover/pregrasp/grasp/retreat poses -> vendor IK. No motion.
--execute sends exactly one command for --goal (hover by default). No homing, retry or tracking.

Target source (config target.source):
  hsv_node    start first:
      ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=640x480x30
      ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py colors:="[green_cuboid]"
  fixed_pixel legacy; opens the camera itself, so the camera driver must be stopped.
"""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from calibration.handeye import load_calibration  # noqa: E402
from drivers.robot.client import RemoteArm, worker_config  # noqa: E402
from utils.config import DEFAULT, load_config  # noqa: E402
from utils.grasp import (check_travel, closing_axis_yaw_deg, plan_from_camera_point, plan_grasp,  # noqa: E402
                         tcp_to_flange_coords)
from utils.transforms import coords_to_mat  # noqa: E402

EXECUTABLE_GOALS = ('hover', 'pregrasp')   # grasp/retreat need the gripper sequence; not wired yet


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', type=Path, default=DEFAULT)
    p.add_argument('--set', action='append', default=[], metavar='SECTION.KEY=VALUE', help='override a config value')
    p.add_argument('--goal', choices=EXECUTABLE_GOALS, default='hover', help='which planned pose to command')
    p.add_argument('--execute', action='store_true', help='send exactly one motion; default plans only')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--fixed-target', type=Path, help='reuse surface_base_mm from a saved result.json')
    mode.add_argument('--upright-here', action='store_true', help='only turn vertical at the current nominal TCP')
    return p.parse_args(argv)


def acquire_surface(args, cfg, cal, before, node, out):
    """Return (plan, extra_result_fields) for the selected target mode."""
    g = cfg['grasp']
    if args.upright_here:
        coords = np.array(before['coords'])
        tcp = (coords_to_mat(coords) @ cal.T_flange_tcp)[:3, 3]
        flange = tcp_to_flange_coords(tcp, coords[5], cal.T_flange_tcp)
        pose = dict(tcp_base_mm=(tcp * 1000).tolist(), target_flange_mm_deg=flange.tolist(),
                    travel_from_current_mm=float(np.linalg.norm(flange[:3] - coords[:3])))
        return dict(poses=dict(upright=pose), orientation_mode='vertical_down'), dict(selection='current TCP, orientation only')
    if args.fixed_target:
        saved = json.loads(args.fixed_target.read_text())['plan']
        if 'surface_base_mm' not in saved:
            raise ValueError('saved result has no surface_base_mm (pre-grasp_pipeline results are not reusable)')
        surface = np.array(saved['surface_base_mm']) / 1000
        return plan_grasp(surface, before['coords'], cal, g), dict(fixed_target_source=str(args.fixed_target.resolve()))
    t = cfg['target']
    if t['source'] == 'hsv_node':
        import rclpy
        from drivers.target.hsv_node import wait_for_detection
        detection, obj = wait_for_detection(node, t, after_ns=time.time_ns(), clock=time.monotonic, spin=rclpy.spin_once)
        (out / 'detection.json').write_text(json.dumps(detection, indent=2))
        plan = plan_from_camera_point(obj['stable']['position_m'], before['coords'], cal, g)
        if obj['stable'].get('quaternion_xyzw'):
            T_base_color = coords_to_mat(before['coords']) @ cal.T_flange_color
            plan['closing_axis_yaw_base_deg'] = closing_axis_yaw_deg(obj['stable']['quaternion_xyzw'], T_base_color)
        return plan, dict(target_object=obj, detection_stamp_s=detection['stamp_s'],
                          selection=f"LOCKED {t['label']} from {t['detections_topic']}")
    if t['source'] == 'fixed_pixel':
        ref = t.get('fixed_pixel_reference_angles_deg')
        if ref and np.max(np.abs(np.array(before['angles']) - ref)) > 5:
            raise ValueError('camera moved from the fixed-pixel viewpoint; use --fixed-target instead')
        from drivers.target.depth_pixel import capture_point
        point, info = capture_point(cfg['paths']['visual_root'], cfg['camera'], t, out)
        return plan_from_camera_point(point, before['coords'], cal, g), info
    raise ValueError('target.source must be hsv_node or fixed_pixel')


def main(argv=None):
    args = parse_args(argv)
    cfg = load_config(args.config, args.set)
    cal = load_calibration(cfg['calibration'])
    goal = 'upright' if args.upright_here else args.goal
    mode = 'vertical_down' if args.upright_here else cfg['grasp']['orientation_mode']

    import rclpy
    rclpy.init()
    node = rclpy.create_node('grasp_pipeline_hover')
    run_id = uuid.uuid4().hex
    out = Path(cfg['paths']['results_dir']) / ('grasp-' + time.strftime('%Y%m%d-%H%M%S') + '-' + run_id[:6])
    out.mkdir(parents=True)
    (out / 'config.json').write_text(json.dumps(cfg, indent=2))
    result = dict(run_id=run_id, goal=goal, execute_requested=args.execute, motion_sent=False, output=str(out))
    events = open(out / 'events.jsonl', 'x', buffering=1)
    try:
        with RemoteArm(cfg['robot'], run_id, worker_config(cfg['robot'], mode), events, out / 'remote.stderr') as arm:
            before = arm.snapshot()
            result['before'] = before
            plan, extra = acquire_surface(args, cfg, cal, before, node, out)
            result.update(plan=plan, **extra)
            pose = check_travel(plan['poses'][goal], cfg['robot']['max_translation_mm'])
            result['inverse'] = arm.solve(pose['target_flange_mm_deg'])
            (out / 'plan.json').write_text(json.dumps(result, indent=2))
            node.get_logger().info(f"{goal} target {json.dumps(pose['target_flange_mm_deg'])} "
                                   f"joints {json.dumps(result['inverse']['goal_deg'])}")
            result['final'], result['motion_sent'] = arm.finish(args.execute)
        result['success'] = bool(result['final']['reached']) if args.execute else True
    except BaseException as exc:
        result['success'] = False
        result['error'] = type(exc).__name__ + ': ' + str(exc)
        raise
    finally:
        events.close()
        (out / 'result.json').write_text(json.dumps(result, indent=2))
        print('RESULT ' + str(out / 'result.json'), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(result.get('final', {}), indent=2))


if __name__ == '__main__':
    main()
