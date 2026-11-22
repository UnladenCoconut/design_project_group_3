"""Live/offline close-view HSV rectangles; no robot motion or grasp execution."""
import argparse
import json
from pathlib import Path
import sys
import time
import numpy as np

import cv2

from RGBD_calibration.camera import RealSenseCamera
from .output import save
from .hsv import DEFAULT_HSV_CONFIG, HSV_CLASSES
from .estimator import GripperHSV, TARGET_CLASSES, EXTRA_TARGETS
from .tracking import CandidateTracker
from .selection import render
from RGBD_calibration.recording import calibration_from_strings


def make_tracker(args):
    return CandidateTracker(confirm_frames=args.confirm_frames,window=args.smoothing_window,
        max_gap_s=args.max_gap_s,association_px=args.association_px,
        max_jump_m=args.max_jump_m,max_angle_deg=args.max_angle_deg)


def process_frame(runner,tracker,frame,args,index):
    started=time.perf_counter()
    depth=frame.depth if args.depth else None
    metadata=frame.metadata
    if args.depth and 'depth_timestamp_ms' in metadata and abs(metadata['depth_timestamp_ms']-metadata['color_timestamp_ms'])>20:
        depth=None
    report,masks,_=runner.process(frame.bgr,colors=args.colors,roi=args.roi,
                                 depth=depth,calibration=frame.calibration if args.depth else None)
    report.update(frame_index=index,capture=metadata,depth_requested=args.depth)
    timestamp=metadata.get('color_timestamp_ns',metadata.get('color_timestamp_ms',0)*1e6)/1e9
    tracker.update(report,timestamp_s=timestamp,context_key=(frame.bgr.shape,args.label,str(args.roi)))
    overlay=render(frame.bgr,report)
    report['processing_ms']=(time.perf_counter()-started)*1000
    return report,masks,overlay

WINDOW = 'HSV_blob_grab: rectangle / short edges / short axis'


def run_live(runner, args, preview):
    """Read the real adapter (or an explicit test double); preview is optional.

    With no output directory this is preview-only and writes no frame images.
    Saving is explicit because continuous RGB/mask exports can fill the disk.
    """
    index = 0
    print('HSV_blob_grab live: q/Esc or closing the window stops; '
          'white=rectangle, cyan=short edges, red/orange=short axis. '
          f'target={args.label}, save={args.output is not None}',file=sys.stderr,flush=True)
    tracker=make_tracker(args)
    with RealSenseCamera(width=args.width,height=args.height,fps=args.fps,serial=args.serial,depth=args.depth) as camera:
        if args.output is not None:
            args.output.mkdir(parents=True,exist_ok=False)
        while args.frames == 0 or index < args.frames:
            frame = camera.read()
            report,masks,overlay = process_frame(runner,tracker,frame,args,index)
            if args.output is not None:
                save(report,masks,overlay,args.output/f'{index:06d}')
            index += 1
            if preview:
                cv2.imshow(WINDOW,overlay)
                key = cv2.waitKey(1) & 0xff
                if key in (ord('q'),27):
                    break
                if cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE) < 1:
                    break
    return dict(mode='live',frames_processed=index,
                output=None if args.output is None else str(args.output.resolve()),
                target_label=args.label,grasp_pose_valid=False)


def run_recording(runner,args):
    from RGBD_calibration.recording import frames
    tracker=make_tracker(args); reports=[]; writer=None
    try:
        for index,frame in enumerate(frames(args.recording,depth=args.depth,start=args.start_frame,limit=args.replay_frames)):
            if index==0:
                args.output.mkdir(parents=True,exist_ok=False)
                if frame.calibration is not None:
                    (args.output/'calibration_used.json').write_text(json.dumps(frame.calibration,
                        default=lambda value:value.tolist(),indent=2,allow_nan=False)+'\n')
            report,masks,overlay=process_frame(runner,tracker,frame,args,index)
            directory=args.output/f'{index:06d}'
            save(report,masks,overlay,directory)
            if not cv2.imwrite(str(directory/'rgb.png'),frame.bgr): raise IOError('RGB export failed')
            if frame.depth is not None and not cv2.imwrite(str(directory/'native_depth.png'),frame.depth): raise IOError('Depth export failed')
            reports.append(report)
            if args.video:
                if writer is None:
                    writer=cv2.VideoWriter(str(args.output/'preview.avi'),cv2.VideoWriter_fourcc(*'MJPG'),30.,(960,540))
                    if not writer.isOpened(): raise RuntimeError('Video writer failed')
                writer.write(cv2.resize(overlay,(960,540)))
        if writer is not None: writer.release(); writer=None
        decoded=None
        if args.video:
            capture=cv2.VideoCapture(str(args.output/'preview.avi')); decoded=0
            while capture.read()[0]: decoded+=1
            capture.release()
            if decoded!=len(reports): raise RuntimeError('Preview video decoded frame count mismatch')
        summary=dict(mode='recording',recording=str(args.recording.resolve()),frames_processed=len(reports),
            depth_requested=args.depth,grasp_pose_valid=False,
            raw_candidate_observations=sum(r['candidate_pose_count'] for r in reports),
            stable_candidate_observations=sum(r['stable_candidate_count'] for r in reports),
            suppressed_count=sum(len(r['suppressed']) for r in reports),
            processing_ms_percentiles=dict(zip(('p50','p95','max'),np.percentile([r['processing_ms'] for r in reports],[50,95,100]).tolist())),
            video_decoded_frames=decoded,video_note='lossy fixed 30fps preview; original timestamps in per-frame JSON')
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
        return summary
    finally:
        if writer is not None: writer.release()


def main(argv=None):
    parser = argparse.ArgumentParser(prog='HSV_blob_grab', description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--rgb',type=Path,help='Original RGB image file (loaded as BGR)')
    source.add_argument('--live',action='store_true',help='Read RealSense; preview enabled by default')
    source.add_argument('--recording',type=Path,help='Read-only SDK SQLite/CDR sequence (source ROS first)')
    parser.add_argument('--depth',action='store_true',help='Enable metric camera-frame candidate; not arm control')
    parser.add_argument('--depth-image',type=Path,help='Native uint16 depth PNG for a single RGB')
    parser.add_argument('--calibration',type=Path,help='Recorded_strings calibration JSON for native depth')
    parser.add_argument('--min-quality',type=float,default=.5,help='Geometric quality gate [0,1], NOT probability')
    parser.add_argument('--overlap-iou',type=float,default=0.,help='Oriented rectangle IoU suppression; 0=no intersection')
    parser.add_argument('--confirm-frames',type=int,default=3)
    parser.add_argument('--smoothing-window',type=int,default=5)
    parser.add_argument('--max-gap-s',type=float,default=.15)
    parser.add_argument('--association-px',type=float,default=50.)
    parser.add_argument('--max-jump-m',type=float,default=.02)
    parser.add_argument('--max-angle-deg',type=float,default=25.)
    parser.add_argument('--start-frame',type=int,default=0)
    parser.add_argument('--replay-frames',type=int,default=0,help='0=all remaining recorded frames')
    parser.add_argument('--video',action='store_true',help='Write recording preview AVI')
    choices=['all'] + TARGET_CLASSES + sorted(EXTRA_TARGETS)
    parser.add_argument('--colors',nargs='+',choices=choices,metavar='TARGET',
                        help='Targets to detect, e.g. --colors red green_cylinder (default: all). '
                             'Choices: '+', '.join(choices))
    parser.add_argument('--label',choices=choices,default=None,
                        help='Older single-target form of --colors')
    parser.add_argument('--square-fill-ratio',type=float,default=.88,
                        help='Blob/rectangle area ratio separating square (cuboid) from round (cylinder)')
    parser.add_argument('--roi',nargs=4,type=int,metavar=('X0','Y0','X1','Y1'),
                        help='Full-image ROI; exclusive upper bounds')
    parser.add_argument('--hsv-config',type=Path,default=DEFAULT_HSV_CONFIG)
    parser.add_argument('--min-aspect-ratio',type=float,default=1.1)
    parser.add_argument('--output',type=Path,help='New output directory; required offline, optional live')
    display = parser.add_mutually_exclusive_group()
    display.add_argument('--preview',dest='preview',action='store_true')
    display.add_argument('--no-preview',dest='preview',action='store_false')
    parser.set_defaults(preview=None)
    parser.add_argument('--frames',type=int,default=0,help='Live frame limit; 0 until q/Esc/Ctrl+C')
    parser.add_argument('--width',type=int,default=640)
    parser.add_argument('--height',type=int,default=480)
    parser.add_argument('--fps',type=int,default=30)
    parser.add_argument('--serial',help='Optional RealSense serial')
    args = parser.parse_args(argv)
    if not args.live and args.output is None:
        parser.error('--output is required for offline images')
    if args.frames < 0:
        parser.error('--frames must be non-negative')
    if min(args.start_frame,args.replay_frames)<0: parser.error('Replay limits must be nonnegative')
    if args.rgb and args.depth and (args.depth_image is None or args.calibration is None):
        parser.error('--depth with --rgb requires --depth-image and --calibration; no invented depth')
    if (args.depth_image or args.calibration) and not (args.rgb and args.depth):
        parser.error('Depth-image/calibration require --rgb and --depth')
    if any(value <= 0 for value in (args.width,args.height,args.fps)):
        parser.error('Camera dimensions and fps must be positive')
    if args.colors is not None and args.label is not None:
        parser.error('Use either --colors or --label, not both')
    if args.colors is None:
        args.colors = [args.label or 'all']
    args.label = args.label or ('all' if args.colors == ['all'] else ','.join(args.colors))
    preview = args.live if args.preview is None else args.preview
    try:
        if args.output is not None and args.output.exists():
            raise FileExistsError(args.output)
        runner = GripperHSV(args.hsv_config,min_aspect_ratio=args.min_aspect_ratio,square_fill_ratio=args.square_fill_ratio,
                            min_quality=args.min_quality,overlap_iou=args.overlap_iou)
        make_tracker(args)  # Validate before camera access or any output writes.
        if args.live:
            summary = run_live(runner,args,preview)
            print(json.dumps(summary,allow_nan=False),flush=True)
        elif args.recording:
            print(json.dumps(run_recording(runner,args),allow_nan=False),flush=True)
        else:
            bgr = cv2.imread(str(args.rgb),cv2.IMREAD_COLOR)
            depth=cv2.imread(str(args.depth_image),cv2.IMREAD_UNCHANGED) if args.depth else None
            if args.depth and depth is None: raise ValueError('Could not read native depth image')
            calibration=calibration_from_strings(json.loads(args.calibration.read_text())['recorded_strings']) if args.depth else None
            report,masks,overlay = runner.process(bgr,colors=args.colors,roi=args.roi,depth=depth,calibration=calibration)
            report['input_rgb'] = str(args.rgb.resolve())
            save(report,masks,overlay,args.output)
            print(json.dumps(report,allow_nan=False),flush=True)
            if preview:
                cv2.imshow(WINDOW,overlay)
                cv2.waitKey(0)
        return 0
    except KeyboardInterrupt:
        return 0
    except (OSError,ValueError,RuntimeError,cv2.error) as error:
        parser.exit(2,f'HSV_blob_grab: {error}\n')
    finally:
        if preview:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    raise SystemExit(main())
