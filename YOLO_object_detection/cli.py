"""Live CLI by default; recorded PNG regression is an explicit subcommand."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2

from .segment import Segmenter
from RGBD_calibration.camera import RealSenseCamera

DEFAULT_MODEL = Path(__file__).resolve().parent / 'models/best.pt'


def main(argv=None):
    parser = argparse.ArgumentParser(prog='YOLO_object_detection', description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    live = sub.add_parser('live', help='RealSense SDK stream (default command)')
    replay = sub.add_parser('replay', help='Recorded native-depth PNG regression')
    for command in (live,replay):
        command.add_argument('--model',type=Path,default=DEFAULT_MODEL)
        command.add_argument('--output',type=Path,required=True)
        command.add_argument('--conf',type=float,default=.25)
        command.add_argument('--imgsz',type=int,default=384)
        command.add_argument('--device',default='cpu')
    for name in ('rgb','depth','calibration'):
        replay.add_argument('--'+name,type=Path,required=True)
    live.add_argument('--width',type=int,default=640)
    live.add_argument('--height',type=int,default=480)
    live.add_argument('--fps',type=int,default=30)
    live.add_argument('--serial')
    live.add_argument('--frames',type=int,default=0,help='0: stream until Ctrl+C / preview q')
    live.add_argument('--preview',action='store_true',help='Open overlay window; default is headless')
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ('live','replay','-h','--help'):
        argv.insert(0,'live')
    args = parser.parse_args(argv)
    try:
        if args.output.exists():
            raise FileExistsError(args.output)
        segmenter = Segmenter(args.model,confidence=args.conf,imgsz=args.imgsz,device=args.device)
        if args.command == 'replay':
            report = segmenter.run(args.rgb,args.depth,args.calibration,args.output)
            print(json.dumps(report,allow_nan=False),flush=True)
            return 0
        if args.frames < 0:
            raise ValueError('--frames must be non-negative')
        with RealSenseCamera(width=args.width,height=args.height,fps=args.fps,serial=args.serial) as camera:
            args.output.mkdir(parents=True,exist_ok=False)
            index = 0
            while args.frames == 0 or index < args.frames:
                started = time.perf_counter()
                frame = camera.read()
                report,masks,overlay = segmenter.process(frame.bgr,frame.depth,frame.calibration)
                report.update(frame_index=index,capture=frame.metadata,
                              pipeline_ms=(time.perf_counter()-started)*1000)
                segmenter.save(report,masks,overlay,args.output/f'{index:06d}')
                print(json.dumps(report,allow_nan=False),flush=True)
                index += 1
                if args.preview:
                    cv2.imshow('YOLO_object_detection',overlay)
                    if cv2.waitKey(1) & 0xff in (ord('q'),27):
                        break
        return 0
    except KeyboardInterrupt:
        return 0
    except (RuntimeError, ValueError, OSError) as error:
        parser.exit(2,f'YOLO_object_detection: {error}\n')
    finally:
        if args.command == 'live' and args.preview:
            cv2.destroyAllWindows()
