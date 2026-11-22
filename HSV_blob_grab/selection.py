"""Deterministic mask dedup and oriented-rectangle suppression, not scene separation."""
import cv2
import numpy as np


def rectangle_iou(a,b):
    a=np.asarray(a,np.float32); b=np.asarray(b,np.float32)
    intersection=float(cv2.intersectConvexConvex(a,b)[0])
    return intersection/max(1e-12,cv2.contourArea(a)+cv2.contourArea(b)-intersection)


def suppress(report,masks,threshold):
    items=report['instances']
    order=sorted(range(len(items)),key=lambda i:(-int(items[i]['candidate_pose']['valid']),
                 -items[i]['quality']['score'],-int(np.count_nonzero(masks[i])),i))
    kept=[]; rejected=[]
    for i in order:
        for j in kept:
            union=np.count_nonzero((masks[i]>0)|(masks[j]>0))
            mask_iou=float(np.count_nonzero((masks[i]>0)&(masks[j]>0))/max(1,union))
            rect_iou=rectangle_iou(items[i]['minimum_rectangle']['box_uv'],items[j]['minimum_rectangle']['box_uv'])
            if mask_iou>.5 or rect_iou>threshold+1e-9:
                rejected.append(dict(source_index=i,kept_source_index=j,label=items[i]['label'],
                    rectangle_iou=rect_iou,mask_iou=mask_iou,reason='duplicate_mask_or_overlapping_rectangle',
                    quality=items[i]['quality'],minimum_rectangle=items[i]['minimum_rectangle']))
                break
        else: kept.append(i)
    kept.sort()
    report.update(instances=[items[i] for i in kept],suppressed=rejected,
        overlap_filter=dict(input_count=len(items),kept_count=len(kept),rectangle_iou_threshold=threshold,
            policy='quality_then_area_then_source_index; any positive intersection suppressed at threshold 0'))
    for i,item in enumerate(report['instances']):
        item.update(instance_index=i,mask_path=f'masks/{i:03d}.png')
    return [masks[i] for i in kept]


def pose_label_lines(item):
    """ASCII text from the confirmed camera candidate, never the raw measurement."""
    pose=item['stable_pose']; raw=item['candidate_pose']
    prefix=f"{item['label']} #{item.get('track_id','-')} Q={item['quality']['score']:.2f}"
    if not pose['valid'] or not raw['valid'] or not item['quality']['passed']:
        confirming=raw['valid'] and item['quality']['passed']
        state='CONFIRMING' if confirming else 'UNAVAILABLE'
        temporal=item.get('temporal')
        if confirming and temporal:
            state+=f" {temporal['confirmation_count']}/{temporal['required_frames']}"
        reason=pose['reason'] if confirming else raw['reason']
        return [f'{prefix} {state}', 'camera CANDIDATE ONLY', reason]
    return [f'{prefix} STABLE',
        f"{pose['frame_id']} CANDIDATE ONLY",
        'XYZ(m) '+' '.join(f'{v:+.4f}' for v in pose['position_m']),
        'q(x,y,z,w) '+' '.join(f'{v:+.3f}' for v in pose['quaternion_xyzw']),
        f"width={pose['jaw_opening_m']*1000:.1f} mm"]


def pose_label_layout(report,image_shape):
    """Bounded, object-adjacent panels; avoid other panels/objects best effort.

    Dense scenes cannot guarantee disjoint panels. Text shrinks only when the
    image itself cannot fit it; layout never modifies report geometry or poses.
    """
    height,width=image_shape[:2]
    panels=[]
    boxes=[item['bbox_xyxy'] for item in report['instances']]
    def overlap(a,b):
        return max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    for item,box in zip(report['instances'],boxes):
        scale=min(.65,max(.42,width/1600))
        max_width=max(12,min(480,width-8))
        original=pose_label_lines(item)
        while True:
            lines=[]
            for text in original:
                line=''
                for char in text:
                    if line and cv2.getTextSize(line+char,0,scale,1)[0][0]+8>max_width:
                        lines.append(line); line=''
                    line+=char
                lines.append(line)
            line_height=cv2.getTextSize('Ag',0,scale,1)[0][1]+cv2.getTextSize('Ag',0,scale,1)[1]+5
            panel_width=max(cv2.getTextSize(text,0,scale,1)[0][0] for text in lines)+8
            panel_height=len(lines)*line_height+8
            if panel_height<=height and panel_width<=width: break
            scale*=.85
            if scale<.01:  # Only degenerate, non-preview-sized images.
                line_height=1; panel_height=min(height,len(lines)+8); panel_width=min(width,panel_width)
                break
        x0,y0,x1,y1=box
        preferred=[(x1+8,y0),(x0-panel_width-8,y0),(x0,y0-panel_height-8),(x0,y1+8)]
        xs=[x1+8,x0-panel_width-8,x0,0,width-panel_width]
        ys=[y0,y1+8,y0-panel_height-8,0,height-panel_height]
        ys+=list(range(0,max(1,height-panel_height),max(8,line_height)))
        candidates=preferred+[(x,y) for x in xs for y in ys]
        candidates=[(max(0,min(int(x),width-panel_width)),max(0,min(int(y),height-panel_height))) for x,y in candidates]
        def cost(point):
            x,y=point; rect=(x,y,x+panel_width,y+panel_height)
            distance=max(0,x-x1,x0-rect[2])**2+max(0,y-y1,y0-rect[3])**2
            return (sum(overlap(rect,p['rect']) for p in panels),
                    sum(overlap(rect,b) for b in boxes),distance,
                    abs(y-y0)+abs(x-x1))
        x,y=min(candidates,key=cost)
        panels.append(dict(rect=(x,y,x+panel_width,y+panel_height),lines=lines,
                           scale=scale,line_height=line_height))
    return panels


def render(bgr,report):
    overlay=bgr.copy()
    panels=pose_label_layout(report,bgr.shape[:2])
    # Draw leaders first, then opaque panels, so leader lines never cross text.
    for item,panel in zip(report['instances'],panels):
        x0,y0,x1,y1=panel['rect']
        center=np.rint(item['minimum_rectangle']['center_uv']).astype(int)
        anchor=(int(np.clip(center[0],x0,x1-1)),int(np.clip(center[1],y0,y1-1)))
        cv2.line(overlay,tuple(center),anchor,(200,200,200),1,cv2.LINE_AA)
    for item,panel in zip(report['instances'],panels):
        x0,y0,x1,y1=panel['rect']
        cv2.rectangle(overlay,(x0,y0),(x1-1,y1-1),(20,20,20),-1)
        color=(180,255,180) if item['stable_pose']['valid'] else (100,210,255)
        cv2.rectangle(overlay,(x0,y0),(x1-1,y1-1),color,1)
        for index,text in enumerate(panel['lines']):
            cv2.putText(overlay,text,(x0+4,y0+4+(index+1)*panel['line_height']-5),
                        0,panel['scale'],color if index==0 else (240,240,240),1,cv2.LINE_AA)
    # Keep raw geometry and the filtered marker visible even in crowded/tiny images.
    for i,item in enumerate(report['instances']):
        rectangle=item['minimum_rectangle']
        cv2.polylines(overlay,[np.rint(rectangle['box_uv']).astype(np.int32)],True,(255,255,255),2)
        for edge in rectangle['short_edges_uv']:
            ends=np.rint(edge).astype(int)
            cv2.line(overlay,tuple(ends[0]),tuple(ends[1]),(255,255,0),3)
        ends=np.rint(rectangle['short_axis_segment_uv']).astype(int)
        valid=item['candidate_pose']['valid']; stable=item['stable_pose']['valid']
        cv2.line(overlay,tuple(ends[0]),tuple(ends[1]),(0,255,0) if stable else (0,0,255) if valid else (0,165,255),2)
        center=tuple(np.rint(rectangle['center_uv']).astype(int))
        cv2.drawMarker(overlay,center,(255,255,255),cv2.MARKER_CROSS,14,2)
        intr=report.get('camera_intrinsics')
        if stable and intr:
            pose=item['stable_pose']; position=np.array(pose['position_m'])
            axis=np.array(pose['axes_camera'][0])*pose['jaw_opening_m']/2
            points=np.array([position-axis,position+axis])
            if np.all(points[:,2]>0):
                uv=np.column_stack([points[:,0]*intr['fx']/points[:,2]+intr['ppx'],
                                    points[:,1]*intr['fy']/points[:,2]+intr['ppy']])
                a,b=np.rint(uv).astype(int)
                cv2.line(overlay,tuple(a),tuple(b),(255,0,255),2)
                cv2.drawMarker(overlay,tuple(np.rint(uv.mean(axis=0)).astype(int)),(255,0,255),cv2.MARKER_TILTED_CROSS,12,2)
    return overlay
