"""Visible surface/short-width candidate, NEVER an executable TCP pose."""
import cv2
import numpy as np
from RGBD_calibration.geometry import project_depth, localize_mask


def matrix_quaternion(matrix):
    vector=cv2.Rodrigues(np.asarray(matrix,dtype=np.float64))[0].ravel()
    theta=float(np.linalg.norm(vector))
    if theta<1e-12: return np.array([0.,0.,0.,1.])
    return np.r_[vector*np.sin(theta/2)/theta,np.cos(theta/2)]


def validate_calibration(calibration, shape):
    try:
        if calibration['frame'] != 'color_optical': raise ValueError('Expected color_optical calibration')
        if not np.isfinite(calibration['scale']) or not 0 < calibration['scale'] < 1:
            raise ValueError('Invalid depth scale')
        rotation=np.asarray(calibration['rotation']); translation=np.asarray(calibration['translation'])
        if (rotation.shape!=(3,3) or translation.shape!=(3,) or not np.isfinite(rotation).all()
                or not np.isfinite(translation).all() or not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-6)
                or not np.isclose(np.linalg.det(rotation),1.,atol=1e-6)):
            raise ValueError('Invalid depth-to-color rigid calibration')
        for intr in (calibration['depth'],calibration['color']):
            if (intr['model'] not in ('none','brown_conrady','inverse_brown_conrady','modified_brown_conrady')
                    or len(intr['coeffs'])!=5 or any(float(v)!=0 for v in intr['coeffs'])):
                raise ValueError('Unsupported distortion model or coefficients')
            if (not all(np.isfinite(intr[k]) for k in ('fx','fy','ppx','ppy','width','height'))
                    or min(intr['fx'],intr['fy'],intr['width'],intr['height'])<=0):
                raise ValueError('Invalid camera intrinsics')
        if shape != (calibration['color']['height'],calibration['color']['width']):
            raise ValueError('RGB dimensions do not match color intrinsics')
    except (KeyError,TypeError) as error:
        raise ValueError('Missing or malformed calibration') from error


def invalid(reason):
    return dict(valid=False,candidate_only=True,reason=reason,position_m=None,
                quaternion_xyzw=None,jaw_opening_m=None,frame_id='color_optical')


def surface_pose(mask, rectangle, cloud, calibration):
    support, indices = localize_mask((mask>0).astype(np.uint8),cloud)
    result = invalid(support['reason'])
    result['depth_support'] = support
    if not support['valid']:
        return result
    representative=support['representative_cloud_index']
    support.update(representative_native_depth_uv=cloud['depth_uv'][representative].tolist(),
        representative_raw_depth=int(cloud['raw_depth'][representative]),
        representative_color_uv=cloud['color_uv_float'][representative].tolist())
    # Native 848px depth projected into 1280px RGB is naturally sparse. Score
    # spatial tile coverage, NOT native-point count divided by RGB pixel count.
    core=cv2.erode((mask>0).astype(np.uint8),np.ones((7,7),np.uint8))
    yy,xx=np.nonzero(core); width=mask.shape[1]
    bins_per_row=(width+7)//8
    core_tiles=np.unique((yy//8)*bins_per_row+xx//8)
    uv=cloud['color_uv'][indices]
    point_tiles=np.unique((uv[:,1]//8)*bins_per_row+uv[:,0]//8)
    coverage=float(len(np.intersect1d(point_tiles,core_tiles))/max(1,len(core_tiles)))
    support.update(spatial_tile_coverage=coverage,tile_size_rgb_px=8)
    if coverage < .25:
        result['reason']='insufficient_depth_area_coverage'; return result
    points = cloud['xyz'][indices]
    # Deterministic dominant surface consensus: robust to minority side/background samples.
    sample = points[np.linspace(0,len(points)-1,min(1500,len(points)),dtype=int)]
    rng = np.random.default_rng(0)
    best = np.zeros(len(sample),bool)
    for _ in range(64):
        a,b,c = sample[rng.choice(len(sample),3,replace=False)]
        n = np.cross(b-a,c-a)
        norm = np.linalg.norm(n)
        if norm < 1e-10: continue
        n /= norm
        inside = np.abs((sample-a)@n) <= .003
        if inside.sum() > best.sum(): best=inside
    if best.sum() < 30 or best.mean() < .7:
        result['reason']='insufficient_surface_plane_consensus'
        return result
    center = np.median(sample[best],axis=0)
    _,singular,vt = np.linalg.svd(sample[best]-center,full_matrices=False)
    if singular[1] < .005:
        result['reason']='degenerate_surface_plane'; return result
    normal = vt[-1]
    if normal@center > 0: normal=-normal
    offset = float(normal@center)
    residual = np.abs((sample-center)@normal)
    fit = residual <= .003
    if fit.mean()<.7:
        result['reason']='insufficient_refined_surface_plane_consensus'; return result
    rms = float(np.sqrt(np.mean(residual[fit]**2)))
    result['surface_plane'] = dict(normal_camera=normal.tolist(),offset_m=offset,
        inlier_fraction=float(fit.mean()),rms_m=rms,threshold_m=.003)
    intr=calibration['color']
    def intersect(uv):
        ray=np.array([(uv[0]-intr['ppx'])/intr['fx'],(uv[1]-intr['ppy'])/intr['fy'],1.])
        denominator=float(normal@ray)
        if abs(denominator)<.15: raise ValueError('grazing_surface')
        return ray*(offset/denominator)
    try:
        position=intersect(rectangle['center_uv'])
        ends=np.array([intersect(p) for p in rectangle['short_axis_segment_uv']])
    except ValueError as error:
        result['reason']=str(error); return result
    # Do not extrapolate a fitted corner patch to an unsupported image center.
    all_plane_support=np.abs((points-center)@normal)<=.003
    uv=cloud['color_uv'][indices[all_plane_support]]
    hull=cv2.convexHull(uv.astype(np.float32))
    if (cv2.pointPolygonTest(hull,tuple(map(float,rectangle['center_uv'])),False)<0
            or np.min(np.linalg.norm(uv-np.array(rectangle['center_uv']),axis=1))>10.
            or not np.isfinite(position).all() or not .15 <= position[2] <= 2.):
        result['reason']='unsupported_surface_center'; return result
    x=ends[1]-ends[0]; opening=float(np.linalg.norm(x)); x/=opening
    # x sign is canonical on each observation; tracker resolves modulo-180 equivalence.
    if x[np.argmax(np.abs(x))] < 0: x=-x
    y=np.cross(normal,x); y/=np.linalg.norm(y)
    x=np.cross(y,normal)
    matrix=np.column_stack([x,y,normal])
    result.update(valid=True,reason='visible_surface_short_width_candidate_not_TCP',
        position_m=position.tolist(),quaternion_xyzw=matrix_quaternion(matrix).tolist(),
        axes_camera=matrix.T.tolist(),jaw_opening_m=opening,
        axis_convention='tool x=short-width closing; z=surface normal toward camera; y=z cross x',
        plane_quality=float(fit.mean())*max(0.,1-rms/.003))
    return result


def enrich(report,masks,depth,calibration,min_quality,image_shape):
    cloud=None
    if depth is not None and calibration is not None:
        validate_calibration(calibration,image_shape)
        cloud=project_depth(depth,calibration)
        report['camera_intrinsics']=dict(calibration['color'])
    for item,mask in zip(report['instances'],masks):
        rectangle=item['minimum_rectangle']
        shape=min(1.,float(np.count_nonzero(mask))/max(1.,rectangle['short_side_px']*rectangle['long_side_px']))
        pose=invalid('depth_disabled_or_missing_calibration')
        if not item['closing_direction']['available']:
            pose=invalid(';'.join(item['closing_direction']['reasons']))
        elif cloud is not None:
            pose=surface_pose(mask,rectangle,cloud,calibration)
        components=dict(shape_fill=shape)
        if cloud is not None:
            components['depth_support']=min(1.,pose.get('depth_support',{}).get('spatial_tile_coverage',0))
            components['plane_fit']=pose.get('plane_quality',0.)
        score=float(min(components.values()))
        item['quality']=dict(score=score,threshold=min_quality,passed=score>=min_quality,
            components=components,meaning='deterministic geometric quality; NOT class probability',aggregation='minimum')
        if score<min_quality and pose['valid']:
            pose.update(valid=False,reason='quality_below_threshold',position_m=None,quaternion_xyzw=None,jaw_opening_m=None)
        item.update(confidence=None,candidate_pose=pose,
            stable_pose=invalid('unconfirmed_single_observation'),grasp_pose_valid=False)
    report.update(depth_enabled=depth is not None,candidate_pose_count=sum(i['candidate_pose']['valid'] for i in report['instances']))
