"""Image-space minimum rectangle and explicitly disambiguated short edges."""
import cv2
import numpy as np


def minimum_rectangle(mask):
    """Enclose a single binary component. UV are image pixels, not metres.

    OpenCV's angle/width convention is not exposed. The short-axis direction is
    computed from actual vertices, then canonicalized modulo 180 degrees.
    Short-edge midpoint separation is the LONG dimension. Closing across the
    SHORT dimension instead joins the midpoints of the two LONG edges.
    """
    values = np.asarray(mask)
    if values.ndim != 2 or values.dtype.kind not in 'buif' or not np.isfinite(values).all():
        raise ValueError('Expected finite 2D binary mask')
    if not np.isin(values,[0,1,255]).all():
        raise ValueError('Expected binary mask values 0/1 or 0/255')
    points = cv2.findNonZero((values != 0).astype(np.uint8))
    if points is None:
        return dict(valid=False,reason='empty_mask')
    rect = cv2.minAreaRect(points)
    box = cv2.boxPoints(rect).astype(np.float64)
    edges = np.roll(box,-1,axis=0)-box
    lengths = np.linalg.norm(edges,axis=1)
    short_index = int(np.argmin(lengths))
    short = float(lengths[short_index])
    long = float(lengths[(short_index+1)%4])
    if short < 1e-6 or long < 1e-6:
        return dict(valid=False,reason='degenerate_rectangle')
    angle = float(np.degrees(np.arctan2(edges[short_index,1],edges[short_index,0])) % 180.)
    radians = np.radians(angle)
    unit = np.array([np.cos(radians),np.sin(radians)])
    center = np.array(rect[0],dtype=float)
    short_edges = [box[[i,(i+1)%4]].tolist() for i in (short_index,(short_index+2)%4)]
    long_midpoints = [(box[i]+box[(i+1)%4])/2 for i in ((short_index+1)%4,(short_index+3)%4)]
    return dict(valid=True,reason=None,center_uv=center.tolist(),box_uv=box.tolist(),
                short_side_px=short,long_side_px=long,aspect_ratio=long/short,
                short_edges_uv=short_edges,
                short_edge_midpoints_uv=np.mean(short_edges,axis=1).tolist(),
                long_edge_midpoints_uv=np.asarray(long_midpoints).tolist(),
                short_axis_unit_uv=unit.tolist(),short_axis_angle_deg=angle,
                short_axis_segment_uv=[(center-unit*short/2).tolist(),(center+unit*short/2).tolist()])
