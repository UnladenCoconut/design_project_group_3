"""Pose of a complete planar checkerboard with a centred metric origin.

Defaults match the project board: 9x6 inner corners, 25 mm squares.
"""
import numpy as np
import cv2


def checker_pose(corners,K,pattern=(9,6),square_m=.025):
    xy=np.mgrid[0:pattern[0],0:pattern[1]].T.reshape(-1,2).astype(np.float64)
    xy=(xy-[(pattern[0]-1)/2,(pattern[1]-1)/2])*square_m
    obj=np.column_stack((xy,np.zeros(len(xy))))
    uv=np.asarray(corners,np.float64).reshape(-1,2)
    if uv.shape!=(len(obj),2):raise ValueError('Complete board required')
    result=cv2.solvePnPGeneric(obj,uv,K,np.zeros(5),flags=cv2.SOLVEPNP_IPPE)
    candidates=[]
    for rv,tv in zip(result[1],result[2]):
        rv,tv=cv2.solvePnPRefineLM(obj,uv,K,np.zeros(5),rv.copy(),tv.copy())
        rot=cv2.Rodrigues(rv)[0]
        xyz=obj@rot.T+tv.ravel()
        if np.any(xyz[:,2]<=0):continue
        projected=cv2.projectPoints(obj,rv,tv,K,np.zeros(5))[0].reshape(-1,2)
        error=np.linalg.norm(projected-uv,axis=1)
        candidates.append(dict(tvec=tv.ravel(),rotation=rot,rvec=rv.ravel(),
            rmse_px=float(np.sqrt(np.mean(error**2))),max_reprojection_px=float(error.max()),
            object_points=obj))
    if not candidates:raise ValueError('No positive-Z checkerboard pose')
    return min(candidates,key=lambda p:p['rmse_px'])
