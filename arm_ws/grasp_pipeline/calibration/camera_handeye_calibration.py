#!/usr/bin/python3
"""Eye-in-hand camera calibration: solves T_flange_color (colour optical frame -> controller flange). Run directly in VS Code.

Board: 9x6 inner corners, 25 mm squares, laid flat where the blocks normally sit (same height).

Steps
-----
1. MODE = 'capture' -> run: a live view opens (the RealSense ROS driver must be stopped first).
   Each time the arm reaches a pose and has settled 1-2 s: press space to save
   data/handeye_images/view_XX.png, and fill that view's mc.get_coords() into COORDS below with the same number.
   Press q to quit. 15-20 views, centred on the inspection pose (camera looking straight down, 20-30 cm),
   tilting 15-30 deg about different axes and turning J6. The whole board (54 corners) must be visible in every frame.
   (You can also save 640x480 colour images some other way, as long as names follow view_01.png ...)
2. MODE = 'solve' -> run: detect corners -> OpenCV calibrateHandEye (several methods) -> pick the most
   consistent one using held-out views -> write data/handeye_result_<time>.json
3. Optional method A (touch points): fill TOUCH (corner index -> get_coords with the pen tip on that corner).
   Corner indices come from the numbers on data/handeye_annotated/view_01.png (view 1 is the reference; run solve once to get it).
   The tip offset is read automatically from the latest gripper_TCP_calibration result.

The board must not move at any point.
"""

# ============================ Fill in ============================
MODE = 'solve'                    # 'capture' or 'solve'

# view number: (x, y, z, rx, ry, rz)   <- mc.get_coords() once the arm has reached the pose
COORDS = {
    1: None,
    2: None,
    3: None,
    4: None,
    5: None,
    6: None,
    7: None,
    8: None,
    9: None,
    10: None,
    11: None,
    12: None,
    13: None,
    14: None,
    15: None,
}

# Optional method A: corner index (from the annotated view_01.png): get_coords with the pen tip on that corner
TOUCH = {
    # 0: (x, y, z, rx, ry, rz),
    # 8: (...),
    # 45: (...),
    # 53: (...),
}

HOLDOUT_VIEWS = 3                 # the last 3 valid views are not used for solving, only for checking
PATTERN = (9, 6)                  # inner corners
SQUARE_MM = 25.0
COORDS_EULER = 'xyz'              # controller convention R = Rz @ Ry @ Rx (assumed)
# D435 134322071576 colour 640x480 factory intrinsics (RGBD_calibration/data/d435_134322071576.json)
K = [[604.205078, 0.0, 323.181274], [0.0, 603.242737, 252.501358], [0.0, 0.0, 1.0]]
IMAGE_SIZE = (640, 480)
# =================================================================

import json
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
IMAGE_DIR = HERE / 'data' / 'handeye_images'
ANNOTATED_DIR = HERE / 'data' / 'handeye_annotated'
K = np.array(K, float)
FLIP = np.diag([-1.0, -1.0, 1.0, 1.0])        # 180 deg about the board z axis (the origin is the board centre)
METHODS = dict(TSAI=cv2.CALIB_HAND_EYE_TSAI, PARK=cv2.CALIB_HAND_EYE_PARK,
               HORAUD=cv2.CALIB_HAND_EYE_HORAUD, DANIILIDIS=cv2.CALIB_HAND_EYE_DANIILIDIS)


# ---------------------------------------------------------------- basic geometry
def coords_to_T(c):
    """get_coords (mm, deg) -> T_base_flange (m)."""
    c = np.asarray(c, float)
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler(COORDS_EULER, c[3:], degrees=True).as_matrix()
    t[:3, 3] = c[:3] / 1000
    return t


def make_T(r, t):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = r, np.ravel(t)
    return m


def board_points():
    """Board model points in OpenCV corner order, origin at the board centre, metres."""
    xy = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2).astype(float)
    xy = (xy - [(PATTERN[0] - 1) / 2, (PATTERN[1] - 1) / 2]) * SQUARE_MM / 1000
    return np.column_stack([xy, np.zeros(len(xy))])


def pose_spread(ts):
    """Spread of a set of rigid transforms: mean, max translation deviation (mm), max rotation deviation (deg)."""
    mean_r = Rotation.from_matrix([t[:3, :3] for t in ts]).mean()
    mean_t = np.mean([t[:3, 3] for t in ts], axis=0)
    dt = [np.linalg.norm(t[:3, 3] - mean_t) * 1000 for t in ts]
    dr = [np.degrees((mean_r.inv() * Rotation.from_matrix(t[:3, :3])).magnitude()) for t in ts]
    return make_T(mean_r.as_matrix(), mean_t), dt, dr


# ---------------------------------------------------------------- capture
def capture():
    import pyrealsense2 as rs
    IMAGE_DIR.mkdir(parents=True, exist_ok=True)
    n = max([int(p.stem.split('_')[1]) for p in IMAGE_DIR.glob('view_*.png')] + [0])
    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, *IMAGE_SIZE, rs.format.bgr8, 30)
    pipe.start(cfg)
    print('Space = save the next view, q = quit. The RealSense ROS driver must be stopped.')
    try:
        while True:
            img = np.asanyarray(pipe.wait_for_frames().get_color_frame().get_data())
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ok, corners = cv2.findChessboardCornersSB(gray, PATTERN)
            view = img.copy()
            cv2.drawChessboardCorners(view, PATTERN, corners, ok)
            cv2.putText(view, f'next: view_{n + 1:02d}  board {"OK" if ok else "NOT FOUND"}', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0) if ok else (0, 0, 255), 2)
            cv2.imshow('handeye capture', view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            if key == ord(' '):
                if not ok:
                    print('  board not fully detected, not saved')
                    continue
                n += 1
                cv2.imwrite(str(IMAGE_DIR / f'view_{n:02d}.png'), img)
                print(f'  saved view_{n:02d}.png -> now fill COORDS[{n}] = mc.get_coords()')
    finally:
        pipe.stop()
        cv2.destroyAllWindows()


# ---------------------------------------------------------------- detection
def detect(path):
    img = cv2.imread(str(path))
    if img is None or (img.shape[1], img.shape[0]) != IMAGE_SIZE:
        raise ValueError(f'{path.name}: must be a {IMAGE_SIZE[0]}x{IMAGE_SIZE[1]} colour image (intrinsics are for this resolution)')
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, PATTERN, flags=cv2.CALIB_CB_ACCURACY)
    if not ok:
        ok, corners = cv2.findChessboardCorners(gray, PATTERN)
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
    if not ok:
        raise ValueError(f'{path.name}: not all 54 corners detected')
    uv = corners.reshape(-1, 2).astype(float)
    obj = board_points()
    ok, rv, tv = cv2.solvePnP(obj, uv, K, None, flags=cv2.SOLVEPNP_IPPE)
    rv, tv = cv2.solvePnPRefineLM(obj, uv, K, None, rv, tv)
    err = np.linalg.norm(cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2) - uv, axis=1)
    return dict(img=img, uv=uv, T_color_board=make_T(cv2.Rodrigues(rv)[0], tv), rmse_px=float(np.sqrt(np.mean(err ** 2))))


def annotate(views):
    ANNOTATED_DIR.mkdir(parents=True, exist_ok=True)
    for n, v in views.items():
        img = v['img'].copy()
        uv = v['uv']
        if v['flipped']:
            uv = uv[::-1]                     # show indices in the reference ordering
        for i, (u, w) in enumerate(uv):
            cv2.circle(img, (int(u), int(w)), 2, (0, 0, 255), -1)
            cv2.putText(img, str(i), (int(u) + 2, int(w) - 2), cv2.FONT_HERSHEY_SIMPLEX, .3,
                        (0, 255, 255) if i else (0, 0, 255), 1)
        cv2.imwrite(str(ANNOTATED_DIR / f'view_{n:02d}.png'), img)


# ---------------------------------------------------------------- solve
def solve_ax_xb(views, keys, method):
    if not hasattr(cv2, 'calibrateHandEye'):
        raise RuntimeError(f'this OpenCV ({cv2.__version__}) lacks calibrateHandEye; use the system /usr/bin/python3 (OpenCV 4.x)')
    r_g, t_g, r_c, t_c = [], [], [], []
    for k in keys:
        f, c = views[k]['T_base_flange'], views[k]['T_color_board_used']
        r_g.append(f[:3, :3]), t_g.append(f[:3, 3]), r_c.append(c[:3, :3]), t_c.append(c[:3, 3])
    r, t = cv2.calibrateHandEye(r_g, t_g, r_c, t_c, method=method)
    return make_T(r, t)


def board_in_base(views, keys, X):
    return [views[k]['T_base_flange'] @ X @ views[k]['T_color_board_used'] for k in keys]


def fix_flips(views, keys):
    """findChessboardCorners may reverse the whole corner order (180 deg). Using view 1 as reference, flip
    views whose board pose disagrees by about 180 deg, then re-solve; at most 3 passes."""
    for v in views.values():
        v['flipped'] = False
        v['T_color_board_used'] = v['T_color_board']
    for _ in range(3):
        X = solve_ax_xb(views, keys, cv2.CALIB_HAND_EYE_PARK)
        ref = views[keys[0]]['T_base_flange'] @ X @ views[keys[0]]['T_color_board_used']
        changed = False
        for k in views:
            v = views[k]
            here = v['T_base_flange'] @ X @ v['T_color_board_used']
            other = v['T_base_flange'] @ X @ v['T_color_board_used'] @ FLIP
            ang = lambda t: (Rotation.from_matrix(ref[:3, :3]).inv() * Rotation.from_matrix(t[:3, :3])).magnitude()
            if ang(other) + 0.3 < ang(here):
                v['flipped'] = not v['flipped']
                v['T_color_board_used'] = v['T_color_board_used'] @ FLIP
                changed = True
        if not changed:
            break


def evaluate(views, keys, X):
    """Board pose in base from each view should be identical; the spread is the error estimate."""
    _, dt, dr = pose_spread(board_in_base(views, keys, X))
    return dict(max_mm=float(max(dt)), rms_mm=float(np.sqrt(np.mean(np.square(dt)))), max_deg=float(max(dr)))


def holdout_check(views, train, test, X):
    """Board pose from the training views -> reproject into held-out images; pixel error."""
    T_base_board, _, _ = pose_spread(board_in_base(views, train, X))
    errs = {}
    for k in test:
        T_cb = np.linalg.inv(views[k]['T_base_flange'] @ X) @ T_base_board
        if views[k]['flipped']:
            T_cb = T_cb @ FLIP
        rv = cv2.Rodrigues(T_cb[:3, :3])[0]
        uv = cv2.projectPoints(board_points(), rv, T_cb[:3, 3], K, None)[0].reshape(-1, 2)
        errs[k] = float(np.sqrt(np.mean(np.sum((uv - views[k]['uv']) ** 2, axis=1))))
    return errs


def touch_board(views):
    """Method A: touched corners -> T_base_board (Kabsch)."""
    files = sorted((HERE / 'data').glob('gripper_tcp_*.json'))
    if not files:
        raise ValueError('TOUCH is filled in but no gripper_TCP_calibration result was found')
    res = json.loads(files[-1].read_text())
    tip = np.array((res.get('controller_get_coords') or res['urdf_fk'])['tip_flange_mm']) / 1000
    obj = board_points()
    idx = sorted(TOUCH)
    measured = np.array([(coords_to_T(TOUCH[i]) @ np.r_[tip, 1])[:3] for i in idx])
    model = obj[idx]
    mc, bc = measured.mean(0), model.mean(0)
    u, _, vt = np.linalg.svd((model - bc).T @ (measured - mc))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, 1, d]) @ u.T
    T = make_T(r, mc - r @ bc)
    res_mm = np.linalg.norm((model @ r.T + T[:3, 3]) - measured, axis=1) * 1000
    return T, dict(tcp_file=files[-1].name, corners=idx, residual_mm=res_mm.round(2).tolist(),
                   rms_mm=float(np.sqrt(np.mean(res_mm ** 2))))


def solve():
    paths = {int(p.stem.split('_')[1]): p for p in IMAGE_DIR.glob('view_*.png')}
    views = {}
    for n in sorted(paths):
        try:
            v = detect(paths[n])
        except ValueError as e:
            print('  skipped ' + str(e))
            continue
        v['T_base_flange'] = coords_to_T(COORDS[n]) if COORDS.get(n) is not None else None
        views[n] = v
    if views:
        for v in views.values():
            v.setdefault('flipped', False)
        annotate(views)
        print(f'Annotated images: {ANNOTATED_DIR} (corner indices; red 0 = origin end)')
    views = {n: v for n, v in views.items() if v['T_base_flange'] is not None}
    print(f'Usable views (image + COORDS): {len(views)}')
    for n, v in views.items():
        print(f'  view_{n:02d}: reprojection {v["rmse_px"]:.2f} px, distance {v["T_color_board"][2, 3] * 1000:.0f} mm')
    if len(views) < 5 + HOLDOUT_VIEWS:
        print(f'Need at least {5 + HOLDOUT_VIEWS} views (15-20 recommended).')
        return
    keys = sorted(views)
    train, test = keys[:-HOLDOUT_VIEWS], keys[-HOLDOUT_VIEWS:]
    fix_flips(views, train)
    annotate(views)
    flipped = [k for k in keys if views[k]['flipped']]
    if flipped:
        print(f'  views with reversed corner order (corrected automatically): {flipped}')
    rots = [views[k]['T_base_flange'][:3, :3] for k in train]
    spread = max(np.degrees(Rotation.from_matrix(a.T @ b).magnitude()) for a in rots for b in rots)
    print(f'  max rotation between training views: {spread:.1f} deg' + ('  (warning: under 30 deg, tilt more)' if spread < 30 else ''))

    results = {}
    print('\n=== Method B: AX=XB (OpenCV calibrateHandEye) ===')
    for name, m in METHODS.items():
        X = solve_ax_xb(views, train, m)
        ev = evaluate(views, train, X)
        hold = holdout_check(views, train, test, X)
        results[name] = dict(T_flange_color_m=X.tolist(), train=ev, holdout_px=hold)
        print(f'  {name:10s} t=[{X[0,3]*1000:7.1f},{X[1,3]*1000:7.1f},{X[2,3]*1000:7.1f}] mm  '
              f'board-in-base spread max {ev["max_mm"]:.1f} mm / {ev["max_deg"]:.2f} deg   '
              f'held-out reprojection ' + ' '.join(f'{v:.1f}' for v in hold.values()) + ' px')
    best = min(results, key=lambda k: np.mean(list(results[k]['holdout_px'].values())))
    print(f'  -> picked {best} (smallest held-out reprojection error)')

    method_a = None
    if TOUCH:
        print('\n=== Method A: touched points + every view ===')
        T_base_board, info = touch_board(views)
        print(f'  touch fit residual RMS {info["rms_mm"]:.2f} mm, per point {info["residual_mm"]}')
        candidates = []
        for reversed_idx, T in ((False, T_base_board), (True, T_base_board @ FLIP)):
            xs = [np.linalg.inv(views[k]['T_base_flange']) @ T @ np.linalg.inv(views[k]['T_color_board_used'])
                  for k in keys]
            candidates.append((reversed_idx,) + pose_spread(xs))
        reversed_idx, X_a, dt, dr = min(candidates, key=lambda c: max(c[2]))
        info['indices_reversed'] = reversed_idx
        if reversed_idx:
            print('  note: the touched corner indices use the reverse of the reference order (i <-> 53-i); handled automatically')
        method_a = dict(T_flange_color_m=X_a.tolist(), per_view_spread_max_mm=float(max(dt)),
                        per_view_spread_max_deg=float(max(dr)), touch=info)
        Xb = np.array(results[best]['T_flange_color_m'])
        diff_t = np.linalg.norm(X_a[:3, 3] - Xb[:3, 3]) * 1000
        diff_r = np.degrees(Rotation.from_matrix(X_a[:3, :3].T @ Xb[:3, :3]).magnitude())
        print(f'  t=[{X_a[0,3]*1000:.1f},{X_a[1,3]*1000:.1f},{X_a[2,3]*1000:.1f}] mm, per-view spread max {max(dt):.1f} mm / {max(dr):.2f} deg')
        print(f'  vs method B ({best}): {diff_t:.1f} mm / {diff_r:.2f} deg' +
              ('  -> consistent' if diff_t < 5 and diff_r < 1 else '  -> inconsistent; check the touch points and corner indices'))

    X = np.array(results[best]['T_flange_color_m'])
    out = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), selected_method=best, T_flange_color_m=X.tolist(),
               frame='color optical -> controller flange (get_coords convention, Euler ' + COORDS_EULER + ')',
               pattern=list(PATTERN), square_mm=SQUARE_MM, K=K.tolist(), train_views=train, holdout_views=test,
               flipped_views=flipped, methods=results, method_a=method_a,
               coords={str(k): list(COORDS[k]) for k in keys})
    path = HERE / 'data' / ('handeye_result_' + time.strftime('%Y%m%d-%H%M%S') + '.json')
    path.write_text(json.dumps(out, indent=2))
    print(f'\nSaved: {path}')
    print('To use it: in grasp_pipeline config/default.yaml set calibration.handeye_source to this file and update handeye_sha256 (sha256sum).')
    print('Rule of thumb: board-in-base spread < 3 mm and held-out reprojection < 3 px is usable; above 10 px, check COORDS and views first.')


if __name__ == '__main__':
    capture() if MODE == 'capture' else solve()
