"""Stateless measurement selection; no free-space or semantic inference."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Config:
    near_enabled: bool = True
    near: float = .20
    denoise: bool = True
    min_cluster_points: int = 4
    body_enabled: bool = False
    resolution: float = .03
    inflation: float = .20
    extent: float = 4.
    timeout: float = 1.
    show_raw: bool = True
    show_rejected: bool = True

    def __post_init__(self):
        if type(self.min_cluster_points) is not int or not 2 <= self.min_cluster_points <= 20000:
            raise ValueError('min_cluster_points must be an integer from 2 to 20000')
        values = [self.near, self.resolution, self.inflation, self.extent, self.timeout]
        if not all(np.isfinite(values)) or self.near < 0 or self.inflation < 0:
            raise ValueError('thresholds must be finite and nonnegative')
        if self.resolution <= 0 or self.extent <= 0 or self.timeout <= 0:
            raise ValueError('resolution/extent/timeout must be positive')
        if self.body_enabled:
            raise ValueError('body exclusion unsupported until measured geometry/TF is supplied')
        if np.ceil(2*(self.extent+self.inflation+self.resolution)/self.resolution)**2 > 300000:
            raise ValueError('padded grid exceeds 300000-cell budget')


@dataclass
class Result:
    ranges: np.ndarray
    counts: dict
    near_mask: np.ndarray
    noise_mask: np.ndarray


from scipy.ndimage import distance_transform_edt


def inflate(points, config=Config()):
    pad = config.extent + config.inflation + config.resolution
    size = int(np.ceil(2*pad/config.resolution))
    if size*size > 300000:
        raise ValueError('padded grid exceeds budget')
    occupied = np.zeros((size, size), bool)
    points = np.asarray(points).reshape(-1, 2)
    points = points[np.isfinite(points).all(axis=1) & (abs(points) < pad).all(axis=1)]
    indices = np.floor((points + pad)/config.resolution).astype(int)
    if len(indices):
        occupied[indices[:, 1], indices[:, 0]] = True
    ring = np.zeros_like(occupied)
    if occupied.any():
        distance = distance_transform_edt(~occupied, sampling=config.resolution)
        ring = (distance > 0) & (distance <= config.inflation)
    def coordinates(mask):
        y, x = np.nonzero(mask)
        xy = np.column_stack((x, y))*config.resolution-pad+config.resolution/2
        return xy[(abs(xy) <= config.extent).all(axis=1)]
    return coordinates(occupied), coordinates(ring)


def filter_ranges(ranges, angle_min, angle_increment, range_min, range_max, config=Config()):
    raw = np.asarray(ranges, dtype=float)
    valid = np.isfinite(raw) & (raw >= range_min) & (raw <= range_max)
    near = valid & (raw < config.near) & config.near_enabled
    candidate = valid & ~near
    # links[i] connects beam i to i+1; the final link is the full-circle seam.
    links = np.zeros(len(raw), bool)
    if len(raw) > 1:
        # Immediate angular neighbours only: never jump invalid beams/occlusions.
        pairs = [(np.arange(len(raw)-1), np.arange(1, len(raw)))]
        if abs(abs(angle_increment)*len(raw)-2*np.pi) <= abs(angle_increment)*1.5:
            pairs.append((np.array([len(raw)-1]), np.array([0])))
        for a, b in pairs:
            eligible = candidate[a] & candidate[b]
            a, b = a[eligible], b[eligible]
            delta = np.minimum(abs((a-b)*angle_increment), 2*np.pi-abs((a-b)*angle_increment))
            distance = np.sqrt((raw[a]-raw[b])**2 + 2*raw[a]*raw[b]*(1-np.cos(delta)))
            threshold = .04 + 1.5*np.maximum(raw[a], raw[b])*abs(angle_increment)
            ok = distance <= threshold
            links[a[ok]] = True
    # Connected runs cannot cross invalid/near beams or range discontinuities.
    if len(raw):
        labels = np.r_[0, np.cumsum(~links[:-1])]
        sizes = np.bincount(labels, weights=candidate.astype(int))
        if links[-1] and labels[0] != labels[-1]:
            combined = sizes[labels[0]] + sizes[labels[-1]]
            sizes[labels[0]] = sizes[labels[-1]] = combined
        supported = sizes[labels] >= config.min_cluster_points
    else:
        supported = np.zeros(0, bool)
    noise = candidate & ~supported & config.denoise
    keep = candidate & ~noise
    out = raw.copy()
    out[np.isfinite(raw) & ~keep] = np.nan
    return Result(out, dict(input=len(raw), invalid=int((~valid).sum()), near=int(near.sum()),
                           rejected_candidates=int(noise.sum()), retained=int(keep.sum())), near, noise)
