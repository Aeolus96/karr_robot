#!/usr/bin/env python3
"""One-time step: turn photos, public imagery and public lidar into the vector site data that build_site.py reads.

    python3 karr_gazebo/tools/prepare_site.py <Empty-Course DJI DNG> [--cache DIR]

Runs on a dev laptop (not needed in the container). Needs: numpy scipy pillow pyyaml rawpy pyproj laspy lazrs
scikit-image shapely, e.g.  python3 -m venv ~/.venvs/site && ~/.venvs/site/bin/pip install <those>.
Downloads (cached in --cache, default ~/.cache/karr_site): USDA NAIP 2022 imagery from the USGS image service and
four USGS 3DEP 2016 lidar tiles. Both are public domain.

Inputs:  site/<site>/trace.yaml  (layout: only used here to find the lot, where the old lidar is smoothed)
Outputs (committed, small):  site/<site>/
  paint.yaml     lane paint polygons (white tape, yellow tape, faded stall paint) from the drone photo, 1.5 cm source
  trees.yaml     trees and bushes: position, crown radius, height (2016 lidar + growth), kind
  terrain.npz    ground height grid, 0.5 m (2016 lidar; smoothed over the rebuilt lot so only the general slope stays)
"""
import argparse
import math
import urllib.request
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi

PKG = Path(__file__).resolve().parents[1]

# ===================================== CONFIG =========================================================
SITE = 'igvc_ou'
LAT0, LON0 = 42.66822, -83.21680          # must match site.yaml datum
Z0_NAVD88 = 271.15                         # lidar height (NAVD88 m) that becomes local z = 0
HFOV_DEG = 2 * np.degrees(np.arctan(17.3 / 24.0))     # DJI Mini 5 Pro, 24 mm equivalent
YAW_FIX_DEG = 1.6                          # compass correction (robot GPS tracks + second photo agree)
ISLAND = (-246.0, 94.0, -60.0, 52.0)       # e_min, e_max, n_min, n_max (must match site.yaml island)
DRONE = (-34.0, 74.0, -45.0, 34.0)         # part of the island taken from the drone photo
PAINT = (-34.0, 62.0, -40.0, 30.0)         # lane paint area (course + parking-test lines east of it)
RES = 0.10                                  # surface classification grid
RES_PAINT = 0.015
CLEAR = [(-34.0, -26.0, -9.0, 10.0), (-15.0, -8.5, -3.0, 7.0)]   # tent + pit gear on photo day -> plain pavement
NAIP_URL = 'https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPPlus/ImageServer/exportImage'
LIDAR = 'https://rockyweb.usgs.gov/vdelivery/Datasets/Staged/Elevation/LPC/Projects/MI_31County_2016_A16/' \
        'MI_31Co_Oakland_2016/LAZ/USGS_LPC_MI_31County_2016_A16_{}.laz'
LIDAR_TILES = ['430425', '430427', '432425', '432427']
TREE_GROWTH = 1.5                          # m added to 2016 lidar tree heights
SIMPLIFY = 0.12                            # m, surface outline simplification
LOT_SMOOTH_SIGMA = 8.0                     # m, terrain smoothing over the lot (old 2016 surface -> general slope)
# ======================================================================================================



def enu_tf():
    from pyproj import Transformer
    return Transformer.from_crs(4326, f'+proj=aeqd +lat_0={LAT0} +lon_0={LON0} +datum=WGS84 +units=m', always_xy=True)


def grid(extent, res):
    e0, e1, n0, n1 = extent
    return np.meshgrid(np.arange(e0, e1, res) + res / 2, np.arange(n1, n0, -res) - res / 2)


# ===================================== drone photo ===================================================
def read_dng(path):
    import rawpy
    with rawpy.imread(str(path)) as r:
        rgb = r.postprocess(use_camera_wb=True, output_bps=8)
    meta = {}
    head = Path(path).read_bytes()[:400000].decode('latin-1')
    for k in ('GpsLatitude', 'GpsLongitude', 'RelativeAltitude', 'GimbalYawDegree'):
        i = head.find(f'drone-dji:{k}="')
        meta[k] = float(head[i + len(k) + 12:].split('"')[0])
    return rgb, meta


def rectify(rgb, meta, extent, res):
    """Sample the photo on an ENU grid (rows north -> south). Flat ground, pinhole, nadir."""
    H, W, _ = rgb.shape
    s = 2 * meta['RelativeAltitude'] * np.tan(np.radians(HFOV_DEG) / 2) / W
    ed, nd = enu_tf().transform(meta['GpsLongitude'], meta['GpsLatitude'])
    psi = np.radians(meta['GimbalYawDegree'] + YAW_FIX_DEG)
    E, N = grid(extent, res)
    de, dn = E - ed, N - nd
    u = (de * np.cos(psi) - dn * np.sin(psi)) / s + W / 2
    v = H / 2 - (de * np.sin(psi) + dn * np.cos(psi)) / s
    return np.stack([ndi.map_coordinates(rgb[..., c].astype(np.float32), [v, u], order=1, cval=0)
                     for c in range(3)], -1)


def classify(img, res):
    r, g, b = img[..., 0], img[..., 1], img[..., 2]
    mx, mn = img.max(-1), img.min(-1)
    sat = (mx - mn) / np.maximum(mx, 1)
    yellow = (r > 140) & (r - b > 50) & (b < 0.72 * r)
    veg = (sat > 0.2) & (g > b + 12) & (g >= r - 6) & ~yellow
    k = max(3, int(1.0 / res))
    lum = img.mean(-1)
    rough = np.sqrt(np.maximum(ndi.uniform_filter(lum ** 2, k) - ndi.uniform_filter(lum, k) ** 2, 0)) > 16
    vegf = ndi.uniform_filter(veg.astype(np.float32), k)
    canopy = (vegf > 0.6) & ((ndi.uniform_filter((veg & (mx < 85)).astype(np.float32), k) > 0.35) | rough)
    white = (mn > 195) & (sat < 0.12)
    stall = (r > 135) & (r - b > 18) & (mn < 172) & ~yellow & ~veg
    concrete = (mn > 170) & (sat < 0.2) & ~white
    stall &= ~ndi.binary_dilation(ndi.binary_opening(concrete, iterations=3), iterations=max(1, int(0.8 / res)))
    dark = (mx < 95) & ~veg
    it = max(1, int(0.3 / res))
    thick = ndi.binary_dilation(ndi.binary_opening(white, iterations=it), iterations=it + 2)
    white &= ~thick
    dark |= thick
    return dict(veg=veg, canopy=canopy, white=white, yellow=yellow, stall=stall, concrete=concrete, dark=dark)


def rect_mask(extent, res, rects):
    E, N = grid(extent, res)
    m = np.zeros(E.shape, bool)
    for a, b, c, d in rects:
        m |= (E >= a) & (E <= b) & (N >= c) & (N <= d)
    return m






# ===================================== NAIP + lidar ==================================================
def naip(cache):
    """NAIP over the island, resampled to the 10 cm ENU grid."""
    from pyproj import Transformer
    T = Transformer.from_crs(f'+proj=aeqd +lat_0={LAT0} +lon_0={LON0} +datum=WGS84 +units=m', 3857, always_xy=True)
    e0, e1, n0, n1 = ISLAND
    xs, ys = T.transform([e0 - 5, e1 + 5, e1 + 5, e0 - 5], [n0 - 5, n0 - 5, n1 + 5, n1 + 5])
    bb = (min(xs), min(ys), max(xs), max(ys))
    k = 1 / math.cos(math.radians(LAT0))
    W, H = int((bb[2] - bb[0]) / (0.15 * k)), int((bb[3] - bb[1]) / (0.15 * k))
    f = cache / f'naip_{SITE}.png'
    if not f.exists():
        url = (f'{NAIP_URL}?bbox={bb[0]},{bb[1]},{bb[2]},{bb[3]}&bboxSR=3857&imageSR=3857&size={W},{H}'
               f'&format=png&interpolation=RSP_BilinearInterpolation&f=image')
        print('  downloading NAIP', W, 'x', H)
        urllib.request.urlretrieve(url, f)
    a = np.asarray(Image.open(f).convert('RGB')).astype(np.float32)
    E, N = grid(ISLAND, RES)
    x, y = T.transform(E, N)
    u = (x - bb[0]) / (bb[2] - bb[0]) * a.shape[1] - 0.5
    v = (bb[3] - y) / (bb[3] - bb[1]) * a.shape[0] - 0.5
    return np.stack([ndi.map_coordinates(a[..., c], [v, u], order=1) for c in range(3)], -1)


def lidar(cache):
    """Ground and above-ground points in local ENU metres (z NAVD88)."""
    import laspy
    from pyproj import Transformer
    to_ll = Transformer.from_crs(6499, 4326, always_xy=True)
    T = enu_tf()
    f = cache / f'lidar_{SITE}.npy'
    if f.exists():
        return np.load(f)
    pts = []
    for t in LIDAR_TILES:
        p = cache / f'lidar_{t}.laz'
        if not p.exists():
            print('  downloading lidar tile', t)
            urllib.request.urlretrieve(LIDAR.format(t), p)
        las = laspy.read(p)
        lon, lat = to_ll.transform(np.asarray(las.x), np.asarray(las.y))
        e, n = T.transform(lon, lat)
        m = (e > ISLAND[0] - 10) & (e < ISLAND[1] + 10) & (n > ISLAND[2] - 10) & (n < ISLAND[3] + 10)
        pts.append(np.c_[e[m], n[m], np.asarray(las.z)[m] * 0.3048, np.asarray(las.classification)[m]])
    P = np.vstack(pts).astype(np.float32)
    np.save(f, P)
    return P


# ===================================== vectorising ===================================================
def vectorize(mask, extent, res, simplify, min_area):
    """Binary raster -> shapely (Multi)Polygon with holes, smoothed and simplified."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from skimage.measure import find_contours
    e0, _, _, n1 = extent
    sm = ndi.gaussian_filter(mask.astype(np.float32), 1.0)
    sm = np.pad(sm, 1)
    polys = []
    for c in find_contours(sm, 0.5):
        if len(c) < 4:
            continue
        xy = np.c_[e0 + (c[:, 1] - 1 + 0.5) * res, n1 - (c[:, 0] - 1 + 0.5) * res]
        p = Polygon(xy).buffer(0)
        if p.area >= min_area * 0.1:
            polys.append(p)
    # even-odd: XOR of all ring polygons gives the right holes
    shape = None
    for p in sorted(polys, key=lambda q: -q.area):
        shape = p if shape is None else shape.symmetric_difference(p)
    if shape is None:
        return None
    shape = shape.simplify(simplify, preserve_topology=True).buffer(0)
    parts = [g for g in getattr(shape, 'geoms', [shape]) if g.area >= min_area]
    return unary_union(parts) if parts else None


def to_lists(geom, nd=3):
    """shapely -> [{outer: [[e,n],...], holes: [[...],...]}]"""
    out = []
    if geom is None:
        return out
    for p in getattr(geom, 'geoms', [geom]):
        if p.geom_type != 'Polygon' or p.area < 0.05:
            continue
        r = lambda ring: [[round(x, nd), round(y, nd)] for x, y in list(ring.coords)[:-1]]   # noqa: E731
        out.append({'outer': r(p.exterior), 'holes': [r(h) for h in p.interiors if h.length > 0.3]})
    return out




# ===================================== trees =========================================================
def find_trees(canopy, extent, res, P, kinds_rule):
    """Split the canopy into crowns (watershed on distance), heights from 2016 lidar above-ground points."""
    from skimage.feature import peak_local_max
    from skimage.segmentation import watershed
    e0, _, _, n1 = extent
    canopy = ndi.binary_opening(canopy, iterations=3)
    dist = ndi.distance_transform_edt(canopy) * res
    peaks = peak_local_max(dist, min_distance=int(2.2 / res), threshold_abs=0.7, labels=ndi.label(canopy)[0])
    markers = np.zeros(canopy.shape, int)
    markers[tuple(peaks.T)] = np.arange(1, len(peaks) + 1)
    seg = watershed(-dist, markers, mask=canopy)
    # lidar: height above ground per point
    from scipy.spatial import cKDTree
    gnd = P[P[:, 3] == 2]
    tree = cKDTree(gnd[:, :2])
    ng = P[P[:, 3] != 2]
    _, idx = tree.query(ng[:, :2])
    hag = ng[:, 2] - gnd[idx, 2]
    i_ng = ((n1 - ng[:, 1]) / res).astype(int)
    j_ng = ((ng[:, 0] - e0) / res).astype(int)
    ok = (i_ng >= 0) & (i_ng < seg.shape[0]) & (j_ng >= 0) & (j_ng < seg.shape[1])
    lab_ng = np.zeros(len(ng), int)
    lab_ng[ok] = seg[i_ng[ok], j_ng[ok]]
    hmax = ndi.maximum(np.where(lab_ng > 0, hag, 0), lab_ng, range(1, len(peaks) + 1)) if len(peaks) else []
    out = []
    areas = ndi.sum(np.ones_like(seg), seg, range(1, len(peaks) + 1)) * res * res
    for k, ((i, j), a) in enumerate(zip(peaks, areas)):
        e, n = float(e0 + (j + 0.5) * res), float(n1 - (i + 0.5) * res)
        r = float(np.clip(math.sqrt(a / math.pi), 0.6, 7.5))
        h_l = float(hmax[k]) if len(peaks) else 0.0
        kind = kinds_rule(e, n, r)
        if h_l > 2.0:
            h = h_l + TREE_GROWTH
        else:                                       # not in the 2016 lidar (planted later): size from crown
            h = {'conifer': 3.0 * r + 0.5, 'bush': 1.2 * r + 0.3}.get(kind, 2.3 * r + 2.0)
        if kind == 'bush':
            h = min(h, 3.0)
        out.append(dict(e=round(e, 2), n=round(n, 2), r=round(r, 2), h=round(float(min(h, 24.0)), 1), kind=kind))
    return out


# ===================================== main ==========================================================
def main():
    from shapely.ops import unary_union
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dng')
    ap.add_argument('--cache', default=str(Path.home() / '.cache' / 'karr_site'))
    a = ap.parse_args()
    cache = Path(a.cache); cache.mkdir(parents=True, exist_ok=True)
    out = PKG / 'site' / SITE
    trace = yaml.safe_load(open(out / 'trace.yaml'))
    site = yaml.safe_load(open(out / 'site.yaml'))
    conifer_north = site.get('trees', {}).get('conifer_north_of', 24.0)

    print('drone photo')
    rgb, meta = read_dng(a.dng)
    img = rectify(rgb, meta, DRONE, 0.025)
    m = classify(img, 0.025)
    drone_canopy = ndi.zoom(m['canopy'].astype(np.uint8), 0.25, order=0).astype(bool)
    del img, m

    print('NAIP: canopy outside the drone photo')
    nimg = naip(cache)
    r, g, b = nimg[..., 0], nimg[..., 1], nimg[..., 2]
    lum = nimg.mean(-1)
    n_canopy = (lum < 115) & (g >= b - 4) & (g >= r - 6)
    canopy = ndi.uniform_filter(n_canopy.astype(np.float32), 9) > 0.5
    i0 = int(round((ISLAND[3] - DRONE[3]) / RES)); j0 = int(round((DRONE[0] - ISLAND[0]) / RES))
    hh, ww = min(drone_canopy.shape[0], canopy.shape[0] - i0), min(drone_canopy.shape[1], canopy.shape[1] - j0)
    canopy[i0:i0 + hh, j0:j0 + ww] = drone_canopy[:hh, :ww]

    # Surfaces (lot, roads, sidewalks, grass) are hand-traced in trace.yaml; build_site.py assembles them. Here they
    # only decide where the lidar is smoothed (the lot) below.
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from build_site import site_geometry
    geo = site_geometry(site, trace)

    print('paint')
    img = rectify(rgb, meta, PAINT, RES_PAINT)
    m = classify(img, RES_PAINT)
    clear = rect_mask(PAINT, RES_PAINT, CLEAR)
    paint = {}
    for name, mk, mina in (('white', m['white'], 0.004), ('yellow', m['yellow'], 0.004), ('stall', m['stall'], 0.02)):
        mk = ndi.binary_closing(mk & ~clear, iterations=1)
        lab, n = ndi.label(mk)
        if n:
            ar = ndi.sum(np.ones_like(lab), lab, range(1, n + 1)) * RES_PAINT ** 2
            mk &= np.isin(lab, np.nonzero(ar >= mina)[0] + 1)
        geom = vectorize(mk, PAINT, RES_PAINT, 0.006, mina)
        paint[name] = to_lists(geom, 3)
        print(f'  {name}: {len(paint[name])} polygons')
    del img, m
    (out / 'paint.yaml').write_text(
        '# GENERATED by tools/prepare_site.py from the 2026-06-01 drone photo (1.5 cm). Tape and paint outlines,\n'
        '# local metres. build_site.py turns them into thin meshes just above the pavement.\n'
        + yaml.safe_dump(paint, default_flow_style=None, width=1000))

    print('lidar: terrain and tree heights')
    P = lidar(cache)
    gnd = P[P[:, 3] == 2]
    from scipy.interpolate import griddata
    tr = 0.5
    E, N = grid(ISLAND, tr)
    z = griddata(gnd[:, :2], gnd[:, 2], (E, N), method='linear')
    z = np.where(np.isnan(z), griddata(gnd[:, :2], gnd[:, 2], (E, N), method='nearest'), z)
    # lot = pavement (not concrete/grass/road): keep only the general slope there
    from shapely import contains_xy
    raised_or_road = unary_union([geo['raised'], geo['road']])
    lot = ~contains_xy(raised_or_road, E, N)
    w = ndi.gaussian_filter(lot.astype(np.float32), LOT_SMOOTH_SIGMA / tr)
    z_lot = ndi.gaussian_filter(np.where(lot, z, 0), LOT_SMOOTH_SIGMA / tr) / np.maximum(w, 1e-3)
    z_lot = np.where(w > 0.05, z_lot, ndi.gaussian_filter(z, LOT_SMOOTH_SIGMA / tr))
    z_out = ndi.gaussian_filter(z, 0.75 / tr)
    blend = ndi.gaussian_filter(lot.astype(np.float32), 3.0 / tr)
    zz = blend * z_lot + (1 - blend) * z_out - Z0_NAVD88
    np.savez_compressed(out / 'terrain.npz', z=zz.astype(np.float32), e0=ISLAND[0], n1=ISLAND[3], res=tr,
                        note='GENERATED by tools/prepare_site.py: USGS 3DEP 2016 ground, smoothed over the lot')
    print(f'  terrain z {zz.min():.2f}..{zz.max():.2f} m')

    def kinds(e, n, r):
        if r < 1.4:
            return 'bush'
        if n > conifer_north:
            return 'conifer'
        return 'deciduous'
    canopy &= ~rect_mask(ISLAND, RES, CLEAR)
    trees = find_trees(canopy, ISLAND, RES, P, kinds)
    (out / 'trees.yaml').write_text(
        '# GENERATED by tools/prepare_site.py: crowns from the drone photo / NAIP canopy, heights from 2016 lidar\n'
        f'# + {TREE_GROWTH} m growth (crown-size guess where the tree is newer). kind: deciduous | conifer | bush.\n'
        + yaml.safe_dump({'trees': trees}, default_flow_style=None, width=200))
    print(f'  {len(trees)} trees/bushes, tallest {max(t["h"] for t in trees):.1f} m')


if __name__ == '__main__':
    main()
