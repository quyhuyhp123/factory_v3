"""Test people who stand on the robot's path (simulation only).

Each person is a group of static USD colliders under /World/BlockerHumans,
tagged ``navigation:kind = human``. The existing SceneObstacleDetector and
SafetySupervisor therefore treat them exactly like a real person: the robot
stops, the bridge raises HUMAN_BLOCKING / PATH_BLOCKED, and the robot carries on
by itself once the people are removed. Nothing here moves the robot.

Placement and body layout are plain Python so they can be tested without
Isaac Sim; only ``build_person`` / ``BlockerHumans`` touch USD.
"""
import json
import math
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'configs/blocker_humans.json'
ROOT_PRIM = '/World/BlockerHumans'
IDLE_STATES = ('IDLE', 'STOPPED', 'ARRIVED', 'FAULT')


def load_config(path=CONFIG):
    return json.loads(Path(path).read_text(encoding='utf-8'))


# ----------------------------------------------------------------- placement
def _clean(path):
    out = []
    for p in path:
        p = (float(p[0]), float(p[1]))
        if not out or math.dist(p, out[-1]) > 1e-6: out.append(p)
    return out


def _cumulative(path):
    s = [0.]
    for a, b in zip(path, path[1:]): s.append(s[-1]+math.dist(a, b))
    return s


def project(path, point):
    """Arc length of the point on the polyline closest to `point`."""
    s = _cumulative(path)
    best = (float('inf'), 0.)
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx+dy*dy
        t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length2)) if length2 else 0.
        d = math.dist(point, (a[0]+t*dx, a[1]+t*dy))
        if d < best[0]: best = (d, s[i]+t*math.sqrt(length2))
    return best[1]


def point_at(path, arc):
    """(x, y) at arc length `arc` and the travel heading of that segment."""
    s = _cumulative(path)
    for i, (a, b) in enumerate(zip(path, path[1:])):
        if arc <= s[i+1] or i == len(path)-2:
            length = s[i+1]-s[i]
            t = min(1., max(0., (arc-s[i])/length)) if length else 0.
            return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])), math.atan2(b[1]-a[1], b[0]-a[0])
    raise ValueError('Empty path')


def pick_pose(path, robot_xy, rng, others=(), avoid=(), min_ahead=2.5, min_distance=2.0,
              end_margin=.6, spacing=1.5, tries=80):
    """Random spot on the path ahead of the robot, facing the oncoming robot.

    `others` are existing people (keep `spacing` apart); `avoid` is a list of
    ((x, y), radius) zones such as the elevator spawn point.
    """
    path = _clean(path)
    if len(path) < 2: raise ValueError('No path to place a person on')
    here = project(path, robot_xy)
    total = _cumulative(path)[-1]
    start, end = here+min_ahead, total-end_margin
    if end <= start:
        raise ValueError(f'Only {max(0., total-here):.1f} m of path ahead of the robot; '
                         f'need more than {min_ahead+end_margin:.1f} m')
    for _ in range(tries):
        (x, y), heading = point_at(path, rng.uniform(start, end))
        if math.dist((x, y), robot_xy) < min_distance: continue
        if any(math.dist((x, y), o) < spacing for o in others): continue
        if any(math.dist((x, y), c) < r for c, r in avoid): continue
        return x, y, math.atan2(math.sin(heading+math.pi), math.cos(heading+math.pi))
    raise ValueError('No free spot on the path ahead (too close to the robot, the elevator or other people)')


def guidance_path(nav):
    """Polyline the robot is following now, or the trip it will most likely make next."""
    from navigation.local_planner import pose
    from navigation.route_graph import DirectedRouteGraph
    x, y, _ = pose(nav.runtime.last_state)
    here = (x, y)
    plan = getattr(nav, 'route_plan', None)
    if nav.scheduler.state not in IDLE_STATES and plan and len(plan.get('path') or []) > 1:
        return [tuple(p) for p in plan['path']], 'current route'
    manager = nav.route_manager
    nodes = manager.data['nodes']
    if math.dist(here, nodes['ENTRY']) < .5:
        rid = nav.selected_route()
        return [tuple(nodes[n]) for n in manager.route(rid)['ordered_nodes']], 'route '+rid
    from navigation.global_planner import NoValidPath
    try:
        graph = DirectedRouteGraph(manager)
        names = graph.find_shortest_path(graph.find_nearest_node(here), 'ENTRY')
        return [here]+[tuple(nodes[n]) for n in names], 'way back to the elevator'
    except NoValidPath:
        if not hasattr(nav, 'plan_goal'): raise
        # Off the route graph (e.g. at a room / zone node): the free trip back.
        goal, yaw = nav.goal_for_node('ENTRY')
        plan = nav.plan_goal(here, goal, yaw, 'Thang_May')
        return [tuple(p) for p in plan['path']], 'way back to the elevator'


# --------------------------------------------------------------- body layout
def body_parts(style='male'):
    """Primitive body in the person frame: +X forward, +Y the person's left, Z up, metres.

    cube: size (sx, sy, sz); sphere: radius (+ optional scale); capsule: radius,
    height (spine length without caps) and axis; quad: front-facing (+X) plane
    of width (Y) x height (Z), optionally textured.
    """
    female = style == 'female'
    half_w = .20 if female else .22
    arm_y = .25 if female else .27
    torso = dict(name='Torso', shape='cube', center=(0, 0, 1.18), size=(.24, .36 if female else .40, .44), color='shirt', collide=True)
    front = torso['size'][0]/2
    parts = [
        dict(name='ShoeL', shape='cube', center=(.04, .10, .04), size=(.27, .11, .08), color='shoes'),
        dict(name='ShoeR', shape='cube', center=(.04, -.10, .04), size=(.27, .11, .08), color='shoes'),
        dict(name='LegL', shape='capsule', center=(0, .10, .485), radius=.075, height=.66, axis='Z', color='pants', collide=True),
        dict(name='LegR', shape='capsule', center=(0, -.10, .485), radius=.075, height=.66, axis='Z', color='pants', collide=True),
        dict(name='Hips', shape='cube', center=(0, 0, .87), size=(.22, .34 if female else .36, .14), color='pants'),
        dict(name='Belt', shape='cube', center=(0, 0, .955), size=(.23, .35 if female else .37, .05), color='belt'),
        torso,
        dict(name='Shoulders', shape='capsule', center=(0, 0, 1.37), radius=.10, height=2*half_w-.20, axis='Y', color='shirt'),
        dict(name='Collar', shape='cube', center=(.01, 0, 1.445), size=(.15, .19, .05), color='shirt_shade'),
        dict(name='Placket', shape='cube', center=(front+.002, 0, 1.18), size=(.004, .018, .44), color='shirt_shade'),
        dict(name='Pocket', shape='quad', center=(front+.003, .10, 1.25), width=.11, height=.12, color='shirt_shade'),
        dict(name='Badge', shape='quad', center=(front+.005, .10, 1.29), width=.10, height=.036, color='badge', texture=True),
        dict(name='Neck', shape='capsule', center=(0, 0, 1.48), radius=.05, height=.04, axis='Z', color='skin'),
        dict(name='Head', shape='sphere', center=(0, 0, 1.62), radius=.11, color='skin', collide=True),
        dict(name='Hair', shape='sphere', center=(-.03, 0, 1.66), radius=.115, scale=(1, 1.02, .8), color='hair'),
        dict(name='EyeL', shape='sphere', center=(.098, .038, 1.635), radius=.013, color='eyes'),
        dict(name='EyeR', shape='sphere', center=(.098, -.038, 1.635), radius=.013, color='eyes'),
    ]
    # Both arms hang straight down beside the body, short sleeves.
    for side, sign in (('L', 1), ('R', -1)):
        y = sign*arm_y
        parts += [
            dict(name='Sleeve'+side, shape='capsule', center=(0, y-sign*.005, 1.33), radius=.068, height=.08, axis='Z', color='shirt'),
            dict(name='Arm'+side, shape='capsule', center=(0, y, 1.08), radius=.045, height=.40, axis='Z', color='skin'),
            dict(name='Hand'+side, shape='sphere', center=(0, y, .81), radius=.05, color='skin'),
        ]
    if female:
        parts.append(dict(name='HairLong', shape='cube', center=(-.075, 0, 1.49), size=(.07, .24, .32), color='hair'))
    return parts


def extent(part):
    """Local axis-aligned bounds (min, max) of one part, used for USD extents and checks."""
    cx, cy, cz = part['center']
    if part['shape'] == 'cube':
        h = [v/2 for v in part['size']]
    elif part['shape'] == 'sphere':
        s = part.get('scale', (1, 1, 1))
        h = [part['radius']*v for v in s]
    elif part['shape'] == 'capsule':
        r, half = part['radius'], part['height']/2+part['radius']
        h = [half if part['axis'] == a else r for a in 'XYZ']
    else:  # quad
        h = [0., part['width']/2, part['height']/2]
    return (cx-h[0], cy-h[1], cz-h[2]), (cx+h[0], cy+h[1], cz+h[2])


# ----------------------------------------------------------------------- USD
def _material(stage, path, color, texture=None):
    from pxr import Gf, Sdf, UsdShade
    material = UsdShade.Material.Define(stage, path)
    surface = UsdShade.Shader.Define(stage, path+'/Surface')
    surface.CreateIdAttr('UsdPreviewSurface')
    surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.75)
    surface.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.)
    if texture:
        reader = UsdShade.Shader.Define(stage, path+'/ST')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        reader.CreateOutput('result', Sdf.ValueTypeNames.Float2)
        image = UsdShade.Shader.Define(stage, path+'/Texture')
        image.CreateIdAttr('UsdUVTexture')
        image.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(texture)
        image.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        image.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('clamp')
        image.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('clamp')
        image.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
        image.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(image.ConnectableAPI(), 'rgb')
    else:
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
    return material


def build_person(stage, path, x, y, yaw, style, config):
    """Define one uniformed person at (x, y) facing `yaw` (radians) and return its root prim."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt
    UsdGeom.Xform.Define(stage, ROOT_PRIM)
    root = UsdGeom.Xform.Define(stage, path)
    prim = root.GetPrim()
    prim.CreateAttribute('navigation:kind', Sdf.ValueTypeNames.String).Set('human')
    prim.CreateAttribute('navigation:style', Sdf.ValueTypeNames.String).Set(style)
    root.AddTranslateOp().Set(Gf.Vec3d(x, y, config.get('floor_z_m', 0.)))
    root.AddRotateZOp().Set(math.degrees(yaw))
    if style == 'female': root.AddScaleOp().Set(Gf.Vec3f(*[config.get('female_scale', .96)]*3))
    colors = config['uniform']
    texture_file = ROOT/config['badge_texture'] if config.get('badge_texture') else None
    texture = texture_file.as_posix() if texture_file and texture_file.is_file() else None
    looks = {}

    def look(key, textured):
        name = key+('_tex' if textured else '')
        if name not in looks:
            looks[name] = _material(stage, f'{path}/Looks/{name}', colors[key], texture if textured else None)
        return looks[name]

    for part in body_parts(style):
        p = f"{path}/{part['name']}"
        lo, hi = extent(part)
        center = part['center']
        if part['shape'] == 'quad':
            geom = UsdGeom.Mesh.Define(stage, p)
            cx, cy, cz = center
            w, h = part['width']/2, part['height']/2
            # Seen from the front (+X) the viewer's right is +Y, so U runs along +Y and V up +Z.
            geom.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(cx, cy-w, cz-h), Gf.Vec3f(cx, cy+w, cz-h),
                                                 Gf.Vec3f(cx, cy+w, cz+h), Gf.Vec3f(cx, cy-w, cz+h)]))
            geom.CreateFaceVertexCountsAttr([4])
            geom.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
            geom.CreateDoubleSidedAttr(True)
            st = UsdGeom.PrimvarsAPI(geom).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
            st.Set(Vt.Vec2fArray([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)]))
            geom.CreateExtentAttr([Gf.Vec3f(*lo), Gf.Vec3f(*hi)])
        else:
            if part['shape'] == 'cube':
                geom = UsdGeom.Cube.Define(stage, p)
                geom.CreateSizeAttr(1.)
                geom.CreateExtentAttr([Gf.Vec3f(-.5, -.5, -.5), Gf.Vec3f(.5, .5, .5)])
                scale = part['size']
            elif part['shape'] == 'sphere':
                geom = UsdGeom.Sphere.Define(stage, p)
                r = part['radius']
                geom.CreateRadiusAttr(r)
                geom.CreateExtentAttr([Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)])
                scale = part.get('scale')
            else:
                geom = UsdGeom.Capsule.Define(stage, p)
                r, half = part['radius'], part['height']/2
                geom.CreateRadiusAttr(r)
                geom.CreateHeightAttr(part['height'])
                geom.CreateAxisAttr(part['axis'])
                ext = [half+r if part['axis'] == a else r for a in 'XYZ']
                geom.CreateExtentAttr([Gf.Vec3f(*[-v for v in ext]), Gf.Vec3f(*ext)])
                scale = None
            geom.AddTranslateOp().Set(Gf.Vec3d(*center))
            if scale: geom.AddScaleOp().Set(Gf.Vec3f(*scale))
        textured = bool(part.get('texture') and texture)
        geom.CreateDisplayColorAttr([Gf.Vec3f(*colors[part['color']])])
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(look(part['color'], textured))
        if part.get('collide'): UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
    return prim


class BlockerHumans:
    """Add / remove test people on the robot's path. Call only on the simulation thread."""

    def __init__(self, stage, nav, config=None, rng=None):
        self.stage, self.nav = stage, nav
        self.config = config or load_config()
        self.rng = rng or random.Random()
        self.people = []  # (prim path, (x, y))
        self.counter = 0

    @property
    def count(self): return len(self.people)

    def spawn(self):
        """Place one person on the path ahead; returns a description dict."""
        from navigation.local_planner import pose
        c = self.config
        if len(self.people) >= c['max_people']:
            raise ValueError(f"Already {len(self.people)} people on the path (max {c['max_people']}); remove them first")
        path, label = guidance_path(self.nav)
        here = pose(self.nav.runtime.last_state)[:2]
        entry = tuple(self.nav.route_manager.data['nodes']['ENTRY'])
        x, y, yaw = pick_pose(path, here, self.rng, others=[p for _, p in self.people],
                              avoid=[(entry, c['min_entry_distance_m'])], min_ahead=c['min_ahead_m'],
                              min_distance=c['min_robot_distance_m'], end_margin=c['end_margin_m'],
                              spacing=c['min_spacing_m'])
        self.counter += 1
        style = 'male' if self.counter % 2 else 'female'
        prim = f'{ROOT_PRIM}/Human_{self.counter:02d}'
        build_person(self.stage, prim, x, y, yaw, style, c)
        self.people.append((prim, (x, y)))
        return dict(index=self.counter, position=(x, y), style=style, path=label, count=len(self.people),
                    robot_idle=self.nav.scheduler.state in IDLE_STATES)

    def clear(self):
        """Remove every test person; returns how many were removed."""
        removed = len(self.people)
        if self.stage.GetPrimAtPath(ROOT_PRIM): self.stage.RemovePrim(ROOT_PRIM)
        self.people = []
        return removed
