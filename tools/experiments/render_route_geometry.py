"""Render the straight and corner examples using the released route planner."""
from html import escape
from math import cos, radians, sin
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/competition/src/prod/robot_core'))
import navigation_global as nav


def slot(section, x, y, color):
    return {'id': f'{section}_{x}_{y}', 'section': section, 'x': x, 'y': y,
            'known': True, 'known_color': color}


def route(obstacles, select):
    args = nav._corner_generation_args()
    args.navigation_state_mutations_allowed = False
    waypoints = [wp for wp in nav._build_global_waypoints('COUNTER', obstacles, args) if select(wp.id)]
    assert len(waypoints) >= 2
    samples = [point for first, last in zip(waypoints, waypoints[1:])
               for point in nav._sample_waypoint_connector(first, last, 28, 1.1)]
    return waypoints, samples


INK = '#16384b'
PATH = '#185c82'
GRID = '#d9e7eb'
MUTED = '#526c77'
PAPER = '#f8fbfc'
svg = ["""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1160 610" role="img" aria-labelledby="title desc">
<title id="title">From sign positions to a continuous route</title>
<desc id="desc">Left, a straight with three cross-track gates and five lateral lane targets. The rear axle passes right of red and left of green. Right, the counterclockwise right-to-top corner shows the entry, blend and exit headings.</desc>
<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0 0l10 5-10 5z" fill="#185c82"/></marker></defs>
<rect width="1160" height="610" fill="#f8fbfc"/>
"""]


def line(x1, y1, x2, y2, color=GRID, width=1, dash='', arrow=False):
    pattern = f' stroke-dasharray="{dash}"' if dash else ''
    marker = ' marker-end="url(#arrow)"' if arrow else ''
    svg.append(f'<path d="M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}" stroke="{color}" '
               f'stroke-width="{width}" fill="none"{pattern}{marker}/>')


def label(x, y, message, size=17, anchor='start', color=INK, bold=False):
    svg.append(f'<text x="{x:.2f}" y="{y:.2f}" font-family="Arial,sans-serif" font-size="{size}" '
               f'font-weight="{700 if bold else 400}" text-anchor="{anchor}" fill="{color}">{escape(message)}</text>')


def box(x, y, w, h, fill, outline='none', width=1):
    svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
               f'fill="{fill}" stroke="{outline}" stroke-width="{width}"/>')


def circle(x, y, radius, fill, outline, width=2):
    svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{fill}" '
               f'stroke="{outline}" stroke-width="{width}"/>')


def draw_route(project, samples):
    coords = [project(point['x'], point['y']) for point in samples]
    d = 'M' + ' L'.join(f'{x:.2f} {y:.2f}' for x, y in coords)
    svg.append(f'<path d="{d}" fill="none" stroke="{PAPER}" stroke-width="8"/>')
    svg.append(f'<path d="{d}" fill="none" stroke="{PATH}" stroke-width="3.5"/>')


def draw_sign(project, x, y, color):
    px, py = project(x, y)
    box(px-8, py-8, 16, 16, color, INK)
    label(px, py+4.5, 'R' if color == '#a93639' else 'G', 11, 'middle', '#fff', True)


def plan_a(x, y):
    return 92 + (x-.5)*300, 275-y*300


label(32, 38, 'A   Gate decisions on the right straight', 22, bold=True)
ax, ay = plan_a(.5, .69)
bx, by = plan_a(1.5, -.67)
box(ax, ay, bx-ax, by-ay, '#ffffff')
for offset in nav.LANE_VALUES_M.values():
    x, _ = plan_a(1.5-offset, 0)
    line(x, ay, x, by, '#a9c4cd', 1, '5 4')
    label(x, by+(36 if offset in (.4, .6) else 20), f'{offset:.2f}', 15, 'middle', MUTED)
for x in (ax, bx):
    line(x, ay, x, by, INK, 3)
for i, longitudinal in enumerate(nav.GATE_ALONGS_M):
    _, y = plan_a(.5, longitudinal)
    line(ax, y, bx, y, '#547786', 1.6, '8 5')
    label(ax-12, y+5, f'G{i}', 17, 'end', INK, True)
    label(bx+11, y+5, f'{longitudinal:+.2f} m', 15)
    for lane in (.4, .6):
        x, _ = plan_a(1.5-lane, longitudinal)
        box(x-6, y-6, 12, 12, PAPER, '#83a1ad')
label(ax, ay-8, 'Inner wall', 16)
label(bx, ay-8, 'Outer wall', 16, 'end')
label((ax+bx)/2, by+60, 'Lane offset from outer wall (m)', 17, 'middle')
first, a = route([slot('right', 1.1, -.5, 'RED'), slot('right', .9, .5, 'GREEN')],
                 lambda key: key.startswith('right_gate_'))
assert [point.id for point in first] == ['right_gate_0_outer_tight', 'right_gate_2_inner_tight']
draw_route(plan_a, a)
for point in first:
    circle(*plan_a(point.x, point.y), 5.2, PAPER, PATH)
draw_sign(plan_a, 1.1, -.5, '#a93639')
draw_sign(plan_a, .9, .5, '#237647')
line(487, 355, 487, 305, PATH, 2, arrow=True)
label(487, 378, 'Travel', 15, 'middle')
label(92, 559, 'Square = sign slot  ·  Circle = selected waypoint', 16, color=MUTED)


def plan_b(x, y):
    return 634 + (x-.27)*330, 480-(y-.29)*330


label(590, 38, 'B   Right-to-top corner · counterclockwise', 22, bold=True)
box(598, 78, 530, 409, '#ffffff')
outer_a, corner, outer_b = [plan_b(*point) for point in ((.27,1.5),(1.5,1.5),(1.5,.29))]
inner_a, inner, inner_b = [plan_b(*point) for point in ((.27,.5),(.5,.5),(.5,.29))]
for first_point, second_point in ((outer_a,corner),(corner,outer_b),(inner_a,inner),(inner,inner_b)):
    line(*first_point,*second_point,INK,2.8)
for offset in nav.LANE_VALUES_M.values():
    for first_point, second_point in (
        (plan_b(.28,1.5-offset),plan_b(.5,1.5-offset)),
        (plan_b(1.5-offset,.32),plan_b(1.5-offset,.5))
    ):
        line(*first_point,*second_point,'#a9c4cd',1.2,'5 4')
for first_point, second_point in ((plan_b(.5,.51),plan_b(.5,1.49)),(plan_b(.51,.5),plan_b(1.49,.5))):
    line(*first_point,*second_point,'#547786',1.45,'8 5')
waypoints,b=route([slot('right',.9,0,'RED'),slot('top',0,1.1,'GREEN')],
                  lambda key: key == 'right_gate_2_outer_pass' or
                  key.startswith('right_to_top_') or key=='top_gate_2_inner_pass')
assert len(waypoints)==5 and 'outer_pass_to_inner_pass' in waypoints[2].id
draw_route(plan_b,b)
for wp in waypoints:
    x,y=plan_b(wp.x,wp.y)
    h=radians(wp.heading_deg)
    circle(x,y,5.2,PAPER,PATH)
    line(x,y,x+cos(h)*36,y-sin(h)*36,PATH,1.7,arrow=True)
for wp, text, x, y in zip(waypoints,('Last gate','Entry','Blend','Exit','First gate'),
                           (1052,1046,914,735,607),(443,337,257,243,365)):
    tx,ty=plan_b(wp.x,wp.y)
    label(x,y,text,16)
    line(x+3,y-12,tx,ty,'#7e98a5',1)
label(642, 105, 'Top straight · 0.60 m lane',17, color=MUTED)
label(1079, 274, 'Right straight',16,'middle',MUTED)
label(1079, 295, '0.40 m lane',16,'middle',MUTED)
label(598,559,'Arrows = heading constraints at the waypoints',16,color=MUTED)
line(32,579,1128,579,'#9db4bd',1)
label(32,600,'Rear axle path · competition navigation geometry',14,color=MUTED)
svg.append('</svg>\n')
(ROOT / 'docs/figures/route-gates-and-corner.svg').write_text('\n'.join(svg), encoding='utf-8')
