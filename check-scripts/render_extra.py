import sys, colorsys
from render_plane import *
src, dst, which = sys.argv[1], sys.argv[2], sys.argv[3]
if which == 'exploded':
    parts = load_parts(src, explode=1.0)
    names = [p[0] for p in parts]
    out = []
    for i, (n, T, c) in enumerate(parts):
        if 'Aileron' in n or 'Elevator' in n or 'Rudder' in n or 'Seed_door' in n: col = (235, 140, 50)
        else:
            h = (i * 0.618) % 1; r, g, b = colorsys.hls_to_rgb(h, 0.72, 0.45); col = (r * 255, g * 255, b * 255)
        out.append((n, T, col))
    render(out, f'{dst}/2_exploded.png', 30, -125, title='Printed in 44 pieces',
           sub='Wing in 7 sections on two 8 mm carbon tubes, 5-piece body, 3-piece stab; orange = moving surfaces')
elif which == 'bottom':
    render(load_parts(src), f'{dst}/3_underside.png', -35, -120, title='Underside: mission pod and seed bay',
           sub='Blue pod under the wing center (IR thermometer + camera), orange seed-drop doors, servo covers')
elif which == 'top':
    render(load_parts(src), f'{dst}/4_top_view.png', 89.9, -90, title='Top view',
           sub='1.36 m span; ailerons, elevators and rudder hinge on steel-wire pins')
