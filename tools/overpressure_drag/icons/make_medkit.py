# Makes OVERPRESSURE Drag's medkit pictures, in the style of the game's own (dark fill, cream outline, a blue cross on the
# ring icons): a trauma pouch with a flap, so it reads apart from OVERPRESSURE Medical's square bag. Written into the
# OVERPRESSURE Drag mod:
#   models/equipment/opfx_drag_medkit_ui.tga                      300 x 168, the customization screen's picture
#   textures/gui_ingame/waypoints/opfx_drag_medkit_<state>.tga    normal, hover, disabled, empty: 120 x 120 (the ring
#                                                                 menu); path, potential: 64 x 64 (on the path)
# Run: py -3 make_medkit.py
import os
from PIL import Image, ImageDraw
here = os.path.dirname(os.path.abspath(__file__))
mod = os.path.join(here, '..', '..', '..', 'Overpressure_Drag')
eqp = os.path.join(mod, 'models', 'equipment'); wpd = os.path.join(mod, 'textures', 'gui_ingame', 'waypoints')
os.makedirs(eqp, exist_ok=True); os.makedirs(wpd, exist_ok=True)
cream, fill, dark, blue = (236, 228, 208, 255), (68, 62, 54, 255), (44, 40, 35, 255), (52, 152, 214, 255)

def pouch(d, x0, y0, w, h, k, body, line, cross, lw, cs=1.0):
    """the pouch: a soft box, its flap over the top third, a cross on the flap"""
    r = 0.14 * min(w, h)
    d.rounded_rectangle([x0, y0 + 0.12 * h, x0 + w, y0 + h], r, fill=body, outline=line, width=lw)
    fy = y0 + 0.52 * h
    d.rounded_rectangle([x0 - 0.03 * w, y0, x0 + 1.03 * w, fy], r * 0.8, fill=body, outline=line, width=lw)   # the flap
    tab = 0.16 * w
    d.rounded_rectangle([x0 + w / 2 - tab / 2, fy - 0.08 * h, x0 + w / 2 + tab / 2, fy + 0.14 * h], 0.03 * w, fill=line)   # its buckle tab
    cx, cy, a, b = x0 + w / 2, y0 + 0.27 * h, 0.13 * cs * min(w, h), 0.045 * cs * min(w, h)
    d.rectangle([cx - a, cy - b, cx + a, cy + b], fill=cross); d.rectangle([cx - b, cy - a, cx + b, cy + a], fill=cross)

# the customization picture: drawn big and scaled down (smooth edges)
K = 4; im = Image.new('RGBA', (300 * K, 168 * K), (0, 0, 0, 0)); d = ImageDraw.Draw(im)
pouch(d, 62 * K, 14 * K, 176 * K, 144 * K, K, fill, cream, cream, 5 * K)
for x in range(80, 222, 12): d.line([(x * K, 140 * K), ((x + 6) * K, 140 * K)], fill=cream, width=2 * K)   # stitching
d.rounded_rectangle([30 * K, 96 * K, 62 * K, 112 * K], 4 * K, fill=dark, outline=cream, width=3 * K)       # belt loops
d.rounded_rectangle([238 * K, 96 * K, 270 * K, 112 * K], 4 * K, fill=dark, outline=cream, width=3 * K)
im.resize((300, 168), Image.LANCZOS).save(os.path.join(eqp, 'opfx_drag_medkit_ui.tga'))

# the ring icons (0.26.2, "Icon does not match the others"): the game's own equipment frame, taken from its flashbang
# icons (the diamond-pointed cream ring and dark disc; the small path disc; the blue "potential" disc), with the disc
# cleared and the pouch drawn in: cream with the game's ring-icon blue for the cross, grey when disabled, light blue lines on
# the potential one. The game has no per-item hover (equipment_actions_hover is laid over), so hover is the normal one.
game = r'F:\SteamLibrary\steamapps\common\DoorKickers2\data\textures\gui_ingame\waypoints'
gblue = (57, 156, 197, 255)   # the blue of the game's own ring icons (door open, kick); the user: "Should make the cross blue"
def framed(state, r_disc, disc, body, line, cross, scale):
    im = Image.open(os.path.join(game, 'flashbang_%s.dds' % state)).convert('RGBA'); n = im.size[0]; c = n / 2
    S = 8; big = Image.new('RGBA', (n * S, n * S), (0, 0, 0, 0)); g = ImageDraw.Draw(big)
    g.ellipse([(c - r_disc) * S, (c - r_disc) * S, (c + r_disc) * S, (c + r_disc) * S], fill=disc)
    w = scale * n * S; h = 0.84 * w
    pouch(g, (n * S - w) / 2, (n * S - h) / 2 + 0.01 * n * S, w, h, S, body, line, cross, max(1, int(0.022 * n * S)), 1.45)
    im.alpha_composite(big.resize((n, n), Image.LANCZOS)); return im
cream2, disc_n = (240, 227, 204, 255), (33, 30, 29, 255)
normal = framed('normal', 38.5, disc_n, cream2, disc_n, gblue, 0.48)
normal.save(os.path.join(wpd, 'opfx_drag_medkit_normal.tga')); normal.save(os.path.join(wpd, 'opfx_drag_medkit_hover.tga'))
dis = framed('disabled', 38.5, (20, 20, 20, 255), (152, 152, 152, 255), (20, 20, 20, 255), (96, 96, 96, 255), 0.48)
dis.save(os.path.join(wpd, 'opfx_drag_medkit_disabled.tga')); dis.save(os.path.join(wpd, 'opfx_drag_medkit_empty.tga'))
framed('path', 20.5, disc_n, cream2, disc_n, gblue, 0.46).save(os.path.join(wpd, 'opfx_drag_medkit_path.tga'))
framed('potential', 20.5, (20, 67, 86, 255), (20, 67, 86, 255), (159, 211, 255, 255), (159, 211, 255, 255), 0.46).save(os.path.join(wpd, 'opfx_drag_medkit_potential.tga'))
print('written opfx_drag_medkit_ui.tga and 6 waypoint icons')
