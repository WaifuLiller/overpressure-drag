# Makes overpressure_drag's Drag waypoint icons from drag_normal.png (made for us by a kind community member; 2026-12-09: their second version, drag2):
#   overpressure_drag_normal.tga    120 x 120, the size of the game's own waypoint menu icons
#   overpressure_drag_disabled.tga  the same in grey and darker, the way the game's own disabled icons look
# Written into the OVERPRESSURE Drag mod (Overpressure_Drag/textures/gui_ingame/waypoints). Run: py -3 make_icons.py
import os
from PIL import Image
here = os.path.dirname(os.path.abspath(__file__))
out = os.path.join(here, '..', '..', '..', 'Overpressure_Drag', 'textures', 'gui_ingame', 'waypoints')
src = Image.open(os.path.join(here, 'drag_normal.png')).convert('RGBA')
normal = src.resize((120, 120), Image.LANCZOS)
normal.save(os.path.join(out, 'overpressure_drag_normal.tga'))
r, g, b, a = normal.split()
grey = Image.merge('RGB', (r, g, b)).convert('L').point(lambda v: int(v * 0.6))
disabled = Image.merge('RGBA', (grey, grey, grey, a))
disabled.save(os.path.join(out, 'overpressure_drag_disabled.tga'))
print('written overpressure_drag_normal.tga and overpressure_drag_disabled.tga')
