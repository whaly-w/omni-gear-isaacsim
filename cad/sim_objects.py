"""Printable copies of the Isaac Sim task objects (sizes from gptgear_isaacsim/layout.py).

- sim_box:  the 4 cm cube used as the red, blue and green boxes (BOX_SIZE = 0.04).
- sim_tray: the open-top tray of gptgear_boxinbox (TRAY_OUTER 0.12, TRAY_HEIGHT 0.036,
            TRAY_WALL 0.006, TRAY_FLOOR 0.006).

Modelled as they print: standing on their largest flat face, +Z up, millimetres.
Check: cad model dfm "$ID" --process printing --technology fdm
"""
import build123d as bd
from bd_materials import plastics
from bd_materials.processes import fdm
from cad import model

BOX_SIZE = 40.0      # mm, layout.BOX_SIZE
TRAY_OUTER = 120.0   # mm, layout.TRAY_OUTER (outer width and depth)
TRAY_HEIGHT = 36.0   # mm, layout.TRAY_HEIGHT (floor + walls)
TRAY_WALL = 6.0      # mm, layout.TRAY_WALL
TRAY_FLOOR = 6.0     # mm, layout.TRAY_FLOOR


def printed(part, label, color):
    part.label = label
    part.color = color
    part.material = plastics.pla(process=fdm(layer_height_mm=0.2))
    return part


@model
def sim_box():
    box = bd.Box(BOX_SIZE, BOX_SIZE, BOX_SIZE, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    bb = box.bounding_box()
    assert abs(bb.size.X - 40) < 1e-6 and abs(bb.size.Y - 40) < 1e-6 and abs(bb.size.Z - 40) < 1e-6
    return printed(box, "box_40mm", "#d91414")


@model
def sim_tray():
    outer = bd.Box(TRAY_OUTER, TRAY_OUTER, TRAY_HEIGHT, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    inner = TRAY_OUTER - 2 * TRAY_WALL
    pocket = bd.Pos(0, 0, TRAY_FLOOR) * bd.Box(inner, inner, TRAY_HEIGHT,
                                               align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    tray = outer - pocket
    bb = tray.bounding_box()
    assert abs(bb.size.X - 120) < 1e-6 and abs(bb.size.Y - 120) < 1e-6 and abs(bb.size.Z - 36) < 1e-6
    # Solid volume = outer block minus the 108 x 108 x 30 mm pocket.
    expected = 120 * 120 * 36 - 108 * 108 * 30
    assert abs(tray.volume - expected) < 1e-3, tray.volume
    return printed(tray, "tray_120mm", "#5a6370")


if __name__ == "__main__":
    sim_box()
    sim_tray()
