from cad.eng_drawing import Sheet, eng_drawing
from model import mounting_plate, L, W, T, R, D, E

@eng_drawing(out="drawing.pdf")
def mounting_plate_drawing():
    part = mounting_plate().shape
    sheet = Sheet("A3", scale=1.0, title='STANDARD EQUIPMENT MOUNTING PLATE', part_number='G0-PLATE-01-STANDARD', material="STEEL 1018", revision="A", general_tolerance="ISO 2768-m")
    top, front, right, iso = sheet.three_views(part, iso=True)
    top.overall()
    front.overall()
    top.hole((L / 2 - E, W / 2 - E, T / 2), D, thru=True, count=4)
    front.dim((-L / 2, -W / 2, 0), (-L / 2, -W / 2, T), text="THK <>")
    return sheet

if __name__ == "__main__":
    mounting_plate_drawing()
