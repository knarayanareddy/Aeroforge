import build123d as bd
from cad import model

L, W, T, R, D, E = 300.0, 200.0, 12.0, 10.0, 12.0, 24.0

@model
def mounting_plate():
    with bd.BuildPart() as part:
        with bd.BuildSketch() as outline:
            bd.RectangleRounded(L, W, R)
        bd.extrude(amount=T)
        hx, hy = L / 2 - E, W / 2 - E
        with bd.BuildSketch(bd.Plane.XY.offset(T)) as holes:
            with bd.Locations((hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy)):
                bd.Circle(D / 2)
        bd.extrude(amount=-T, mode=bd.Mode.SUBTRACT)
    return part.part

if __name__ == "__main__":
    mounting_plate()
