"""Export an adjustable exploded view of the nodding lidar (millimetres)."""
import argparse
from math import degrees, radians
from pathlib import Path
import cadquery as cq
import nodding_lidar_cad as model


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--factor',type=float,default=1.3,help='0 equals assembled; larger separates parts')
    ap.add_argument('--crank-deg',type=float,default=degrees(model.q_zero))
    ap.add_argument('--out',type=Path,default=Path('exploded_view.stl'))
    args = ap.parse_args()
    model.cq = cq
    scene = model.placements(model.parts(),radians(args.crank_deg),args.factor)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    model.export_stl(cq.Compound.makeCompound(list(scene.values())),args.out)


if __name__ == '__main__':
    main()
