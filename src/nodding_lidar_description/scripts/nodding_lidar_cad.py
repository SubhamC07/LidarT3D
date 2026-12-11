"""Nodding lidar: parametric millimetre CAD and ROS-package builder.
Use Python with CadQuery installed; see NOTES.md.
Part coordinates are SI-axes in mm, not necessarily print orientations.
"""
from math import acos, cos, degrees, pi, radians, sin, sqrt, tan
from pathlib import Path
import argparse
from nodding_lidar_kinematics import linkage_pose, neutral_crank_angle

# Design inputs (mm unless noted).
m, z, pressure_angle_deg = 1.5, 40, 20.0
r_crank, L_rod, theta_target_deg = 15.7, 70.0, 30.0
backlash, print_clearance = 0.15, 0.20
bearing = (8.0, 22.0, 7.0)  # 608: bore, OD, width
bearing_diametral_allowance = 0.12
motor_w, motor_l, motor_shaft_d, motor_shaft_l = 42.3, 40.0, 5.0, 18.0
motor_bolt_spacing, motor_register_d = 31.0, 22.0
lidar_l, lidar_w, lidar_h = 96.74, 70.28, 55.0  # A1M8 kit envelope
lidar_head_r, lidar_y, scan_h = 35.0, 62.0, 30.0  # scan_h is a measured-fit placeholder
lidar_tail_row, lidar_head_row = (-42.0, 40.0), (28.0, 56.0)  # x, y pitch
lidar_clearance_d = 2.9
pinion_z, rack_lug_drop, rack_lug_x = 120.0, 17.0, -65.0
face_w, crank_w, rod_w, rod_y, crank_y = 10.0, 8.0, 6.0, 11.1, 20.0
motor_face_y, bearing_y = 34.0, (-39.0, -20.0)
shaft_flat, motor_flat = 0.75, 0.50
flange_bolt_offset, pivot_clearance_d = 12.0, 4.2
floor_z, slide_half, slide_half_width = 8.0, 27.0, 8.0

# Derived geometry. Positive +Y pinion angle drives the bottom rack toward -X.
R_pitch = m*z/2
rack_stroke = 2*r_crank
theta_max = r_crank/R_pitch
assert abs(degrees(theta_max) - theta_target_deg) <= 0.03, 'Crank radius and target tilt disagree'
assert L_rod >= 4*r_crank > 0
pa, pitch = radians(pressure_angle_deg), pi*m
Rbase, Rroot, Rtip = R_pitch*cos(pa), R_pitch-1.25*m, R_pitch+m
BID, BOD, BW = bearing
assert z >= 20 and 0 <= backlash < pitch/4
assert Rroot > sqrt(2)*flange_bolt_offset + 3
rack_z = pinion_z - R_pitch
rack_bottom_z = rack_z-12
motor_x, motor_z = rack_lug_x-L_rod, rack_z-rack_lug_drop
crank_xyz, rack_xyz, pinion_xyz = (motor_x,crank_y,motor_z), (0,0,rack_z), (0,0,pinion_z)
q_zero = neutral_crank_angle(r_crank,L_rod)
rod_zero = linkage_pose(q_zero,r_crank,L_rod,R_pitch)[4]
shaft_y0 = bearing_y[0]-BW/2-8
shaft_y1 = face_w/2+7
post_w = 2*(BOD/2+8)
base_x0, base_x1, base_y0, base_y1 = motor_x-32, 72, bearing_y[0]-15, max(106.0, lidar_y+lidar_w/2+6)
motor_plate_w = motor_w+10
lug_half = 7.5
stem_half = face_w/2
guide_inner = slide_half_width + print_clearance
guide_lip_inner = stem_half + print_clearance + 0.15
root_z = -1.25*m
motor_axis = (motor_x, motor_face_y, motor_z)
pinion_half = face_w/2
Y = (0,1,0)
Z = (0,0,1)
X = (1,0,0)
cq = None  # Allows the ROS generator to import the dimensions without CadQuery.


def box(x0,x1,y0,y1,z0,z1):
    return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,(x0,y0,z0))


def cyl(d,length,p,axis=Y):
    return cq.Solid.makeCylinder(d/2,length,p,axis)


def union(*shapes):
    return shapes[0].fuse(*shapes[1:]).clean()


def xz_profile(points, width):
    # Explicit plane: world X to sketch x, world Z to sketch y, normal -Y.
    plane = cq.Plane(origin=(0,width/2,0), xDir=X, normal=(0,-1,0))
    return cq.Workplane(plane).polyline(points).close().extrude(width).val()


def d_shape(d, y0, y1, flat):
    r = d/2
    return cyl(d,y1-y0,(0,y0,0)).cut(box(-r-1,-r+flat,y0-1,y1+1,-r-1,r+1))


def involute(r):
    a = acos(min(1.0,Rbase/r))
    return tan(a)-a


def gear_outline():
    # Sampled involute flanks; straight radial transition below base circle.
    t = 2*pi/z
    half = (pitch-backlash)/(4*R_pitch)
    def aa(r):
        return half+involute(R_pitch)-involute(r)
    r0 = max(Rroot,Rbase)
    radii = [r0+(Rtip-r0)*i/12 for i in range(13)]
    root_a, tip_a = aa(r0), aa(Rtip)
    assert 0 < tip_a < root_a < t/2
    outline = []
    for i in range(z):
        a = -pi/2+i*t  # tip centered over a rack tooth gap at neutral
        def add(r,b):
            outline.append((r*cos(a+b),r*sin(a+b)))
        if Rroot < r0:
            add(Rroot,-root_a)
        for r in radii:
            add(r,-aa(r))
        for j in range(1,7):
            add(Rtip,-tip_a+2*tip_a*j/6)
        for r in reversed(radii[:-1]):
            add(r,aa(r))
        if Rroot < r0:
            add(Rroot,root_a)
        for j in range(1,7):
            add(Rroot,root_a+(t-2*root_a)*j/7)
    return outline


def parts():
    # Main frame: foundation, captured rack guide and NEMA front face.
    base = union(box(base_x0,base_x1,base_y0,base_y1,0,floor_z),
                 box(-slide_half,slide_half,-12,12,floor_z-1,rack_bottom_z-print_clearance),
                 box(motor_x-motor_plate_w/2,motor_x+motor_plate_w/2,27,motor_face_y,
                     floor_z-1,motor_z+motor_plate_w/2),
                 box(motor_x-22,motor_x+22,33,50,0,20))
    for s in (-1,1):
        def side(a,b,zlo,zhi):
            lo,hi = sorted((s*a,s*b))
            return box(-slide_half,slide_half,lo,hi,zlo,zhi)
        base = union(base,side(guide_inner,12,rack_bottom_z-1,rack_z-4),
                     side(guide_lip_inner,guide_inner+0.5,rack_z-7+print_clearance,rack_z-4))
    base = base.cut(cyl(motor_register_d+0.5,10,(motor_x,26,motor_z)))
    for dx in (-motor_bolt_spacing/2,motor_bolt_spacing/2):
        for dz in (-motor_bolt_spacing/2,motor_bolt_spacing/2):
            base = base.cut(cyl(3.4,10,(motor_x+dx,26,motor_z+dz)))
    for by in bearing_y:
        for x in (-14,14):
            base = base.cut(cyl(3.4,floor_z+2,(x,by,-1),Z))
    for x in (base_x0+7,base_x1-7):
        for y in (base_y0+7,base_y1-7):
            base = base.cut(cyl(3.5,floor_z+2,(x,y,-1),Z))

    # Stationary motor housing and register; shaft is a separately rotating body.
    motor = union(box(-motor_w/2,motor_w/2,0,motor_l,-motor_w/2,motor_w/2),
                  cyl(motor_register_d,2,(0,-1.5,0)))
    motor = motor.cut(cyl(motor_shaft_d+print_clearance,3,(0,-2,0)))
    motor_shaft = d_shape(motor_shaft_d,-motor_shaft_l,0,motor_flat)
    for dx in (-motor_bolt_spacing/2,motor_bolt_spacing/2):
        for dz in (-motor_bolt_spacing/2,motor_bolt_spacing/2):
            motor = motor.cut(cyl(2.5,6,(dx,-0.5,dz)))
    crank_r = r_crank+5.5
    crank = cyl(2*crank_r,crank_w,(0,-crank_w/2,0)).cut(
        d_shape(motor_shaft_d+0.12,-crank_w/2-1,crank_w/2+1,motor_flat),
        cyl(pivot_clearance_d,crank_w+2,(r_crank,-crank_w/2-1,0)),
        cyl(2.5,crank_r+1,(-crank_r-1,0,0),X))  # M3 tap pilot for grub screw
    rod = union(box(0,L_rod,-rod_w/2,rod_w/2,-4,4),
                *[cyl(13,rod_w,(x,-rod_w/2,0)) for x in (0,L_rod)]).cut(
        *[cyl(pivot_clearance_d,rod_w+2,(x,-rod_w/2-1,0)) for x in (0,L_rod)])

    # One outline for the teeth and upper stem. Use rack tooth thinning of b/2,
    # split equally between both flanks (pinion also thinned b/2 at the pitch line).
    hx = (pitch-backlash)/4
    tooth_top, tooth_root = hx-m*tan(pa), hx-root_z*tan(pa)
    assert 0 < tooth_top < tooth_root < pitch/2
    n = max(8, int((r_crank+28)/pitch)+1)
    edge = n*pitch
    assert -edge > rack_lug_x+8, 'Increase rack_lug_x setback for these gear parameters'
    track = [(-edge,root_z)]
    for i in range(-n,n):
        x = (i+0.5)*pitch
        track.extend(((x-tooth_root,root_z),(x-tooth_top,m),
                      (x+tooth_top,m),(x+tooth_root,root_z)))
    track += [(edge,root_z),(edge,-7.5),(-edge,-7.5)]
    rack = union(xz_profile(track,face_w),
                 box(rack_lug_x-6,edge+3,-slide_half_width,slide_half_width,-12,-7),
                 box(rack_lug_x-6,rack_lug_x+6,-lug_half,lug_half,-rack_lug_drop-6,-10))
    rack = rack.cut(cyl(pivot_clearance_d,2*lug_half+2,(rack_lug_x,-lug_half-1,-rack_lug_drop)))

    gear = xz_profile(gear_outline(),face_w).cut(d_shape(BID+0.12,-pinion_half-1,pinion_half+1,shaft_flat))
    for x in (-flange_bolt_offset,flange_bolt_offset):
        for zz in (-flange_bolt_offset,flange_bolt_offset):
            gear = gear.cut(cyl(3.4,face_w+2,(x,-pinion_half-1,zz)))
    shaft = cyl(BID,shaft_y1-shaft_y0,(0,shaft_y0,0)).cut(
        box(-BID/2-1,-BID/2+shaft_flat,-pinion_half-0.5,shaft_y1+1,-BID,BID))
    block = union(box(-post_w/2,post_w/2,-BW/2,BW/2,floor_z-pinion_z,BOD/2+6),
                  box(-post_w/2,post_w/2,-6.8,6.8,floor_z-pinion_z,floor_z-pinion_z+14))
    block = block.cut(cyl(BOD+bearing_diametral_allowance,BW+2,(0,-BW/2-1,0)))
    for x in (-14,14):
        block = block.cut(cyl(2.8,13,(x,0,floor_z-pinion_z-1),Z),
                          cyl(2.5,BW+2,(x,-BW/2-1,0)))  # M3 retainers both faces
    bearing_ref = cyl(BOD,BW,(0,-BW/2,0)).cut(cyl(BID,BW+2,(0,-BW/2-1,0)))

    # Cantilever carrier. Four local mounting pads sit 8 mm above an open tray.
    # The flange and hardware are outboard of the lidar housing; no shaft crosses it.
    flange_top = pinion_half+5
    cradle_near, cradle_far = lidar_y-lidar_w/2-6, lidar_y+lidar_w/2+6
    cradle_x0, cradle_x1 = -(lidar_l-lidar_head_r)-6, lidar_head_r+6
    under = -scan_h-8
    tray = box(cradle_x0,cradle_x1,cradle_near,cradle_far,under-5,under).cut(
        box(lidar_tail_row[0]+7,lidar_head_row[0]-7,lidar_y-17,lidar_y+17,under-6,under+1))
    bracket = union(cyl(43,5,(0,pinion_half,0)),
                    box(-9,9,flange_top-1,cradle_near+4,-21,-16),
                    box(-9,9,cradle_near,cradle_near+4,under-1,-17),tray)
    bracket = bracket.cut(cyl(19,6,(0,pinion_half-0.5,0)))  # shaft/collar access
    for x in (-flange_bolt_offset,flange_bolt_offset):
        for zz in (-flange_bolt_offset,flange_bolt_offset):
            bracket = bracket.cut(cyl(3.4,7,(x,pinion_half-0.5,zz)))
    for x,w in (lidar_tail_row,lidar_head_row):
        for y in (lidar_y-w/2,lidar_y+w/2):
            bracket = union(bracket,cyl(10,8.5,(x,y,under-0.5),Z))
            bracket = bracket.cut(cyl(lidar_clearance_d,15,(x,y,under-6),Z))
    # Reference envelope only. Its local origin is the nominal scan centre.
    head_bottom = 22-scan_h
    lidar = union(box(-(lidar_l-lidar_head_r),lidar_head_r,-lidar_w/2,lidar_w/2,-scan_h,head_bottom),
                  cyl(2*lidar_head_r,lidar_h-21.5,(0,0,head_bottom-0.5),Z))
    return dict(base_plate=base,stepper_motor=motor,motor_shaft=motor_shaft,
                crank_disc=crank,connecting_rod=rod,
                rack=rack,pinion_gear=gear,axle=shaft,bearing_block=block,
                bearing_608_reference=bearing_ref,lidar_bracket=bracket,rplidar_a1=lidar)


def pose(crank_angle):
    """Absolute +Y crank radians; return crank pin XZ, slide displacement, pinion, rod."""
    return linkage_pose(crank_angle,r_crank,L_rod,R_pitch)


def placements(p, q=q_zero, explode=0.0):
    px,pz,slide,tilt,rod_angle = pose(q)
    def rot(s,a):
        return s.rotate((0,0,0),Y,degrees(a))
    entries = [
        ('base_plate',p['base_plate'],(0,0,0),(0,0,0)),
        ('stepper_motor',p['stepper_motor'],motor_axis,(0,50,0)),
        ('motor_shaft',rot(p['motor_shaft'],q),motor_axis,(0,50,0)),
        ('crank_disc',rot(p['crank_disc'],q),crank_xyz,(-32,12,0)),
        ('connecting_rod',rot(p['connecting_rod'],rod_angle),(motor_x+px,rod_y,motor_z+pz),(-38,-22,20)),
        ('rack',p['rack'],(slide,0,rack_z),(48,0,5)),
        ('pinion_gear',rot(p['pinion_gear'],tilt),pinion_xyz,(0,0,40)),
        ('axle',rot(p['axle'],tilt),pinion_xyz,(0,-72,30)),
        ('lidar_bracket',rot(p['lidar_bracket'],tilt),pinion_xyz,(0,30,45)),
        ('rplidar_a1',rot(p['rplidar_a1'].translate((0,lidar_y,0)),tilt),pinion_xyz,(0,43,82)),
    ]
    for i,y in enumerate(bearing_y,1):
        entries += [(f'bearing_block_{i}',p['bearing_block'],(0,y,pinion_z),(0,-(3-i)*32,0)),
                    (f'bearing_ref_{i}',p['bearing_608_reference'],(0,y,pinion_z),(0,-(3-i)*32,30))]
    return {name:s.translate(tuple(a+explode*b for a,b in zip(v,d))) for name,s,v,d in entries}


def export_stl(shape, path):
    if not shape.exportStl(str(path),tolerance=0.01,angularTolerance=0.08,relative=False):
        raise RuntimeError(f'STL export failed: {path}')


def sweep(p, n):
    # Sampled volume intersections. Skips intentional fits and all unmodelled hardware.
    pairs = [('rack','pinion_gear'),('rack','base_plate'),('crank_disc','base_plate'),
             ('connecting_rod','base_plate'),('connecting_rod','rack'),
             ('lidar_bracket','rack'),('lidar_bracket','base_plate'),('rplidar_a1','base_plate')]
    for a,b in pairs:
        worst = (0.0,0.0)
        for i in range(n):
            q = i*2*pi/n
            s = placements(p,q)
            hit = s[a].intersect(s[b]).Volume()
            worst = max(worst,(hit,degrees(q)))
        print(f'{a} / {b}: max sampled overlap {worst[0]:.5g} mm^3 at crank {worst[1]:.1f} deg')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=Path('nodding_lidar_description'))
    parser.add_argument('--crank-deg',type=float,default=degrees(q_zero),help='absolute rotation about +Y')
    parser.add_argument('--explode',type=float,default=1.0,help='offset scale in the additional exploded STL')
    parser.add_argument('--check',type=int,default=0,metavar='N',help='optional N-pose collision sampling')
    parser.add_argument('--frames',type=int,default=0,metavar='N',
                        help='export N synchronized assembled STL poses around one full crank rotation')
    opts = parser.parse_args()
    global cq
    import cadquery as cq
    from nodding_lidar_ros import write_ros_package
    for q, expected in ((0.0,r_crank),(pi,-r_crank),(q_zero,0.0)):
        px,pz,slide,tilt,_ = pose(q)
        assert abs(slide-expected) < 1e-9 and abs(abs(tilt)-abs(expected/R_pitch)) < 1e-9
        assert abs((L_rod+slide-px)**2+pz**2-L_rod**2) < 1e-8
    print(f'R_pitch = {R_pitch:.4f} mm; rack stroke = {rack_stroke:.4f} mm')
    print(f'theta_max = {theta_max:.8f} rad = {degrees(theta_max):.5f} deg')
    p = parts()
    meshes = opts.out/'meshes'
    meshes.mkdir(parents=True,exist_ok=True)
    for name,s in p.items():
        if not s.isValid() or len(s.Solids()) != 1:
            raise RuntimeError(f'{name}: expected one valid solid')
        export_stl(s,meshes/f'{name}.stl')
    q = radians(opts.crank_deg)
    for label,explode in [('assembled',0),('exploded',opts.explode)]:
        scene = cq.Compound.makeCompound(list(placements(p,q,explode).values()))
        export_stl(scene,opts.out/f'{label}.stl')
    if opts.frames:
        if opts.frames < 2:
            parser.error('--frames requires at least 2 poses')
        frame_dir = opts.out/'motion_frames'
        frame_dir.mkdir(parents=True,exist_ok=True)
        for i in range(opts.frames):
            frame_q = q+2*pi*i/opts.frames
            scene = cq.Compound.makeCompound(list(placements(p,frame_q,0).values()))
            export_stl(scene,frame_dir/f'frame_{i:03d}.stl')
    write_ros_package(opts.out)
    if opts.check:
        if opts.check < 4:
            parser.error('--check requires at least 4 samples')
        sweep(p,opts.check)


if __name__ == '__main__':
    main()
