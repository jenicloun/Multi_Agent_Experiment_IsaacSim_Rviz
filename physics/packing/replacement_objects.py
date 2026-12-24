"""Photo-scaled packing props. Every component is a closed convex eight-vertex mesh."""
from pathlib import Path
import numpy as np


NAMES = ("little_box", "driver", "camera")


def _block(center, dimensions, color):
    from assets import block
    return block(center, dimensions, color)


def _chamfered(axis, start, end, radii_start, radii_end, center, color, corner=.4142):
    """Loft octagonal sections along X or Z. Three quadrilateral bands share flat faces."""
    pieces = []
    for bottom, top, width_bottom, width_top in (
            (-1., -corner, corner, 1.), (-corner, corner, 1., 1.), (corner, 1., 1., corner)):
        quad = np.array([[-width_bottom, bottom], [width_bottom, bottom],
                         [width_top, top], [-width_top, top]])
        vertices = []
        for axial, radii in ((start, radii_start), (end, radii_end)):
            for u, v in quad * radii:
                if axis == "X":
                    vertices.append([axial, center[0]+u, center[1]+v])
                else:
                    vertices.append([center[0]+u, center[1]+v, axial])
        pieces.append((np.array(vertices), color))
    return pieces


def object_shapes(name, size):
    """Return metric vertices with config-defined outside dimensions and bottom at zero."""
    length, width, height = map(float, size)
    if min(length, width, height) <= 0:
        raise ValueError(f"Invalid external dimensions for {name}: {size}")
    if name == "little_box":
        # The folded tuck top and two side seams are visible in photographs 7119/7121.
        body_height = height * .975
        flap = width * .055
        lid_height = height - body_height
        lid_z = body_height + lid_height/2
        body = _block((0., 0., body_height/2), (length*.994, width*.994, body_height),
                      (.49, .33, .18))
        lid = _block((0., 0., lid_z), (length, width-2*flap, lid_height), (.56, .40, .24))
        edges = [_block((0., s*(width-flap)/2, lid_z), (length, flap, lid_height),
                        (.47, .31, .17)) for s in (-1, 1)]
        return [body, lid, *edges]
    if name == "driver":
        # Photograph 7045 shows the rounded butt, flared grip, thin shaft and socket.
        # The hand grip occupies the negative X half. Sections meet without radial gaps.
        parts = []
        handle = (.035, .038, .04)
        chrome = (.57, .60, .60)
        for lo, hi, rlo, rhi, color in (
                (-.50, -.47, .68, .93, handle), (-.47, -.44, .93, 1., handle),
                (-.44, -.095, 1., .98, handle), (-.095, -.055, .98, .77, handle),
                (-.055, -.018, .77, .75, handle), (-.018, .008, .75, .99, handle),
                (.008, .015, .99, .98, handle), (.015, .303, .175, .175, chrome),
                (.303, .312, .175, .32, chrome), (.312, .50, .32, .32, chrome)):
            parts.extend(_chamfered("X", length*lo, length*hi,
                                   (width*rlo/2, height*rlo/2), (width*rhi/2, height*rhi/2),
                                   (0., height/2), color))
        return parts
    if name == "camera":
        # Camera is resting on its back. Its flat body is 52 mm across on a 59 mm
        # envelope; the controls project from +Y. The raised lens looks along +Z.
        body_width = width * 52/59
        center_y = (body_width-width)/2
        body_height = height * .83
        parts = _chamfered("Z", 0., body_height, (length/2, body_width/2),
                           (length/2, body_width/2), (0.,center_y), (.052,.055,.058), .94)
        lens_center = (0., center_y-.022*width)
        parts.append(_block((*lens_center, height*.855), (length*.32, width*.44, height*.05),
                            (.065,.067,.070)))
        for z0,z1,r,color in ((.88,.95,.139,(.021,.023,.027)),(.95,.975,.126,(.39,.135,.080)),
                              (.975,.992,.114,(.030,.034,.037)),(.992,1.,.046,(.12,.17,.22))):
            radius = length*r
            parts.extend(_chamfered("Z", height*z0, height*z1, (radius,radius), (radius,radius),
                                    lens_center, color))
        # Front flash window and controls. All are included in the real swept extent.
        parts.append(_block((.356*length,.13*width,.835*height),
                            (.142*length,.13*width,.01*height),(.73,.70,.62)))
        edge = center_y + body_width/2
        for x,span,depth in ((-.17,.07,width-body_width),(.04,.17,(width-body_width)*.58),
                             (.34,.095,(width-body_width)*.46)):
            parts.append(_block((x*length,edge+depth/2,.47*height),
                                (span*length,depth,.58*height),(.075,.078,.081)))
        return parts
    raise KeyError(name)


def export_object_assets(scene, directory, names=NAMES):
    """Copy the actual authored rigid bodies into self-contained USD assets at local origin."""
    from pxr import Sdf, Usd, UsdGeom
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    for name in names:
        if name not in NAMES:
            raise ValueError(f"Unknown photo-based object {name}")
        source = scene.GetPrimAtPath("/Packing/" + name)
        if not source:
            raise ValueError(f"Missing source rigid body /Packing/{name}")
        dest = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(dest, UsdGeom.GetStageMetersPerUnit(scene))
        UsdGeom.SetStageUpAxis(dest, UsdGeom.GetStageUpAxis(scene))
        path = Sdf.Path("/" + name)
        if not Sdf.CopySpec(scene.GetRootLayer(), source.GetPath(), dest.GetRootLayer(), path):
            raise RuntimeError(f"Could not export {name}")
        root = dest.GetPrimAtPath(path)
        dest.SetDefaultPrim(root)
        for prop in root.GetPropertyNames():
            if prop.startswith("xformOp:") or prop == "xformOpOrder":
                root.RemoveProperty(prop)
        if not dest.GetRootLayer().Export(str(directory / (name + ".usda"))):
            raise RuntimeError(f"Could not write {name}.usda")


if __name__ == "__main__":
    import argparse
    from pxr import Usd
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    export_object_assets(Usd.Stage.Open(str(args.scene.resolve())), args.output_dir)
