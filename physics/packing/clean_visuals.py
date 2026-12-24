"""Visual-only variations of the existing mast/puck surfaces. Do not edit the scanner or poses."""
import json
from xml.etree import ElementTree as ET
import numpy as np

COLOURS={"cap":(.73,.82,.89),"glass":(.018,.075,.135),"bracket":(.095,.136,.165)}
def jackal_description(xml):
    root=ET.fromstring(xml)
    mount=root.find("./joint[@name='puck_body_mount_joint']")
    if mount.get("type")!="fixed" or mount.find("parent").get("link")!="mast_cap":
        raise ValueError("Puck 설치 프레임 불일치")
    parts=0
    for name in ("mast_cap","puck_body"):
        for v in root.findall(f"./link[@name='{name}']/visual"):
            cyl=v.find("./geometry/cylinder")
            if name=="puck_body" and float(cyl.get("radius"))!=.0516: raise ValueError("Puck 외경 불일치")
            typ="bracket" if name=="mast_cap" else "cap" if float(cyl.get("length"))==.015 else "glass"
            mat=v.find("material")
            mat.clear()
            mat.set("name","vlp16_"+typ+str(parts))
            ET.SubElement(mat,"color",rgba=" ".join(map(str,[*COLOURS[typ],1.])))
            parts+=1
    if parts!=4: raise ValueError("Puck 시각 형상 누락")
    return ET.tostring(root,encoding="unicode")
def author(stage,source,run):
    from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
    xc=UsdGeom.XformCache()
    base=next(p for p in Usd.PrimRange(stage.GetPrimAtPath(source)) if p.GetName()=="base_link" and p.HasAPI(UsdPhysics.RigidBodyAPI))
    rows=[]
    for prim in list(Usd.PrimRange(base)):
        if not prim.GetName().startswith(("puck_body_","mast_cap_")) or not prim.IsA(UsdGeom.Gprim): continue
        if prim.HasAPI(UsdPhysics.CollisionAPI): continue
        bracket=prim.GetName().startswith("mast_cap_")
        key="bracket" if bracket else "cap" if prim.GetAttribute("height").Get()==.015 else "glass"
        radius=prim.GetAttribute("radius").Get()
        if not bracket and abs(radius-.0516)>.000001: raise ValueError("Puck 실측 반지름 불일치")
        mat=UsdShade.Material.Define(stage,"/World/CleanMaterials/vlp16_"+key)
        shader=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*COLOURS[key]))
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.42)
        shader.CreateInput("metallic",Sdf.ValueTypeNames.Float).Set(.25 if key=="cap" else .04)
        shader.CreateInput("opacity",Sdf.ValueTypeNames.Float).Set(1.)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        rows.append(dict(role=key,prim=str(prim.GetPath()),material=str(mat.GetPath()),radius=radius,
                         height=prim.GetAttribute("height").Get(),rgba=[*COLOURS[key],1.],
                         base_from_visual=np.asarray(xc.ComputeRelativeTransform(prim,base)[0]).T.tolist()))
    if sorted(p["role"] for p in rows)!=["bracket","cap","cap","glass"]: raise ValueError("VLP-16 렌더링 형상 누락")
    (run/"vlp16_visual.json").write_text(json.dumps(rows,indent=2))
