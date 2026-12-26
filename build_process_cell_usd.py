"""Generate an Isaac Sim USD scene for an automated vision inspection & pick-and-place cell.

Scene: /World (Z-up, metersPerUnit=1.0, 60 FPS)
Outputs: inspection_pick_place_cell.usd in the same directory as this script.
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
import tempfile
from pathlib import Path


def _find_isaac_root() -> Path | None:
    """Locate an Isaac Sim installation from env vars, executable path, or common locations."""
    candidates: list[Path] = []
    for var in ("ISAAC_PATH", "ISAACSIM_PATH"):
        val = os.environ.get(var, "").strip()
        if val:
            candidates.append(Path(val))

    exe = Path(sys.executable).resolve()
    for parent in exe.parents:
        if (parent / "extscache").is_dir():
            candidates.append(parent)
            break

    candidates.extend([Path(r"C:\isaacsim"), Path.home() / "isaacsim"])

    for pkg_root in (
        Path.home() / "AppData" / "Local" / "ov" / "pkg",
        Path.home() / ".local" / "share" / "ov" / "pkg",
    ):
        if pkg_root.is_dir():
            candidates.extend(sorted(pkg_root.glob("isaac*"), reverse=True))

    for cand in candidates:
        if (cand / "extscache").is_dir():
            return cand
    return None


def _register_physx_plugins(extscache: Path) -> None:
    """Register PhysxSchema USD plugins with Plug.Registry when running standalone outside Kit."""
    from pxr import Plug

    for pat in ("omni.usd.schema.physx-*",):
        for pkg_dir in sorted(extscache.glob(pat)):
            plugins_dir = pkg_dir / "plugins"
            if plugins_dir.is_dir():
                for plug_json in sorted(plugins_dir.rglob("plugInfo.json")):
                    Plug.Registry().RegisterPlugins(str(plug_json.parent))


def _bootstrap_pxr() -> None:
    """Locate bundled OpenUSD / PhysxSchema inside Isaac Sim if pxr is not yet importable."""
    isaac_root = _find_isaac_root()
    extscache = (isaac_root / "extscache") if isaac_root is not None else None
    try:
        import pxr  # noqa: F401
        if extscache is not None and extscache.is_dir():
            _register_physx_plugins(extscache)
        return
    except ImportError:
        pass

    if extscache is None or not extscache.is_dir():
        raise RuntimeError(
            "Could not import pxr and could not locate Isaac Sim. "
            "Set ISAAC_PATH to your Isaac Sim folder or run with Isaac Sim's Python."
        )

    patterns = ("omni.usd.libs-*", "omni.usd.schema.physx-*")
    for pat in patterns:
        matches = sorted(extscache.glob(pat))
        if not matches:
            raise RuntimeError(f"Could not find {pat} under {extscache}")
        pkg_dir = matches[-1]
        for sub in ("bin", "lib"):
            lib_dir = pkg_dir / sub
            if lib_dir.is_dir():
                if hasattr(os, "add_dll_directory"):
                    os.add_dll_directory(str(lib_dir))
                env_key = "PATH" if os.name == "nt" else "LD_LIBRARY_PATH"
                os.environ[env_key] = str(lib_dir) + os.pathsep + os.environ.get(env_key, "")
        sys.path.insert(0, str(pkg_dir))

    # Also ensure kit python directory is on library search path for runtime dependencies
    if isaac_root is not None:
        kit_py = isaac_root / "kit" / "python"
        if kit_py.is_dir():
            if hasattr(os, "add_dll_directory"):
                os.add_dll_directory(str(kit_py))
            env_key = "PATH" if os.name == "nt" else "LD_LIBRARY_PATH"
            os.environ[env_key] = str(kit_py) + os.pathsep + os.environ.get(env_key, "")

    _register_physx_plugins(extscache)


_bootstrap_pxr()

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402


# ---------------------------------------------------------------------------
# Math & transform helpers (USD row-vector convention: p_world = p_local * M)
# ---------------------------------------------------------------------------

def quatd_to_quatf(q: Gf.Quatd) -> Gf.Quatf:
    im = q.GetImaginary()
    return Gf.Quatf(float(q.GetReal()), Gf.Vec3f(float(im[0]), float(im[1]), float(im[2])))


def rot_x(deg: float) -> Gf.Quatd:
    return Gf.Rotation(Gf.Vec3d(1, 0, 0), deg).GetQuat()


def rot_y(deg: float) -> Gf.Quatd:
    return Gf.Rotation(Gf.Vec3d(0, 1, 0), deg).GetQuat()


def rot_z(deg: float) -> Gf.Quatd:
    return Gf.Rotation(Gf.Vec3d(0, 0, 1), deg).GetQuat()


def make_mat(pos: tuple[float, float, float] | Gf.Vec3d, rot: Gf.Quatd | None = None) -> Gf.Matrix4d:
    m = Gf.Matrix4d(1.0)
    if rot is not None:
        m.SetRotate(rot)
    m.SetTranslateOnly(Gf.Vec3d(*pos))
    return m


def decompose_mat(m: Gf.Matrix4d) -> tuple[Gf.Vec3d, Gf.Quatd]:
    pos = m.ExtractTranslation()
    # Extract orthonormal rotation cleanly via Matrix3d -> ExtractRotationQuat
    rot_m = m.ExtractRotation()
    return pos, rot_m.GetQuat()


def set_xform_trs(
    prim: Usd.Prim,
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot: Gf.Quatd | None = None,
    scale: tuple[float, float, float] | None = None,
) -> UsdGeom.Xformable:
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if rot is not None:
        xf.AddOrientOp().Set(quatd_to_quatf(rot))
    if scale is not None:
        xf.AddScaleOp().Set(Gf.Vec3f(*scale))
    return xf


def set_xform_from_mat(prim: Usd.Prim, mat: Gf.Matrix4d) -> None:
    pos, rot = decompose_mat(mat)
    set_xform_trs(prim, (pos[0], pos[1], pos[2]), rot)


# ---------------------------------------------------------------------------
# Material helpers
# ---------------------------------------------------------------------------

def create_pbr_material(
    stage: Usd.Stage,
    path: str,
    color: tuple[float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.5,
    opacity: float = 1.0,
    emissive: tuple[float, float, float] | None = None,
) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    if emissive is not None:
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    surf_out = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(surf_out)
    return mat


def create_physics_material(
    stage: Usd.Stage,
    path: str,
    static_friction: float,
    dynamic_friction: float,
    restitution: float,
) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr().Set(float(static_friction))
    api.CreateDynamicFrictionAttr().Set(float(dynamic_friction))
    api.CreateRestitutionAttr().Set(float(restitution))
    return mat


def bind_material(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def bind_physics_material(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics"
    )


# ---------------------------------------------------------------------------
# Geometry primitive builders
# ---------------------------------------------------------------------------

def add_box(
    stage: Usd.Stage,
    path: str,
    size: tuple[float, float, float],
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot: Gf.Quatd | None = None,
    mat: UsdShade.Material | None = None,
    collision: bool = False,
    phys_mat: UsdShade.Material | None = None,
) -> UsdGeom.Cube:
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr().Set(1.0)
    set_xform_trs(cube.GetPrim(), pos, rot, size)
    if mat is not None:
        bind_material(cube.GetPrim(), mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if phys_mat is not None:
        bind_physics_material(cube.GetPrim(), phys_mat)
    return cube


def add_cylinder(
    stage: Usd.Stage,
    path: str,
    radius: float,
    height: float,
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot: Gf.Quatd | None = None,
    axis: str = "Z",
    mat: UsdShade.Material | None = None,
    collision: bool = False,
    phys_mat: UsdShade.Material | None = None,
) -> UsdGeom.Cylinder:
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr().Set(float(radius))
    cyl.CreateHeightAttr().Set(float(height))
    cyl.CreateAxisAttr().Set(axis)
    set_xform_trs(cyl.GetPrim(), pos, rot)
    if mat is not None:
        bind_material(cyl.GetPrim(), mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    if phys_mat is not None:
        bind_physics_material(cyl.GetPrim(), phys_mat)
    return cyl


def add_sphere(
    stage: Usd.Stage,
    path: str,
    radius: float,
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
    mat: UsdShade.Material | None = None,
    collision: bool = False,
) -> UsdGeom.Sphere:
    sph = UsdGeom.Sphere.Define(stage, path)
    sph.CreateRadiusAttr().Set(float(radius))
    set_xform_trs(sph.GetPrim(), pos)
    if mat is not None:
        bind_material(sph.GetPrim(), mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(sph.GetPrim())
    return sph


# ---------------------------------------------------------------------------
# Scene sections
# ---------------------------------------------------------------------------

def build_materials(stage: Usd.Stage) -> dict[str, UsdShade.Material]:
    UsdGeom.Scope.Define(stage, "/World/Looks")
    UsdGeom.Scope.Define(stage, "/World/PhysicsMaterials")

    mats = {
        "FloorConcrete": create_pbr_material(stage, "/World/Looks/FloorConcrete", (0.34, 0.35, 0.37), 0.0, 0.85),
        "SafetyYellow": create_pbr_material(stage, "/World/Looks/SafetyYellow", (0.95, 0.72, 0.05), 0.05, 0.40),
        "SafetyBlack": create_pbr_material(stage, "/World/Looks/SafetyBlack", (0.10, 0.10, 0.11), 0.10, 0.55),
        "AluminumFrame": create_pbr_material(stage, "/World/Looks/AluminumFrame", (0.76, 0.78, 0.80), 0.82, 0.32),
        "DarkSteel": create_pbr_material(stage, "/World/Looks/DarkSteel", (0.20, 0.22, 0.25), 0.78, 0.42),
        "ConveyorBelt": create_pbr_material(stage, "/World/Looks/ConveyorBelt", (0.13, 0.14, 0.16), 0.05, 0.78),
        "RobotWhite": create_pbr_material(stage, "/World/Looks/RobotWhite", (0.92, 0.93, 0.94), 0.12, 0.28),
        "RobotAccentBlue": create_pbr_material(stage, "/World/Looks/RobotAccentBlue", (0.08, 0.38, 0.82), 0.25, 0.30),
        "RobotJointDark": create_pbr_material(stage, "/World/Looks/RobotJointDark", (0.16, 0.17, 0.20), 0.55, 0.38),
        "WorkpieceOK": create_pbr_material(stage, "/World/Looks/WorkpieceOK", (0.12, 0.48, 0.88), 0.82, 0.24),
        "WorkpieceNG": create_pbr_material(stage, "/World/Looks/WorkpieceNG", (0.92, 0.30, 0.08), 0.40, 0.38),
        "TrayMold": create_pbr_material(stage, "/World/Looks/TrayMold", (0.24, 0.27, 0.31), 0.05, 0.65),
        "RejectBinRed": create_pbr_material(stage, "/World/Looks/RejectBinRed", (0.76, 0.15, 0.12), 0.12, 0.48),
        "CabinetBeigeGray": create_pbr_material(stage, "/World/Looks/CabinetBeigeGray", (0.72, 0.73, 0.70), 0.18, 0.50),
        "ScreenDark": create_pbr_material(
            stage, "/World/Looks/ScreenDark", (0.05, 0.08, 0.12), 0.10, 0.15, emissive=(0.08, 0.30, 0.58)
        ),
        "GlassGuard": create_pbr_material(stage, "/World/Looks/GlassGuard", (0.76, 0.88, 0.94), 0.05, 0.08, opacity=0.22),
        "LightGreenOn": create_pbr_material(
            stage, "/World/Looks/LightGreenOn", (0.12, 0.90, 0.24), 0.0, 0.20, emissive=(0.15, 0.95, 0.25)
        ),
        "LightAmberOff": create_pbr_material(stage, "/World/Looks/LightAmberOff", (0.48, 0.34, 0.08), 0.0, 0.35),
        "LightRedOff": create_pbr_material(stage, "/World/Looks/LightRedOff", (0.42, 0.10, 0.10), 0.0, 0.35),
        "LedRingWhite": create_pbr_material(
            stage, "/World/Looks/LedRingWhite", (1.0, 1.0, 1.0), 0.0, 0.10, emissive=(0.95, 0.98, 1.0)
        ),
        "SensorRed": create_pbr_material(
            stage, "/World/Looks/SensorRed", (0.95, 0.12, 0.10), 0.0, 0.20, emissive=(0.95, 0.12, 0.08)
        ),
        "OkGreenPlate": create_pbr_material(stage, "/World/Looks/OkGreenPlate", (0.12, 0.62, 0.28), 0.15, 0.42),
    }

    phys_mats = {
        "BeltPhysicsMat": create_physics_material(stage, "/World/PhysicsMaterials/BeltPhysicsMat", 0.85, 0.75, 0.02),
        "WorkpiecePhysicsMat": create_physics_material(stage, "/World/PhysicsMaterials/WorkpiecePhysicsMat", 0.70, 0.60, 0.05),
        "TablePhysicsMat": create_physics_material(stage, "/World/PhysicsMaterials/TablePhysicsMat", 0.65, 0.55, 0.05),
    }
    mats.update(phys_mats)
    return mats


def build_physics_scene(stage: Usd.Stage) -> None:
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)

    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx_scene.CreateTimeStepsPerSecondAttr().Set(60)
    physx_scene.CreateEnableCCDAttr().Set(True)
    physx_scene.CreateEnableStabilizationAttr().Set(True)
    physx_scene.CreateBroadphaseTypeAttr().Set("MBP")
    physx_scene.CreateSolverTypeAttr().Set("TGS")


def build_environment(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    UsdGeom.Xform.Define(stage, "/World/Environment")

    # Factory floor (top surface at Z = 0.0)
    add_box(
        stage,
        "/World/Environment/Floor",
        size=(10.0, 10.0, 0.05),
        pos=(0.0, 0.0, -0.025),
        mat=mats["FloorConcrete"],
        collision=True,
        phys_mat=mats["TablePhysicsMat"],
    )

    # Hazard border strips outlining X in [-2.2, 2.2], Y in [-1.5, 1.6]
    UsdGeom.Xform.Define(stage, "/World/Environment/FloorMarkings")
    w = 0.06
    z = 0.0015
    h = 0.003
    add_box(stage, "/World/Environment/FloorMarkings/FrontStrip", (4.4 + w, w, h), (0.0, -1.5, z), mat=mats["SafetyYellow"])
    add_box(stage, "/World/Environment/FloorMarkings/BackStrip", (4.4 + w, w, h), (0.0, 1.6, z), mat=mats["SafetyYellow"])
    add_box(stage, "/World/Environment/FloorMarkings/LeftStrip", (w, 3.1, h), (-2.2, 0.05, z), mat=mats["SafetyYellow"])
    add_box(stage, "/World/Environment/FloorMarkings/RightStrip", (w, 3.1, h), (2.2, 0.05, z), mat=mats["SafetyYellow"])

    # Corner accent blocks
    for idx, (cx, cy) in enumerate([(-2.2, -1.5), (2.2, -1.5), (-2.2, 1.6), (2.2, 1.6)]):
        add_box(stage, f"/World/Environment/FloorMarkings/Corner_{idx}", (0.14, 0.14, h + 0.0005), (cx, cy, z), mat=mats["SafetyBlack"])

    # Safety fence (back wall Y = 1.55, side walls X = +/-2.15 for Y in [0.15, 1.55])
    fence_root = "/World/Environment/SafetyFence"
    UsdGeom.Xform.Define(stage, fence_root)
    post_h = 1.80
    post_size = (0.05, 0.05, post_h)

    post_coords = [
        # Back fence posts
        (-2.15, 1.55), (-1.075, 1.55), (0.0, 1.55), (1.075, 1.55), (2.15, 1.55),
        # Side fence front posts
        (-2.15, 0.15), (2.15, 0.15),
    ]
    for i, (px, py) in enumerate(post_coords):
        add_box(stage, f"{fence_root}/Post_{i}", post_size, (px, py, post_h * 0.5), mat=mats["SafetyYellow"], collision=True)
        add_box(stage, f"{fence_root}/PostBase_{i}", (0.12, 0.12, 0.015), (px, py, 0.0075), mat=mats["DarkSteel"])

    # Back rails & glass panels
    add_box(stage, f"{fence_root}/BackTopRail", (4.30, 0.04, 0.04), (0.0, 1.55, 1.78), mat=mats["AluminumFrame"])
    add_box(stage, f"{fence_root}/BackMidRail", (4.30, 0.035, 0.035), (0.0, 1.55, 0.90), mat=mats["AluminumFrame"])
    add_box(stage, f"{fence_root}/BackBotRail", (4.30, 0.04, 0.04), (0.0, 1.55, 0.08), mat=mats["AluminumFrame"])
    for i, cx in enumerate([-1.6125, -0.5375, 0.5375, 1.6125]):
        add_box(stage, f"{fence_root}/BackGlass_{i}", (1.02, 0.012, 1.66), (cx, 1.55, 0.93), mat=mats["GlassGuard"])

    # Left & Right rails & glass panels (Y in [0.15, 1.55], length 1.40, center Y = 0.85)
    for side_name, sx in [("Left", -2.15), ("Right", 2.15)]:
        add_box(stage, f"{fence_root}/{side_name}TopRail", (0.04, 1.40, 0.04), (sx, 0.85, 1.78), mat=mats["AluminumFrame"])
        add_box(stage, f"{fence_root}/{side_name}MidRail", (0.035, 1.40, 0.035), (sx, 0.85, 0.90), mat=mats["AluminumFrame"])
        add_box(stage, f"{fence_root}/{side_name}BotRail", (0.04, 1.40, 0.04), (sx, 0.85, 0.08), mat=mats["AluminumFrame"])
        add_box(stage, f"{fence_root}/{side_name}Glass", (0.012, 1.34, 1.66), (sx, 0.85, 0.93), mat=mats["GlassGuard"])


def build_conveyor(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    root = "/World/Conveyor"
    UsdGeom.Xform.Define(stage, root)

    y_center = -0.35
    length = 3.50
    belt_width = 0.40
    belt_thickness = 0.04
    belt_z_center = 0.78  # Top surface Z = 0.80, bottom Z = 0.76

    # Kinematic conveyor belt surface with PhysxSurfaceVelocityAPI (unit-scale Xform wrapper)
    belt_rb = UsdGeom.Xform.Define(stage, f"{root}/BeltSurface")
    set_xform_trs(belt_rb.GetPrim(), (0.0, y_center, belt_z_center))
    rb_api = UsdPhysics.RigidBodyAPI.Apply(belt_rb.GetPrim())
    rb_api.CreateKinematicEnabledAttr().Set(True)

    surf_api = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(belt_rb.GetPrim())
    surf_api.CreateSurfaceVelocityEnabledAttr().Set(True)
    surf_api.CreateSurfaceVelocityLocalSpaceAttr().Set(True)
    surf_api.CreateSurfaceVelocityAttr().Set(Gf.Vec3f(0.22, 0.0, 0.0))

    add_box(
        stage,
        f"{root}/BeltSurface/BeltGeom",
        size=(length, belt_width, belt_thickness),
        pos=(0.0, 0.0, 0.0),
        mat=mats["ConveyorBelt"],
        collision=True,
        phys_mat=mats["BeltPhysicsMat"],
    )

    # End rollers at X = +/-1.75, Y = -0.35, Z = 0.765 (axis Y)
    for name, rx in [("RollerInfeed", -1.75), ("RollerOutfeed", 1.75)]:
        add_cylinder(
            stage,
            f"{root}/{name}",
            radius=0.035,
            height=0.41,
            pos=(rx, y_center, 0.765),
            axis="Y",
            mat=mats["DarkSteel"],
        )

    # Aluminum side rails
    for name, ry in [("SideRailFront", -0.575), ("SideRailBack", -0.125)]:
        add_box(stage, f"{root}/{name}", (3.56, 0.05, 0.085), (0.0, ry, 0.755), mat=mats["AluminumFrame"])

    # 4 pairs of steel legs with foot pads & cross-braces (Z = 0.0 to 0.72)
    leg_xs = [-1.45, -0.48, 0.48, 1.45]
    for i, lx in enumerate(leg_xs):
        for side_name, ly in [("F", -0.55), ("B", -0.15)]:
            add_box(stage, f"{root}/Leg_{i}_{side_name}", (0.05, 0.05, 0.70), (lx, ly, 0.37), mat=mats["DarkSteel"], collision=True)
            add_box(stage, f"{root}/FootPad_{i}_{side_name}", (0.10, 0.10, 0.02), (lx, ly, 0.01), mat=mats["SafetyBlack"])
        add_box(stage, f"{root}/CrossBrace_{i}", (0.04, 0.40, 0.04), (lx, y_center, 0.24), mat=mats["AluminumFrame"])

    # Longitudinal lower tie beam
    add_box(stage, f"{root}/LowerTieBeam", (2.94, 0.04, 0.04), (0.0, y_center, 0.24), mat=mats["AluminumFrame"])

    # Side drive motor unit
    add_cylinder(stage, f"{root}/DriveMotor", radius=0.065, height=0.20, pos=(1.55, -0.71, 0.73), axis="Y", mat=mats["RobotAccentBlue"])
    add_box(stage, f"{root}/DriveGearbox", (0.14, 0.10, 0.14), (1.55, -0.61, 0.73), mat=mats["DarkSteel"])

    # Guide rails (Y = -0.535 and -0.165, Z in [0.80, 0.85], thickness 0.015m)
    for name, gy in [("GuideRailFront", -0.535), ("GuideRailBack", -0.165)]:
        add_box(
            stage,
            f"{root}/{name}",
            size=(3.30, 0.015, 0.05),
            pos=(-0.05, gy, 0.825),
            mat=mats["AluminumFrame"],
            collision=True,
            phys_mat=mats["TablePhysicsMat"],
        )
        # Mounting brackets along rails
        for bi, bx in enumerate([-1.40, -0.70, 0.0, 0.70, 1.40]):
            by_off = -0.025 if gy < y_center else 0.025
            add_box(stage, f"{root}/{name}_Bracket_{bi}", (0.025, 0.04, 0.025), (bx, gy + by_off, 0.81), mat=mats["DarkSteel"])

    # Stopper gate at X = 0.50 (clearance 2.5 mm above belt top Z = 0.80)
    add_box(
        stage,
        f"{root}/StopperGate",
        size=(0.02, 0.35, 0.055),
        pos=(0.50, y_center, 0.83),
        mat=mats["SafetyYellow"],
        collision=True,
        phys_mat=mats["TablePhysicsMat"],
    )
    add_box(stage, f"{root}/StopperActuator", (0.05, 0.06, 0.10), (0.50, -0.61, 0.83), mat=mats["DarkSteel"])

    # Photoelectric presence sensor at (0.44, -0.58, 0.85)
    add_box(stage, f"{root}/SensorBracket", (0.03, 0.04, 0.09), (0.44, -0.59, 0.81), mat=mats["AluminumFrame"])
    add_box(stage, f"{root}/PresenceSensor", (0.045, 0.035, 0.035), (0.44, -0.58, 0.85), mat=mats["SafetyBlack"])
    add_sphere(stage, f"{root}/PresenceSensorLens", radius=0.010, pos=(0.44, -0.56, 0.85), mat=mats["SensorRed"])


def build_inspection_station(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    root = "/World/InspectionStation"
    UsdGeom.Xform.Define(stage, root)

    gx = -0.15
    gy_c = -0.35
    # Two vertical aluminum columns straddling the conveyor
    for name, gy in [("ColumnFront", -0.64), ("ColumnBack", -0.06)]:
        add_box(stage, f"{root}/{name}", (0.055, 0.055, 1.55), (gx, gy, 0.775), mat=mats["AluminumFrame"], collision=True)
        add_box(stage, f"{root}/{name}Foot", (0.14, 0.14, 0.02), (gx, gy, 0.01), mat=mats["DarkSteel"])

    # Top crossbeam
    add_box(stage, f"{root}/CrossBeam", (0.06, 0.64, 0.06), (gx, gy_c, 1.525), mat=mats["AluminumFrame"])
    # Subtle side gussets
    add_box(stage, f"{root}/GussetFront", (0.04, 0.08, 0.08), (gx, -0.59, 1.47), mat=mats["DarkSteel"])
    add_box(stage, f"{root}/GussetBack", (0.04, 0.08, 0.08), (gx, -0.11, 1.47), mat=mats["DarkSteel"])

    # Vision camera housing & downward lens
    add_box(stage, f"{root}/CameraMount", (0.10, 0.10, 0.08), (gx, gy_c, 1.465), mat=mats["DarkSteel"])
    add_box(stage, f"{root}/CameraBody", (0.09, 0.09, 0.09), (gx, gy_c, 1.40), mat=mats["RobotJointDark"])
    add_cylinder(stage, f"{root}/CameraLens", radius=0.026, height=0.06, pos=(gx, gy_c, 1.32), axis="Z", mat=mats["SafetyBlack"])

    # LED ring / illumination bar at Z = 1.28
    add_cylinder(stage, f"{root}/LedRingHousing", radius=0.075, height=0.024, pos=(gx, gy_c, 1.29), axis="Z", mat=mats["AluminumFrame"])
    add_cylinder(stage, f"{root}/LedRingEmitter", radius=0.068, height=0.008, pos=(gx, gy_c, 1.276), axis="Z", mat=mats["LedRingWhite"])

    # Status indicator strip on front face of crossbeam
    add_box(stage, f"{root}/StatusStrip", (0.012, 0.30, 0.018), (gx, gy_c, 1.56), mat=mats["LightGreenOn"])


def _add_joint(
    stage: Usd.Stage,
    path: str,
    joint_type: str,
    body0_path: str | None,
    body1_path: str,
    mat_body0: Gf.Matrix4d | None,
    mat_body1: Gf.Matrix4d,
    mat_joint_world: Gf.Matrix4d,
    axis: str = "Z",
    lower_limit: float | None = None,
    upper_limit: float | None = None,
    drive_type: str | None = None,
    stiffness: float = 0.0,
    damping: float = 0.0,
    max_force: float = 500.0,
    target_pos: float = 0.0,
) -> Usd.Prim:
    if joint_type == "fixed":
        joint = UsdPhysics.FixedJoint.Define(stage, path)
    elif joint_type == "revolute":
        joint = UsdPhysics.RevoluteJoint.Define(stage, path)
        joint.CreateAxisAttr().Set(axis)
        if lower_limit is not None:
            joint.CreateLowerLimitAttr().Set(float(lower_limit))
        if upper_limit is not None:
            joint.CreateUpperLimitAttr().Set(float(upper_limit))
    elif joint_type == "prismatic":
        joint = UsdPhysics.PrismaticJoint.Define(stage, path)
        joint.CreateAxisAttr().Set(axis)
        if lower_limit is not None:
            joint.CreateLowerLimitAttr().Set(float(lower_limit))
        if upper_limit is not None:
            joint.CreateUpperLimitAttr().Set(float(upper_limit))
    else:
        raise ValueError(f"Unsupported joint_type: {joint_type}")

    if body0_path is not None and mat_body0 is not None:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0_path)])
        m_local0 = mat_joint_world * mat_body0.GetInverse()
    else:
        m_local0 = mat_joint_world

    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1_path)])
    m_local1 = mat_joint_world * mat_body1.GetInverse()

    p0, r0 = decompose_mat(m_local0)
    p1, r1 = decompose_mat(m_local1)

    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(float(p0[0]), float(p0[1]), float(p0[2])))
    joint.CreateLocalRot0Attr().Set(quatd_to_quatf(r0))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(float(p1[0]), float(p1[1]), float(p1[2])))
    joint.CreateLocalRot1Attr().Set(quatd_to_quatf(r1))

    if drive_type is not None:
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), drive_type)
        drive.CreateTypeAttr().Set("force")
        drive.CreateStiffnessAttr().Set(float(stiffness))
        drive.CreateDampingAttr().Set(float(damping))
        drive.CreateMaxForceAttr().Set(float(max_force))
        drive.CreateTargetPositionAttr().Set(float(target_pos))

    return joint.GetPrim()


def _define_link(
    stage: Usd.Stage,
    path: str,
    world_mat: Gf.Matrix4d,
    mass_kg: float,
) -> UsdGeom.Xform:
    xf = UsdGeom.Xform.Define(stage, path)
    set_xform_from_mat(xf.GetPrim(), world_mat)
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    mass_api = UsdPhysics.MassAPI.Apply(xf.GetPrim())
    mass_api.CreateMassAttr().Set(float(mass_kg))
    return xf


def build_robot_cell(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> Gf.Vec3d:
    cell_root = "/World/RobotCell"
    cell_xf = UsdGeom.Xform.Define(stage, cell_root)
    base_xy = (0.38, 0.42, 0.0)
    set_xform_trs(cell_xf.GetPrim(), base_xy)

    # Pedestal (Z in [0.0, 0.70])
    ped_root = f"{cell_root}/Pedestal"
    UsdGeom.Xform.Define(stage, ped_root)
    add_box(stage, f"{ped_root}/BaseFlange", (0.46, 0.46, 0.04), (0.0, 0.0, 0.02), mat=mats["DarkSteel"], collision=True)
    add_cylinder(stage, f"{ped_root}/Column", radius=0.145, height=0.62, pos=(0.0, 0.0, 0.35), axis="Z", mat=mats["DarkSteel"], collision=True)
    add_cylinder(stage, f"{ped_root}/TopPlate", radius=0.19, height=0.04, pos=(0.0, 0.0, 0.68), axis="Z", mat=mats["AluminumFrame"], collision=True)
    # Decorative anchor collar
    add_cylinder(stage, f"{ped_root}/AccentRing", radius=0.152, height=0.025, pos=(0.0, 0.0, 0.62), axis="Z", mat=mats["RobotAccentBlue"])

    # Robot arm articulation root at identity relative to RobotCell
    arm_root = f"{cell_root}/RobotArm"
    arm_xf = UsdGeom.Xform.Define(stage, arm_root)
    UsdPhysics.ArticulationRootAPI.Apply(arm_xf.GetPrim())
    px_art = PhysxSchema.PhysxArticulationAPI.Apply(arm_xf.GetPrim())
    px_art.CreateEnabledSelfCollisionsAttr().Set(False)
    px_art.CreateSolverPositionIterationCountAttr().Set(32)
    px_art.CreateSolverVelocityIterationCountAttr().Set(4)

    joints_scope = f"{arm_root}/Joints"
    UsdGeom.Scope.Define(stage, joints_scope)

    # Compute exact link frames in RobotCell local coords (pure translation from world)
    # Facing -Y toward conveyor pick zone (world X=0.38, Y~-0.26, Z~0.97..1.07).
    # Note: In USD row-vector convention, let's compute child positions explicitly with math!
    theta1_deg = 25.0  # upper arm pitched 25 deg from +Z toward -Y
    theta2_deg = 112.0  # forearm pitched 112 deg from +Z toward -Y (angled forward/down)
    L1 = 0.44
    L2 = 0.40

    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)

    p_base = Gf.Vec3d(0.0, 0.0, 0.70)
    p_shoulder = Gf.Vec3d(0.0, 0.0, 0.80)
    p_j2 = Gf.Vec3d(0.0, 0.0, 0.92)  # shoulder pitch axis X

    # Upper arm frame: origin at j2, local +Z points along upper arm toward elbow
    m_upper = make_mat(p_j2, rot_x(theta1_deg))
    # Verify +Z direction in row-vector convention:
    dir_u = m_upper.TransformDir(Gf.Vec3d(0, 0, 1))
    # Make sure upper arm points toward -Y; if sign differs, negate angle
    if dir_u[1] > 0:
        theta1_deg = -theta1_deg
        theta2_deg = -theta2_deg
        m_upper = make_mat(p_j2, rot_x(theta1_deg))
        dir_u = m_upper.TransformDir(Gf.Vec3d(0, 0, 1))

    p_elbow = p_j2 + dir_u * L1

    # Forearm frame: origin at elbow, local +Z points along forearm toward wrist_1
    m_forearm = make_mat(p_elbow, rot_x(theta2_deg))
    dir_f = m_forearm.TransformDir(Gf.Vec3d(0, 0, 1))
    p_wrist1 = p_elbow + dir_f * L2

    # Wrist links stepping slightly forward (-Y) and down (-Z) so flange points straight down (-Z)
    p_wrist2 = Gf.Vec3d(0.0, p_wrist1[1] - 0.085, p_wrist1[2] - 0.060)
    p_wrist3 = Gf.Vec3d(0.0, p_wrist2[1], p_wrist2[2] - 0.055)
    p_gripper = Gf.Vec3d(0.0, p_wrist3[1], p_wrist3[2] - 0.035)
    p_finger_l = Gf.Vec3d(-0.042, p_gripper[1], p_gripper[2] - 0.070)
    p_finger_r = Gf.Vec3d(0.042, p_gripper[1], p_gripper[2] - 0.070)

    # Link matrices in RobotCell frame (note: RobotCell is a pure translation offset from World,
    # and joints only depend on relative transform between body0 and body1, while fixed anchor
    # uses RobotCell local frame since Joint prim is inside RobotArm under RobotCell).
    # Wait: for FixedJoint with no body0, PhysX interprets localPos0 in WORLD coordinates!
    # So we compute world offset explicitly for the base anchor joint.
    world_offset = Gf.Vec3d(*base_xy)

    m_base = make_mat(p_base)
    m_shoulder = make_mat(p_shoulder)
    m_wrist1 = make_mat(p_wrist1)
    m_wrist2 = make_mat(p_wrist2)
    m_wrist3 = make_mat(p_wrist3)
    m_gripper = make_mat(p_gripper)
    m_finger_l = make_mat(p_finger_l)
    m_finger_r = make_mat(p_finger_r)

    # 1. base_link
    bp = f"{arm_root}/base_link"
    _define_link(stage, bp, m_base, 8.0)
    add_cylinder(stage, f"{bp}/VisualBase", 0.14, 0.08, (0, 0, 0.04), mat=mats["RobotWhite"])
    add_cylinder(stage, f"{bp}/BaseAccent", 0.142, 0.018, (0, 0, 0.075), mat=mats["RobotJointDark"])
    add_cylinder(stage, f"{bp}/CollisionBase", 0.135, 0.076, (0, 0, 0.042), mat=mats["RobotWhite"], collision=True)
    # Hide collision visual? Set purpose=guide on collision prims so visuals are crisp
    UsdGeom.Imageable(stage.GetPrimAtPath(f"{bp}/CollisionBase")).CreatePurposeAttr().Set("guide")

    # 2. shoulder_link
    sp = f"{arm_root}/shoulder_link"
    _define_link(stage, sp, m_shoulder, 6.0)
    add_cylinder(stage, f"{sp}/TurretBody", 0.10, 0.13, (0, 0, 0.065), mat=mats["RobotWhite"], collision=True)
    add_cylinder(stage, f"{sp}/ShoulderMotor", 0.078, 0.21, (0, 0, 0.12), axis="X", mat=mats["RobotJointDark"], collision=True)
    add_cylinder(stage, f"{sp}/ShoulderCapBlueL", 0.065, 0.015, (-0.106, 0, 0.12), axis="X", mat=mats["RobotAccentBlue"])
    add_cylinder(stage, f"{sp}/ShoulderCapBlueR", 0.065, 0.015, (0.106, 0, 0.12), axis="X", mat=mats["RobotAccentBlue"])

    # 3. upper_arm_link (origin at j2, extends L1 along local +Z)
    up = f"{arm_root}/upper_arm_link"
    _define_link(stage, up, m_upper, 5.5)
    add_box(stage, f"{up}/ArmShell", (0.105, 0.12, L1 - 0.06), (0, 0, L1 * 0.5), mat=mats["RobotWhite"], collision=True)
    add_box(stage, f"{up}/AccentStripeL", (0.012, 0.04, L1 - 0.16), (-0.055, 0, L1 * 0.52), mat=mats["RobotAccentBlue"])
    add_box(stage, f"{up}/AccentStripeR", (0.012, 0.04, L1 - 0.16), (0.055, 0, L1 * 0.52), mat=mats["RobotAccentBlue"])
    add_cylinder(stage, f"{up}/ElbowMotor", 0.068, 0.17, (0, 0, L1), axis="X", mat=mats["RobotJointDark"], collision=True)

    # 4. forearm_link (origin at elbow, extends L2 along local +Z)
    fp = f"{arm_root}/forearm_link"
    _define_link(stage, fp, m_forearm, 3.8)
    add_cylinder(stage, f"{fp}/ForearmTube", 0.054, L2 - 0.05, (0, 0, L2 * 0.5), axis="Z", mat=mats["RobotWhite"], collision=True)
    add_cylinder(stage, f"{fp}/ForearmCollar", 0.060, 0.04, (0, 0, 0.12), axis="Z", mat=mats["RobotAccentBlue"])
    add_cylinder(stage, f"{fp}/Wrist1Housing", 0.052, 0.13, (0, 0, L2), axis="X", mat=mats["RobotJointDark"])

    # 5. wrist_1_link
    w1p = f"{arm_root}/wrist_1_link"
    _define_link(stage, w1p, m_wrist1, 1.5)
    add_box(stage, f"{w1p}/Body", (0.088, 0.115, 0.088), (0, -0.042, -0.02), mat=mats["RobotWhite"], collision=True)
    add_cylinder(stage, f"{w1p}/JointCap", 0.044, 0.10, (0, -0.085, -0.03), axis="Y", mat=mats["RobotJointDark"])

    # 6. wrist_2_link
    w2p = f"{arm_root}/wrist_2_link"
    _define_link(stage, w2p, m_wrist2, 1.0)
    add_cylinder(stage, f"{w2p}/Housing", 0.045, 0.075, (0, 0, -0.02), axis="Z", mat=mats["RobotWhite"], collision=True)
    add_cylinder(stage, f"{w2p}/AccentBand", 0.048, 0.015, (0, 0, -0.042), axis="Z", mat=mats["RobotAccentBlue"])

    # 7. wrist_3_link (tool flange facing -Z)
    w3p = f"{arm_root}/wrist_3_link"
    _define_link(stage, w3p, m_wrist3, 0.5)
    add_cylinder(stage, f"{w3p}/Flange", 0.042, 0.024, (0, 0, -0.012), axis="Z", mat=mats["DarkSteel"], collision=True)

    # 8. gripper_base
    gp = f"{arm_root}/gripper_base"
    _define_link(stage, gp, m_gripper, 0.8)
    add_box(stage, f"{gp}/Body", (0.180, 0.075, 0.068), (0, 0, -0.015), mat=mats["RobotJointDark"], collision=True)
    add_box(stage, f"{gp}/StatusBand", (0.183, 0.078, 0.012), (0, 0, 0.005), mat=mats["RobotAccentBlue"])
    add_box(stage, f"{gp}/SlideRail", (0.190, 0.036, 0.016), (0, 0, -0.052), mat=mats["AluminumFrame"])

    # 9. finger_left & 10. finger_right (parallel jaw fingers)
    flp = f"{arm_root}/finger_left"
    _define_link(stage, flp, m_finger_l, 0.15)
    add_box(stage, f"{flp}/Jaw", (0.018, 0.042, 0.088), (0, 0, -0.025), mat=mats["AluminumFrame"], collision=True)
    add_box(stage, f"{flp}/Pad", (0.006, 0.040, 0.060), (0.012, 0, -0.038), mat=mats["SafetyBlack"], collision=True)

    frp = f"{arm_root}/finger_right"
    _define_link(stage, frp, m_finger_r, 0.15)
    add_box(stage, f"{frp}/Jaw", (0.018, 0.042, 0.088), (0, 0, -0.025), mat=mats["AluminumFrame"], collision=True)
    add_box(stage, f"{frp}/Pad", (0.006, 0.040, 0.060), (-0.012, 0, -0.038), mat=mats["SafetyBlack"], collision=True)

    # Joints
    # World anchor FixedJoint (body0 unset -> localPos0/localRot0 interpreted in WORLD frame)
    m_base_world = make_mat(p_base + world_offset)
    _add_joint(stage, f"{joints_scope}/world_fixed_joint", "fixed", None, bp, None, m_base_world, m_base_world)

    # Revolute joints 1..6 (all computed in common RobotCell frame)
    _add_joint(
        stage, f"{joints_scope}/joint_1", "revolute", bp, sp, m_base, m_shoulder, make_mat(p_shoulder),
        axis="Z", lower_limit=-170.0, upper_limit=170.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=800.0,
    )
    _add_joint(
        stage, f"{joints_scope}/joint_2", "revolute", sp, up, m_shoulder, m_upper, make_mat(p_j2),
        axis="X", lower_limit=-120.0, upper_limit=120.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=800.0,
    )
    _add_joint(
        stage, f"{joints_scope}/joint_3", "revolute", up, fp, m_upper, m_forearm, make_mat(p_elbow),
        axis="X", lower_limit=-135.0, upper_limit=135.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=600.0,
    )
    _add_joint(
        stage, f"{joints_scope}/joint_4", "revolute", fp, w1p, m_forearm, m_wrist1, make_mat(p_wrist1),
        axis="X", lower_limit=-150.0, upper_limit=150.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=300.0,
    )
    _add_joint(
        stage, f"{joints_scope}/joint_5", "revolute", w1p, w2p, m_wrist1, m_wrist2, make_mat(p_wrist2),
        axis="Y", lower_limit=-150.0, upper_limit=150.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=200.0,
    )
    _add_joint(
        stage, f"{joints_scope}/joint_6", "revolute", w2p, w3p, m_wrist2, m_wrist3, make_mat(p_wrist3),
        axis="Z", lower_limit=-180.0, upper_limit=180.0, drive_type="angular", stiffness=4000.0, damping=400.0, max_force=150.0,
    )

    # Fixed mount wrist_3 -> gripper_base
    _add_joint(stage, f"{joints_scope}/gripper_mount_joint", "fixed", w3p, gp, m_wrist3, m_gripper, make_mat(p_gripper))

    # Parallel prismatic fingers
    _add_joint(
        stage, f"{joints_scope}/finger_left_joint", "prismatic", gp, flp, m_gripper, m_finger_l, make_mat(p_finger_l),
        axis="X", lower_limit=-0.040, upper_limit=0.040, drive_type="linear", stiffness=500.0, damping=50.0, max_force=120.0,
    )
    _add_joint(
        stage, f"{joints_scope}/finger_right_joint", "prismatic", gp, frp, m_gripper, m_finger_r, make_mat(p_finger_r),
        axis="X", lower_limit=-0.040, upper_limit=0.040, drive_type="linear", stiffness=500.0, damping=50.0, max_force=120.0,
    )

    gripper_world = p_gripper + world_offset
    print(f"Robot wrist_3 world pos: {p_wrist3 + world_offset}")
    print(f"Robot gripper_base world pos: {gripper_world}")
    print(f"Robot finger tip approx Z: {gripper_world[2] - 0.139:.4f} (belt top=0.8000)")
    return gripper_world


def build_output_stations(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    UsdGeom.Xform.Define(stage, "/World/OutputStations")

    # ------------------------------------------------------------------
    # OK_Station at (1.12, 0.42, 0.0)
    # ------------------------------------------------------------------
    ok_root = "/World/OutputStations/OK_Station"
    ok_xf = UsdGeom.Xform.Define(stage, ok_root)
    set_xform_trs(ok_xf.GetPrim(), (1.12, 0.42, 0.0))

    # Tabletop 0.72 x 0.64, top Z = 0.78 (thickness 0.03 -> center Z = 0.765)
    add_box(
        stage, f"{ok_root}/TableTop", (0.72, 0.64, 0.03), (0.0, 0.0, 0.765),
        mat=mats["AluminumFrame"], collision=True, phys_mat=mats["TablePhysicsMat"],
    )
    # Legs (Z = 0.0 to 0.75)
    for idx, (lx, ly) in enumerate([(-0.32, -0.28), (0.32, -0.28), (-0.32, 0.28), (0.32, 0.28)]):
        add_box(stage, f"{ok_root}/Leg_{idx}", (0.045, 0.045, 0.735), (lx, ly, 0.3825), mat=mats["DarkSteel"], collision=True)
        add_box(stage, f"{ok_root}/Foot_{idx}", (0.08, 0.08, 0.015), (lx, ly, 0.0075), mat=mats["SafetyBlack"])
    # Lower shelf
    add_box(stage, f"{ok_root}/LowerShelf", (0.64, 0.56, 0.02), (0.0, 0.0, 0.20), mat=mats["DarkSteel"])

    # Green "OK" indicator plate on front edge
    add_box(stage, f"{ok_root}/OkIndicatorPlate", (0.28, 0.012, 0.045), (0.0, -0.325, 0.755), mat=mats["OkGreenPlate"])

    # Molded 2x3 parts tray sitting at Z = 0.78 (0.52 x 0.36, base top Z = 0.795, walls/dividers up to Z = 0.83)
    tray_root = f"{ok_root}/PartsTray"
    UsdGeom.Xform.Define(stage, tray_root)
    add_box(
        stage, f"{tray_root}/Base", (0.52, 0.36, 0.015), (0.0, 0.0, 0.7875),
        mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"],
    )
    # Outer walls (thickness 0.02, height 0.035 -> Z in [0.795, 0.83])
    add_box(stage, f"{tray_root}/WallFront", (0.52, 0.02, 0.035), (0.0, -0.17, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{tray_root}/WallBack", (0.52, 0.02, 0.035), (0.0, 0.17, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{tray_root}/WallLeft", (0.02, 0.32, 0.035), (-0.25, 0.0, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{tray_root}/WallRight", (0.02, 0.32, 0.035), (0.25, 0.0, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    # Internal dividers creating 3x2 slots centered at X_off in [-0.16, 0.0, 0.16], Y_off in [-0.08, 0.08]
    add_box(stage, f"{tray_root}/DividerX1", (0.016, 0.32, 0.035), (-0.08, 0.0, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{tray_root}/DividerX2", (0.016, 0.32, 0.035), (0.08, 0.0, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{tray_root}/DividerY", (0.48, 0.016, 0.035), (0.0, 0.0, 0.8125), mat=mats["TrayMold"], collision=True, phys_mat=mats["TablePhysicsMat"])

    # ------------------------------------------------------------------
    # NG_Station at (-0.38, 0.48, 0.0)
    # ------------------------------------------------------------------
    ng_root = "/World/OutputStations/NG_Station"
    ng_xf = UsdGeom.Xform.Define(stage, ng_root)
    set_xform_trs(ng_xf.GetPrim(), (-0.38, 0.48, 0.0))

    # Open-top hollow reject bin (0.48 x 0.42 x 0.56, 5 panels with CollisionAPI)
    t = 0.02
    add_box(stage, f"{ng_root}/BinFloor", (0.48, 0.42, t), (0.0, 0.0, t * 0.5), mat=mats["DarkSteel"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{ng_root}/BinFront", (0.48, t, 0.54), (0.0, -0.20, 0.29), mat=mats["RejectBinRed"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{ng_root}/BinBack", (0.48, t, 0.54), (0.0, 0.20, 0.29), mat=mats["RejectBinRed"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{ng_root}/BinLeft", (t, 0.38, 0.54), (-0.23, 0.0, 0.29), mat=mats["RejectBinRed"], collision=True, phys_mat=mats["TablePhysicsMat"])
    add_box(stage, f"{ng_root}/BinRight", (t, 0.38, 0.54), (0.23, 0.0, 0.29), mat=mats["RejectBinRed"], collision=True, phys_mat=mats["TablePhysicsMat"])

    # Angled red chute collar (Z = 0.56 to 0.66)
    chute_h = 0.115
    ang = 24.0
    add_box(stage, f"{ng_root}/ChuteFront", (0.50, 0.015, chute_h), (0.0, -0.228, 0.608), rot=rot_x(ang), mat=mats["RejectBinRed"], collision=True)
    add_box(stage, f"{ng_root}/ChuteBack", (0.50, 0.015, chute_h), (0.0, 0.228, 0.608), rot=rot_x(-ang), mat=mats["RejectBinRed"], collision=True)
    add_box(stage, f"{ng_root}/ChuteLeft", (0.015, 0.44, chute_h), (-0.258, 0.0, 0.608), rot=rot_y(-ang), mat=mats["RejectBinRed"], collision=True)
    add_box(stage, f"{ng_root}/ChuteRight", (0.015, 0.44, chute_h), (0.258, 0.0, 0.608), rot=rot_y(ang), mat=mats["RejectBinRed"], collision=True)


def build_control_station(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    root = "/World/ControlStation"
    xf = UsdGeom.Xform.Define(stage, root)
    set_xform_trs(xf.GetPrim(), (-1.55, 1.05, 0.0))

    # Cabinet plinth & body (0.68 x 0.46 x 1.50)
    add_box(stage, f"{root}/Plinth", (0.66, 0.44, 0.08), (0.0, 0.0, 0.04), mat=mats["DarkSteel"], collision=True)
    add_box(stage, f"{root}/CabinetBody", (0.68, 0.46, 1.42), (0.0, 0.0, 0.79), mat=mats["CabinetBeigeGray"], collision=True)
    # Door seam
    add_box(stage, f"{root}/DoorSeam", (0.006, 0.008, 1.32), (0.0, -0.232, 0.79), mat=mats["DarkSteel"])

    # Tilted HMI panel bezel & glowing screen
    add_box(stage, f"{root}/HmiBezel", (0.36, 0.03, 0.25), (0.0, -0.245, 1.24), rot=rot_x(-12.0), mat=mats["SafetyBlack"])
    add_box(stage, f"{root}/HmiScreen", (0.31, 0.008, 0.20), (0.0, -0.262, 1.242), rot=rot_x(-12.0), mat=mats["ScreenDark"])

    # Emergency stop box (yellow collar + red mushroom button)
    add_box(stage, f"{root}/EStopBox", (0.085, 0.04, 0.085), (0.22, -0.25, 1.02), mat=mats["SafetyYellow"])
    add_cylinder(stage, f"{root}/EStopButton", radius=0.024, height=0.025, pos=(0.22, -0.28, 1.02), axis="Y", mat=mats["RejectBinRed"])

    # 3-tier Andon signal tower (Z = 1.50 to 2.05)
    add_cylinder(stage, f"{root}/AndonBase", radius=0.04, height=0.03, pos=(0.22, 0.0, 1.515), axis="Z", mat=mats["DarkSteel"])
    add_cylinder(stage, f"{root}/AndonPole", radius=0.015, height=0.30, pos=(0.22, 0.0, 1.68), axis="Z", mat=mats["AluminumFrame"])
    add_cylinder(stage, f"{root}/AndonGreen", radius=0.036, height=0.065, pos=(0.22, 0.0, 1.8625), axis="Z", mat=mats["LightGreenOn"])
    add_cylinder(stage, f"{root}/AndonAmber", radius=0.036, height=0.065, pos=(0.22, 0.0, 1.9275), axis="Z", mat=mats["LightAmberOff"])
    add_cylinder(stage, f"{root}/AndonRed", radius=0.036, height=0.065, pos=(0.22, 0.0, 1.9925), axis="Z", mat=mats["LightRedOff"])
    add_cylinder(stage, f"{root}/AndonCap", radius=0.038, height=0.025, pos=(0.22, 0.0, 2.0375), axis="Z", mat=mats["DarkSteel"])


def build_workpieces(stage: Usd.Stage, mats: dict[str, UsdShade.Material]) -> None:
    UsdGeom.Xform.Define(stage, "/World/Workpieces")

    specs = [
        ("Workpiece_Conveyor_01", (-0.35, -0.35, 0.801), mats["WorkpieceOK"]),
        ("Workpiece_Conveyor_02", (-0.90, -0.35, 0.801), mats["WorkpieceNG"]),
        ("Workpiece_Conveyor_03", (-1.45, -0.35, 0.801), mats["WorkpieceOK"]),
        ("Workpiece_Tray_01", (0.96, 0.50, 0.796), mats["WorkpieceOK"]),
        ("Workpiece_Tray_02", (1.12, 0.50, 0.796), mats["WorkpieceOK"]),
    ]

    for name, pos, mat in specs:
        wp_path = f"/World/Workpieces/{name}"
        wp = UsdGeom.Xform.Define(stage, wp_path)
        set_xform_trs(wp.GetPrim(), pos)
        UsdPhysics.RigidBodyAPI.Apply(wp.GetPrim())
        mass_api = UsdPhysics.MassAPI.Apply(wp.GetPrim())
        mass_api.CreateMassAttr().Set(0.35)

        # Base block 0.10 x 0.10 x 0.045, local bottom at Z = 0.0
        add_box(
            stage, f"{wp_path}/BaseBlock", (0.10, 0.10, 0.045), (0.0, 0.0, 0.0225),
            mat=mat, collision=True, phys_mat=mats["WorkpiecePhysicsMat"],
        )
        # Top machined boss r = 0.028, h = 0.018, resting on Z = 0.045
        add_cylinder(
            stage, f"{wp_path}/TopBoss", radius=0.028, height=0.018, pos=(0.0, 0.0, 0.054), axis="Z",
            mat=mats["AluminumFrame"], collision=True, phys_mat=mats["WorkpiecePhysicsMat"],
        )


def build_lighting(stage: Usd.Stage) -> None:
    UsdGeom.Xform.Define(stage, "/World/Lighting")

    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/DomeLight")
    dome.CreateIntensityAttr().Set(600.0)
    dome.CreateColorAttr().Set(Gf.Vec3f(0.92, 0.95, 1.0))

    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/KeyDistantLight")
    sun.CreateIntensityAttr().Set(2500.0)
    sun.CreateAngleAttr().Set(1.5)
    sun.CreateColorAttr().Set(Gf.Vec3f(1.0, 0.97, 0.92))
    # Rotate light to shine diagonally downward toward the cell
    set_xform_trs(sun.GetPrim(), (0.0, 0.0, 5.0), rot_z(35.0) * rot_x(42.0))

    for name, lx in [("OverheadPanelLeft", -0.95), ("OverheadPanelRight", 0.95)]:
        rect = UsdLux.RectLight.Define(stage, f"/World/Lighting/{name}")
        rect.CreateIntensityAttr().Set(1800.0)
        rect.CreateWidthAttr().Set(1.4)
        rect.CreateHeightAttr().Set(0.6)
        rect.CreateColorAttr().Set(Gf.Vec3f(0.98, 0.99, 1.0))
        # RectLight emits along local -Z, so identity rotation shines straight down
        set_xform_trs(rect.GetPrim(), (lx, 0.15, 3.2))


def create_lookat_camera(
    stage: Usd.Stage,
    path: str,
    eye: tuple[float, float, float],
    target: tuple[float, float, float],
    up: tuple[float, float, float] = (0.0, 0.0, 1.0),
    focal_length: float = 24.0,
) -> None:
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr().Set(float(focal_length))
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.05, 100.0))

    eye_v = Gf.Vec3d(*eye)
    target_v = Gf.Vec3d(*target)
    up_v = Gf.Vec3d(*up)

    view_mat = Gf.Matrix4d().SetLookAt(eye_v, target_v, up_v)
    world_mat = view_mat.GetInverse()

    # Verify forward direction (-Z in camera local space)
    cam_fwd = world_mat.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0)).GetNormalized()
    expected = (target_v - eye_v).GetNormalized()
    dot = float(cam_fwd * expected)
    if dot < 0.999:
        raise RuntimeError(f"Camera {path} orientation check failed: dot={dot:.6f}")

    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(world_mat)


def build_cameras(stage: Usd.Stage) -> None:
    UsdGeom.Xform.Define(stage, "/World/Cameras")
    create_lookat_camera(
        stage, "/World/Cameras/Camera_Hero",
        eye=(2.55, -2.75, 2.25), target=(0.15, 0.15, 0.82), up=(0.0, 0.0, 1.0), focal_length=24.0,
    )
    create_lookat_camera(
        stage, "/World/Cameras/Camera_Inspection",
        eye=(-0.15, -0.35, 1.30), target=(-0.15, -0.35, 0.80), up=(0.0, 1.0, 0.0), focal_length=20.0,
    )
    create_lookat_camera(
        stage, "/World/Cameras/Camera_RobotPickZone",
        eye=(1.45, -1.35, 1.55), target=(0.40, 0.05, 0.95), up=(0.0, 0.0, 1.0), focal_length=26.0,
    )


def build_scene(output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if output_path.exists():
        output_path.unlink()

    use_temp = False
    try:
        stage = Usd.Stage.CreateNew(str(output_path))
    except Exception as exc:
        print(f"Direct CreateNew failed ({exc}); falling back to ASCII temp file.")
        use_temp = True
        tmp_dir = Path(tempfile.mkdtemp(prefix="isaac_usd_"))
        tmp_path = tmp_dir / output_path.name
        stage = Usd.Stage.CreateNew(str(tmp_path))

    if stage is None:
        use_temp = True
        tmp_dir = Path(tempfile.mkdtemp(prefix="isaac_usd_"))
        tmp_path = tmp_dir / output_path.name
        stage = Usd.Stage.CreateNew(str(tmp_path))

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(600)
    stage.SetTimeCodesPerSecond(60.0)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    build_physics_scene(stage)
    mats = build_materials(stage)
    build_environment(stage, mats)
    build_conveyor(stage, mats)
    build_inspection_station(stage, mats)
    build_robot_cell(stage, mats)
    build_output_stations(stage, mats)
    build_control_station(stage, mats)
    build_workpieces(stage, mats)
    build_lighting(stage)
    build_cameras(stage)

    stage.GetRootLayer().customLayerData = {"startupCamera": "/World/Cameras/Camera_Hero"}
    stage.GetRootLayer().Save()

    if use_temp:
        shutil.move(str(tmp_path), str(output_path))
        shutil.rmtree(str(tmp_dir), ignore_errors=True)

    print(f"Successfully generated: {output_path} ({output_path.stat().st_size} bytes)")


if __name__ == "__main__":
    script_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Build inspection_pick_place_cell.usd using OpenUSD + PhysxSchema.")
    parser.add_argument(
        "--output",
        type=Path,
        default=script_dir / "inspection_pick_place_cell.usd",
        help="Output USD file path.",
    )
    args = parser.parse_args()
    build_scene(args.output.resolve())
