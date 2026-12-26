"""Independent Isaac Sim Python controller for automated vision inspection & pick-and-place sorting.

Usage (Windows):
    .\\run.bat
    .\\run.bat --headless --max-seconds 60

Usage (Linux):
    ./run.sh
    ./run.sh --headless --max-seconds 60
"""

from __future__ import annotations

import argparse
import math
import sys
import traceback
from pathlib import Path

from isaacsim import SimulationApp


def parse_args() -> argparse.Namespace:
    default_usd = Path(__file__).resolve().parent / "inspection_pick_place_cell.usd"
    parser = argparse.ArgumentParser(description="Run automated pick-and-place sorting in Isaac Sim.")
    parser.add_argument("--usd", type=Path, default=default_usd, help="Path to the USD scene file.")
    parser.add_argument(
        "--camera",
        choices=("Camera_Hero", "Camera_Inspection", "Camera_RobotPickZone"),
        default="Camera_Hero",
        help="Initial viewport camera in GUI mode.",
    )
    parser.add_argument("--headless", action="store_true", help="Run without GUI and exit after verification.")
    parser.add_argument("--max-seconds", type=float, default=60.0, help="Safety timeout in simulated seconds (headless).")
    return parser.parse_args()


# ---------------------------------------------------------------------------
# Analytical 6-DOF IK matching build_process_cell_usd.py geometry
# ---------------------------------------------------------------------------

ROBOT_BASE_X = 0.38
ROBOT_BASE_Y = 0.42
SHOULDER_Z = 0.92
L1 = 0.44
L2 = 0.40
D_R_WRIST = 0.085
D_Z_GRASP = 0.258  # vertical distance from wrist_1 origin to finger pad center
THETA1_ZERO_DEG = 25.0
THETA2_ZERO_DEG = 112.0

FINGER_OPEN_OFFSET = 0.036   # left=-0.036, right=+0.036 -> 0.126m gap for 0.100m workpiece
FINGER_CLOSE_OFFSET = 0.023  # left=-0.023, right=+0.023 -> exact 0.100m flush jaw gap
CONVEYOR_SPEED = 0.24

PICK_Z = 0.836  # jaw bottom at Z=0.805 (5mm above belt Z=0.800), pad grips entire BaseBlock [0.800, 0.845]
OK_RELEASE_Z = 0.868  # jaw bottom at Z=0.837 (7mm above tray divider top Z=0.830)
NG_RELEASE_Z = 0.820

OK_SLOTS = [
    (0.956, 0.336),
    (1.120, 0.336),
]
NG_BIN_XY = (-0.380, 0.480)
HOVER_READY_XYZ = (0.42, -0.25, 0.96)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def solve_ik(tx: float, ty: float, tz: float) -> list[float]:
    """Compute [q1, q2, q3, q4, q5, q6] in degrees (relative to USD zero pose) for elbow-up vertical grasp."""
    dx = tx - ROBOT_BASE_X
    dy = ty - ROBOT_BASE_Y
    q1 = math.degrees(math.atan2(dx, -dy))

    r_total = math.hypot(dx, dy)
    r_w = r_total - D_R_WRIST
    z_w = (tz + D_Z_GRASP) - SHOULDER_Z
    d = math.hypot(r_w, z_w)

    if not (0.06 <= d <= 0.835):
        raise ValueError(f"Target ({tx:.3f}, {ty:.3f}, {tz:.3f}) out of arm reach: d={d:.4f}m")

    phi = math.atan2(r_w, z_w)
    cos_gamma = _clamp((L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d), -1.0, 1.0)
    cos_beta = _clamp((L1 * L1 + L2 * L2 - d * d) / (2.0 * L1 * L2), -1.0, 1.0)
    gamma = math.acos(cos_gamma)
    beta = math.acos(cos_beta)

    alpha1 = phi - gamma
    alpha2 = alpha1 + (math.pi - beta)

    q2 = math.degrees(alpha1) - THETA1_ZERO_DEG
    q3 = (math.degrees(alpha2) - THETA2_ZERO_DEG) - q2
    q4 = -(q2 + q3)
    q5 = 0.0
    # Orient parallel jaws along world +/-Y to clear StopperGate at X=0.50 and trailing workpieces.
    q6 = ((-q1 + 90.0 + 90.0) % 180.0) - 90.0
    return [q1, q2, q3, q4, q5, q6]


def cosine_ease(t: float) -> float:
    t = _clamp(t, 0.0, 1.0)
    return 0.5 * (1.0 - math.cos(math.pi * t))


def main() -> int:
    args = parse_args()
    usd_file = args.usd.resolve()
    if not usd_file.is_file():
        print(f"ERROR: USD scene not found: {usd_file}")
        print("Generate it first with: python .\\build_process_cell_usd.py")
        return 2

    simulation_app = SimulationApp({"headless": args.headless})

    import omni.timeline
    import omni.usd
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade

    def quatd_to_quatf(q: Gf.Quatd) -> Gf.Quatf:
        im = q.GetImaginary()
        return Gf.Quatf(float(q.GetReal()), Gf.Vec3f(float(im[0]), float(im[1]), float(im[2])))

    def decompose_mat(m: Gf.Matrix4d) -> tuple[Gf.Vec3d, Gf.Quatd]:
        return m.ExtractTranslation(), m.ExtractRotation().GetQuat()

    def get_world_mat(stage, prim_path: str) -> Gf.Matrix4d:
        xc = UsdGeom.XformCache()
        prim = stage.GetPrimAtPath(prim_path)
        return xc.GetLocalToWorldTransform(prim)

    def get_world_pos(stage, prim_path: str) -> tuple[float, float, float]:
        t = get_world_mat(stage, prim_path).ExtractTranslation()
        return float(t[0]), float(t[1]), float(t[2])

    usd_path = str(usd_file)
    ctx = omni.usd.get_context()
    if not ctx.open_stage(usd_path):
        print(f"ERROR: Failed to open USD stage: {usd_path}")
        simulation_app.close()
        return 2

    for _ in range(10):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        print("ERROR: Stage is None after open_stage.")
        simulation_app.close()
        return 3

    if not args.headless:
        try:
            from omni.kit.viewport.utility import get_active_viewport

            vp = get_active_viewport()
            if vp is not None:
                vp.camera_path = f"/World/Cameras/{args.camera}"
        except Exception as exc:
            print(f"Warning: Could not switch viewport camera: {exc}")

    # Cache drives
    joints_root = "/World/RobotCell/RobotArm/Joints"
    arm_drives = []
    for idx in range(1, 7):
        prim = stage.GetPrimAtPath(f"{joints_root}/joint_{idx}")
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if idx <= 4:
            drive.GetStiffnessAttr().Set(8000.0)
            drive.GetDampingAttr().Set(800.0)
            drive.GetMaxForceAttr().Set(1500.0)
        else:
            drive.GetStiffnessAttr().Set(4000.0)
            drive.GetDampingAttr().Set(400.0)
        arm_drives.append(drive.GetTargetPositionAttr())

    fl_drive = UsdPhysics.DriveAPI.Get(
        stage.GetPrimAtPath(f"{joints_root}/finger_left_joint"), "linear"
    ).GetTargetPositionAttr()
    fr_drive = UsdPhysics.DriveAPI.Get(
        stage.GetPrimAtPath(f"{joints_root}/finger_right_joint"), "linear"
    ).GetTargetPositionAttr()

    # Prevent conveyor workpieces from sleeping when the belt pauses during picking,
    # and ensure each workpiece Xform has explicit translate + orient ops for kinematic carry.
    wp_xform_ops: dict[str, tuple[UsdGeom.XformOp, UsdGeom.XformOp]] = {}
    for wp_path in (
        "/World/Workpieces/Workpiece_Conveyor_01",
        "/World/Workpieces/Workpiece_Conveyor_02",
        "/World/Workpieces/Workpiece_Conveyor_03",
    ):
        wp_prim = stage.GetPrimAtPath(wp_path)
        px_rb = PhysxSchema.PhysxRigidBodyAPI.Apply(wp_prim)
        px_rb.CreateSleepThresholdAttr().Set(0.0)
        px_rb.CreateStabilizationThresholdAttr().Set(0.0)

        xf = UsdGeom.Xformable(wp_prim)
        init_pos = get_world_pos(stage, wp_path)
        xf.ClearXformOpOrder()
        t_op = xf.AddTranslateOp()
        t_op.Set(Gf.Vec3d(*init_pos))
        o_op = xf.AddOrientOp()
        o_op.Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
        wp_xform_ops[wp_path] = (t_op, o_op)

    belt_surf_attr = PhysxSchema.PhysxSurfaceVelocityAPI.Get(
        stage, Sdf.Path("/World/Conveyor/BeltSurface")
    ).GetSurfaceVelocityAttr()

    # Materials for inspection status feedback
    mat_green = UsdShade.Material.Get(stage, "/World/Looks/LightGreenOn")
    mat_amber_off = UsdShade.Material.Get(stage, "/World/Looks/LightAmberOff")
    mat_amber_on = UsdShade.Material.Define(stage, "/World/Looks/LightAmberOn")
    if not mat_amber_on.GetPrim().GetChildren():
        sh = UsdShade.Shader.Define(stage, "/World/Looks/LightAmberOn/PreviewSurface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.0, 0.55, 0.05))
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.0, 0.45, 0.04))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.2)
        mat_amber_on.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))

    strip_prim = stage.GetPrimAtPath("/World/InspectionStation/StatusStrip")
    andon_green_prim = stage.GetPrimAtPath("/World/ControlStation/AndonGreen")
    andon_amber_prim = stage.GetPrimAtPath("/World/ControlStation/AndonAmber")
    gripper_path = "/World/RobotCell/RobotArm/gripper_base"
    carried: tuple[str, Gf.Matrix4d] | None = None

    def set_arm_targets(q_deg: list[float]) -> None:
        for attr, val in zip(arm_drives, q_deg):
            attr.Set(float(val))

    def set_gripper_open(opening: float) -> None:
        fl_drive.Set(float(-opening))
        fr_drive.Set(float(+opening))

    def set_conveyor_speed(speed_mps: float) -> None:
        belt_surf_attr.Set(Gf.Vec3f(float(speed_mps), 0.0, 0.0))

    def set_inspection_indicator(status: str) -> None:
        if status == "NG":
            UsdShade.MaterialBindingAPI.Apply(strip_prim).Bind(mat_amber_on)
            UsdShade.MaterialBindingAPI.Apply(andon_amber_prim).Bind(mat_amber_on)
            UsdShade.MaterialBindingAPI.Apply(andon_green_prim).Bind(mat_amber_off)
        else:
            UsdShade.MaterialBindingAPI.Apply(strip_prim).Bind(mat_green)
            UsdShade.MaterialBindingAPI.Apply(andon_green_prim).Bind(mat_green)
            UsdShade.MaterialBindingAPI.Apply(andon_amber_prim).Bind(mat_amber_off)

    def detect_workpiece_grade(wp_path: str) -> str:
        base_block = stage.GetPrimAtPath(f"{wp_path}/BaseBlock")
        if base_block.IsValid():
            rel = UsdShade.MaterialBindingAPI(base_block).GetDirectBindingRel()
            if rel:
                for tgt in rel.GetTargets():
                    if "NG" in tgt.name:
                        return "NG"
        return "OK"

    def set_wp_collision(wp_path: str, enabled: bool) -> None:
        for child in ("BaseBlock", "TopBoss"):
            prim = stage.GetPrimAtPath(f"{wp_path}/{child}")
            if prim.IsValid():
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(bool(enabled))

    def attach_workpiece(wp_path: str) -> None:
        nonlocal carried
        m_gripper = get_world_mat(stage, gripper_path)
        m_wp = get_world_mat(stage, wp_path)
        m_rel = m_wp * m_gripper.GetInverse()
        set_wp_collision(wp_path, False)
        rb = UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(wp_path))
        rb.CreateKinematicEnabledAttr().Set(True)
        carried = (wp_path, m_rel)

    def detach_workpiece() -> None:
        nonlocal carried
        if carried is not None:
            wp_path = carried[0]
            carried = None
            rb = UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(wp_path))
            rb.CreateKinematicEnabledAttr().Set(False)
            rb.CreateVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
            rb.CreateAngularVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
            set_wp_collision(wp_path, True)

    stage.SetEndTimeCode(100000)
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(10000.0)
    timeline.set_looping(False)
    workpieces = [
        "/World/Workpieces/Workpiece_Conveyor_01",
        "/World/Workpieces/Workpiece_Conveyor_02",
        "/World/Workpieces/Workpiece_Conveyor_03",
    ]
    tray_untouched = [
        "/World/Workpieces/Workpiece_Tray_01",
        "/World/Workpieces/Workpiece_Tray_02",
    ]

    sim_steps = 0

    def step_sim(count: int = 1) -> None:
        nonlocal sim_steps
        for _ in range(count):
            if not simulation_app.is_running():
                return
            if carried is not None:
                c_path, m_rel = carried
                m_target = m_rel * get_world_mat(stage, gripper_path)
                pos, rot = decompose_mat(m_target)
                t_op, o_op = wp_xform_ops[c_path]
                t_op.Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
                o_op.Set(quatd_to_quatf(rot))
            simulation_app.update()
            sim_steps += 1
            if args.headless and (sim_steps / 60.0) > args.max_seconds:
                raise TimeoutError(f"Exceeded max_seconds={args.max_seconds} (steps={sim_steps})")

    # Record initial undisturbed tray positions
    tray_init = {p: get_world_pos(stage, p) for p in tray_untouched}

    current_q = [0.0] * 6
    set_arm_targets(current_q)
    set_gripper_open(FINGER_OPEN_OFFSET)
    set_conveyor_speed(CONVEYOR_SPEED)
    set_inspection_indicator("OK")

    def move_joints_smooth(target_q: list[float], duration_s: float) -> None:
        nonlocal current_q
        start_q = list(current_q)
        steps = max(1, int(round(duration_s * 60.0)))
        for i in range(1, steps + 1):
            s = cosine_ease(i / steps)
            q_cmd = [start_q[j] + (target_q[j] - start_q[j]) * s for j in range(6)]
            set_arm_targets(q_cmd)
            step_sim(1)
        current_q = list(target_q)

    def move_cartesian_smooth(tx: float, ty: float, tz: float, duration_s: float) -> None:
        target_q = solve_ik(tx, ty, tz)
        move_joints_smooth(target_q, duration_s)

    def wait_seconds(duration_s: float) -> None:
        steps = max(1, int(round(duration_s * 60.0)))
        step_sim(steps)

    def fmt_pos(p: tuple[float, float, float]) -> str:
        return f"({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})"

    try:
        print("Starting automated vision inspection & pick-and-place cell...", flush=True)
        timeline.play()
        step_sim(5)

        # Pre-position arm to hover ready pose while first workpiece travels
        hover_q = solve_ik(*HOVER_READY_XYZ)
        move_joints_smooth(hover_q, 0.9)

        ok_idx = 0
        inspected: dict[str, str] = {}

        for wp_path in workpieces:
            wp_name = wp_path.split("/")[-1]
            set_conveyor_speed(CONVEYOR_SPEED)
            set_gripper_open(FINGER_OPEN_OFFSET)

            # Wait until workpiece arrives at the stopper gate
            prev_x = get_world_pos(stage, wp_path)[0]
            stopped_frames = 0
            wait_frames = 0
            while True:
                if not simulation_app.is_running():
                    simulation_app.close()
                    return 0

                step_sim(1)
                wait_frames += 1
                wx, wy, wz = get_world_pos(stage, wp_path)
                vx = abs(wx - prev_x) * 60.0
                prev_x = wx

                if wp_path not in inspected and wx >= -0.20:
                    grade = detect_workpiece_grade(wp_path)
                    inspected[wp_path] = grade
                    set_inspection_indicator(grade)
                    print(f"[INSPECTION] {wp_name} -> {grade} (x={wx:+.3f})", flush=True)

                if wait_frames % 120 == 0:
                    print(f"[WAITING]    {wp_name} at ({wx:+.3f}, {wy:+.3f}, {wz:+.3f}) vx={vx:.3f} step={sim_steps}", flush=True)

                if wx >= 0.415 and vx < 0.03:
                    stopped_frames += 1
                    if stopped_frames >= 15:  # 0.25s settled against stopper
                        break
                else:
                    stopped_frames = 0

            grade = inspected.get(wp_path, detect_workpiece_grade(wp_path))
            print(f"[ARRIVED]    {wp_name} at ({wx:+.3f}, {wy:+.3f}, {wz:+.3f}) grade={grade}", flush=True)

            # Pause belt briefly during pick so trailing workpieces do not bump the target
            set_conveyor_speed(0.0)
            wait_seconds(0.15)
            wx, wy, wz = get_world_pos(stage, wp_path)

            # Pick sequence
            move_cartesian_smooth(wx, wy, 0.96, 0.9)
            move_cartesian_smooth(wx, wy, PICK_Z, 0.6)
            set_gripper_open(FINGER_CLOSE_OFFSET)
            wait_seconds(0.35)
            attach_workpiece(wp_path)
            step_sim(2)
            print(
                f"[GRASPED]    {wp_name} grp={fmt_pos(get_world_pos(stage, gripper_path))} "
                f"wp={fmt_pos(get_world_pos(stage, wp_path))}",
                flush=True,
            )

            move_cartesian_smooth(wx, wy, 1.00, 0.6)
            print(
                f"[LIFTED]     {wp_name} grp={fmt_pos(get_world_pos(stage, gripper_path))} "
                f"wp={fmt_pos(get_world_pos(stage, wp_path))}",
                flush=True,
            )

            # Resume conveyor so trailing workpieces advance smoothly while the robot places
            set_conveyor_speed(CONVEYOR_SPEED)

            # Place sequence
            if grade == "OK":
                slot_x, slot_y = OK_SLOTS[ok_idx]
                ok_idx += 1
                move_cartesian_smooth(slot_x, slot_y, 0.98, 1.3)
                move_cartesian_smooth(slot_x, slot_y, OK_RELEASE_Z, 0.6)
                print(
                    f"[PLACE OK]   {wp_name} -> Tray Slot ({slot_x:+.3f}, {slot_y:+.3f}) "
                    f"grp={fmt_pos(get_world_pos(stage, gripper_path))} "
                    f"wp={fmt_pos(get_world_pos(stage, wp_path))}",
                    flush=True,
                )
            else:
                bx, by = NG_BIN_XY
                # Tuck arm radially inside the InspectionStation gantry radius (R=0.715m at (-0.15, -0.06))
                # before swinging to q1=-94.5 deg so the carried workpiece clears ColumnBack cleanly.
                move_cartesian_smooth(0.41, 0.02, 1.06, 0.6)
                move_cartesian_smooth(-0.02, 0.45, 1.06, 0.9)
                move_cartesian_smooth(bx, by, 0.96, 0.6)
                move_cartesian_smooth(bx, by, NG_RELEASE_Z, 0.5)
                print(
                    f"[PLACE NG]   {wp_name} -> Reject Bin ({bx:+.3f}, {by:+.3f}) "
                    f"grp={fmt_pos(get_world_pos(stage, gripper_path))} "
                    f"wp={fmt_pos(get_world_pos(stage, wp_path))}",
                    flush=True,
                )

            detach_workpiece()
            set_gripper_open(FINGER_OPEN_OFFSET)
            wait_seconds(0.45)

            if grade == "OK":
                move_cartesian_smooth(slot_x, slot_y, 0.98, 0.5)
            else:
                move_cartesian_smooth(NG_BIN_XY[0], NG_BIN_XY[1], 0.98, 0.5)
                move_cartesian_smooth(-0.02, 0.45, 1.06, 0.6)
                move_cartesian_smooth(0.41, 0.02, 1.06, 0.8)

            move_cartesian_smooth(*HOVER_READY_XYZ, 0.9)

        # All done: stop conveyor, return home, let parts settle
        set_conveyor_speed(0.0)
        set_inspection_indicator("OK")
        move_joints_smooth([0.0] * 6, 1.1)
        wait_seconds(1.0)

        print("\nFINAL WORKPIECE POSITIONS:", flush=True)
        all_wps = workpieces + tray_untouched
        finals = {}
        for p in all_wps:
            pos = get_world_pos(stage, p)
            finals[p] = pos
            print(f"  {p.split('/')[-1]:22s}: ({pos[0]:+.4f}, {pos[1]:+.4f}, {pos[2]:+.4f})", flush=True)

        errors: list[str] = []
        p1 = finals["/World/Workpieces/Workpiece_Conveyor_01"]
        if not (abs(p1[0] - OK_SLOTS[0][0]) < 0.04 and abs(p1[1] - OK_SLOTS[0][1]) < 0.04 and 0.79 <= p1[2] <= 0.81):
            errors.append(f"Workpiece_Conveyor_01 not in OK slot 1: {p1}")

        p2 = finals["/World/Workpieces/Workpiece_Conveyor_02"]
        if not (abs(p2[0] - NG_BIN_XY[0]) < 0.20 and abs(p2[1] - NG_BIN_XY[1]) < 0.18 and 0.01 <= p2[2] <= 0.10):
            errors.append(f"Workpiece_Conveyor_02 not in NG reject bin: {p2}")

        p3 = finals["/World/Workpieces/Workpiece_Conveyor_03"]
        if not (abs(p3[0] - OK_SLOTS[1][0]) < 0.04 and abs(p3[1] - OK_SLOTS[1][1]) < 0.04 and 0.79 <= p3[2] <= 0.81):
            errors.append(f"Workpiece_Conveyor_03 not in OK slot 2: {p3}")

        for tp in tray_untouched:
            p0, pf = tray_init[tp], finals[tp]
            dist = math.sqrt(sum((pf[i] - p0[i]) ** 2 for i in range(3)))
            if dist >= 0.02:
                errors.append(f"{tp.split('/')[-1]} moved {dist:.4f} >= 0.02m")

        if args.headless:
            timeline.stop()
            if errors:
                print("PICK-AND-PLACE VERIFICATION FAILED:", flush=True)
                for e in errors:
                    print("  -", e, flush=True)
                simulation_app.close()
                return 1
            print("PICK-AND-PLACE VERIFICATION PASSED", flush=True)
            simulation_app.close()
            return 0

        print("\nSorting complete! Close the Isaac Sim window to exit.", flush=True)
        while simulation_app.is_running():
            simulation_app.update()
        simulation_app.close()
        return 0
    except Exception:
        traceback.print_exc()
        try:
            timeline.stop()
        except Exception:
            pass
        simulation_app.close()
        return 1


if __name__ == "__main__":
    sys.exit(main())
