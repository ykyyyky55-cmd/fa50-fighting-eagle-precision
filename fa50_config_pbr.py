# -*- coding: utf-8 -*-
"""
KAI FA-50 파이팅 이글 (Fighting Eagle Block 10/20) 1:1 실측 제원 상수, 정밀 BMesh 지오메트리 빌더 및
4K 프로시저럴 리벳·패널라인 탄젠트 노멀맵 / ORM / 4종 공식 PBR 도색(ROKAF 제8전비 양산기, 블랙이글스 T-50B,
폴란드 공군 FA-50PL, KAI 골든이글 시제기) 생성 모듈.

실측 기준 치수 (좌표계: +X 좌현, -X 우현, -Y 기수 전방, +Y 노즐 후방, +Z 상방, 타이어 접지 Z = 0.0000 m):
  - 전장 (Length)   : 13.14 m (피토관 끝 Y = -6.74 m ~ 레이돔 끝 Y = -6.48 m ~ 미익/노즐 후단 Y = +6.40 m)
  - 전폭 (Wingspan) :  9.45 m (익단 AIM-9 발사 레일 포함 X = -4.725 .. +4.725 m, 순수 주익 익단 X = ±4.56 m)
  - 전고 (Height)   :  4.82 m (접지면 Z = 0.000 m ~ 단일 수직미익 상단 RWR 캡 Z = 4.82 m)
"""

import json
import math
import os
import bpy
import bmesh
import numpy as np
from mathutils import Vector, Matrix

TAU = math.pi * 2.0

# 기준 동체 수평선 높이 (랜딩기어 접지 Z=0.000m 기준 동체 추력축 높이)
Z_AXIS = 1.640

# 핵심 기하 스테이션 상수
Y_PITOT_TIP = -6.740
Y_RADOME_TIP = -6.480
Y_RADOME_BASE = -4.620
Y_COCKPIT_FWD = -4.380
Y_WINDSHIELD_BOW = -3.360
Y_CANOPY_AFT = -0.520
Y_INTAKE_LIP = -2.420
Y_LEX_START = -3.180
Y_WING_ROOT_LE = -0.520
Y_WING_ROOT_TE = +2.920
Y_WING_TIP_LE = +1.660
Y_WING_TIP_TE = +2.680
X_WING_ROOT = 1.180
X_WING_TIP = 4.560
X_RAIL_OUTER = 4.725
Y_NOZZLE_BASE = +5.480
Y_NOZZLE_EXIT = +6.360
Y_TAIL_BOOM_END = +6.400


def smoothstep_np(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0 + 1e-8), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def smoothstep_f(e0, e1, x):
    t = max(0.0, min(1.0, (x - e0) / (e1 - e0 + 1e-9)))
    return t * t * (3.0 - 2.0 * t)


class MeshPartBuilder:
    """커스텀 하드/스무스 엣지 및 자동 트라이플래너/박막 UV를 지원하는 정밀 메쉬 파트 빌더."""

    def __init__(self):
        self.v = []
        self.f = []
        self.fm = []
        self.f_uv = []

    def add_ring(self, pts):
        base = len(self.v)
        self.v.extend(Vector(p) for p in pts)
        return list(range(base, base + len(pts)))

    def bridge_rings(self, r1, r2, closed=True, mat_slot=0, flip=False):
        n = len(r1)
        lim = n if closed else n - 1
        for i in range(lim):
            j = (i + 1) % n
            q = (r1[i], r2[i], r2[j], r1[j]) if flip else (r1[i], r1[j], r2[j], r2[i])
            self.f.append(q)
            self.fm.append(mat_slot)
            self.f_uv.append(None)

    def cap_ring(self, ring, center_pt=None, mat_slot=0, flip=False):
        n = len(ring)
        if center_pt is None:
            center_pt = sum((self.v[i] for i in ring), Vector((0, 0, 0))) / max(n, 1)
        ci = len(self.v)
        self.v.append(Vector(center_pt))
        for i in range(n):
            j = (i + 1) % n
            tri = (ring[j], ring[i], ci) if flip else (ring[i], ring[j], ci)
            self.f.append(tri)
            self.fm.append(mat_slot)
            self.f_uv.append(None)

    def quad(self, p0, p1, p2, p3, mat_slot=0, uv_rect=None):
        b = len(self.v)
        self.v.extend((Vector(p0), Vector(p1), Vector(p2), Vector(p3)))
        self.f.append((b, b + 1, b + 2, b + 3))
        self.fm.append(mat_slot)
        if uv_rect is not None:
            u0, v0, u1, v1 = uv_rect
            self.f_uv.append([(u0, v0), (u1, v0), (u1, v1), (u0, v1)])
        else:
            self.f_uv.append(None)

    def box_oriented(self, center, ux, uy, uz, sx, sy, sz, mat_slot=0, top_uv=None):
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        c = Vector(center)
        ux_n, uy_n, uz_n = Vector(ux).normalized(), Vector(uy).normalized(), Vector(uz).normalized()
        pts = [
            c - ux_n * hx - uy_n * hy - uz_n * hz,
            c + ux_n * hx - uy_n * hy - uz_n * hz,
            c + ux_n * hx + uy_n * hy - uz_n * hz,
            c - ux_n * hx + uy_n * hy - uz_n * hz,
            c - ux_n * hx - uy_n * hy + uz_n * hz,
            c + ux_n * hx - uy_n * hy + uz_n * hz,
            c + ux_n * hx + uy_n * hy + uz_n * hz,
            c - ux_n * hx + uy_n * hy + uz_n * hz,
        ]
        b = len(self.v)
        self.v.extend(pts)
        quads = [
            ((b + 0, b + 3, b + 2, b + 1), False),
            ((b + 4, b + 5, b + 6, b + 7), True),
            ((b + 0, b + 1, b + 5, b + 4), False),
            ((b + 2, b + 3, b + 7, b + 6), False),
            ((b + 0, b + 4, b + 7, b + 3), False),
            ((b + 1, b + 2, b + 6, b + 5), False),
        ]
        for q, is_top in quads:
            self.f.append(q)
            self.fm.append(mat_slot)
            if is_top and top_uv is not None:
                u0, v0, u1, v1 = top_uv
                self.f_uv.append([(u0, v0), (u1, v0), (u1, v1), (u0, v1)])
            else:
                self.f_uv.append(None)

    def lathe(self, origin, axis, profile, n=24, mat_slot=0, cap0=True, cap1=True):
        ax = Vector(axis).normalized()
        ref = Vector((1, 0, 0)) if abs(ax.x) < 0.85 else Vector((0, 0, 1))
        u = ax.cross(ref).normalized()
        v = ax.cross(u).normalized()
        rings = []
        for d, rad in profile:
            c = Vector(origin) + ax * d
            r = max(float(rad), 1e-4)
            pts = [c + (u * math.cos(TAU * i / n) + v * math.sin(TAU * i / n)) * r for i in range(n)]
            rings.append(self.add_ring(pts))
        if cap0 and rings:
            self.cap_ring(rings[0], mat_slot=mat_slot, flip=True)
        for r1, r2 in zip(rings[:-1], rings[1:]):
            self.bridge_rings(r1, r2, closed=True, mat_slot=mat_slot)
        if cap1 and rings:
            self.cap_ring(rings[-1], mat_slot=mat_slot, flip=False)
        return rings

    def rod(self, p0, p1, r0, r1=None, n=12, mat_slot=0, caps=True):
        d = Vector(p1) - Vector(p0)
        if d.length < 1e-6:
            return
        self.lathe(p0, d, [(0.0, r0), (d.length, r0 if r1 is None else r1)], n=n, mat_slot=mat_slot, cap0=caps, cap1=caps)

    def airfoil_wing_segment(self, sections, n_chord=18, mat_slot=0, cap_in=True, cap_out=True, tc_ratio=0.044, camber=0.008):
        """(x, y_le, y_te, z_le, z_te) 단면 리스트를 NACA 64A 계열 박형 초음속 에어포일로 로프팅."""
        rings = []
        # 상면 TE -> LE -> 하면 TE 폐곡선 샘플링
        betas = [math.pi * i / n_chord for i in range(n_chord + 1)]
        xs_c = [0.5 * (1.0 + math.cos(b)) for b in betas]  # 1.0 (TE) -> 0.0 (LE)
        chord_prof = []
        for t in xs_c:
            # 상면 (TE -> LE)
            yt = 5.0 * tc_ratio * (0.2969 * math.sqrt(max(t, 0.0)) - 0.1260 * t - 0.3516 * t * t + 0.2843 * (t ** 3) - 0.1015 * (t ** 4))
            yc = camber * 4.0 * t * (1.0 - t)
            chord_prof.append((t, yc + yt))
        for t in reversed(xs_c[1:-1]):
            # 하면 (LE -> TE)
            yt = 5.0 * tc_ratio * (0.2969 * math.sqrt(max(t, 0.0)) - 0.1260 * t - 0.3516 * t * t + 0.2843 * (t ** 3) - 0.1015 * (t ** 4))
            yc = camber * 4.0 * t * (1.0 - t)
            chord_prof.append((t, yc - yt))

        for x_s, yle, yte, zle, zte in sections:
            chord = max(yte - yle, 0.02)
            pts = []
            for tc, z_off in chord_prof:
                y_p = yle + tc * chord
                z_p = zle + tc * (zte - zle) + z_off * chord
                pts.append(Vector((x_s, y_p, z_p)))
            rings.append(self.add_ring(pts))

        for idx in range(len(rings) - 1):
            x0 = sections[idx][0]
            x1 = sections[idx + 1][0]
            self.bridge_rings(rings[idx], rings[idx + 1], closed=True, mat_slot=mat_slot, flip=(x1 < x0))
        if cap_in and rings:
            self.cap_ring(rings[0], mat_slot=mat_slot, flip=(sections[-1][0] > sections[0][0]))
        if cap_out and rings:
            self.cap_ring(rings[-1], mat_slot=mat_slot, flip=(sections[-1][0] < sections[0][0]))

    def to_object(self, name, materials, pivot_origin=(0.0, 0.0, 0.0), pivot_axis=None, uv_mode="airframe", sharp_deg=38.0, recalc_normals=True):
        """월드 정점으로 구축된 지오메트리를 지정 피벗(로컬 X 회전축 정렬 지원) 메쉬 오브젝트로 변환."""
        origin = Vector(pivot_origin)
        if pivot_axis is not None:
            ax = Vector(pivot_axis).normalized()
            rot_m = ax.to_track_quat('X', 'Z').to_matrix()
            mw = Matrix.Translation(origin) @ rot_m.to_4x4()
        else:
            mw = Matrix.Translation(origin)
        mw_inv = mw.inverted()
        m3_w = mw.to_3x3().normalized()

        verts_local = [tuple(mw_inv @ p) for p in self.v]
        me = bpy.data.meshes.new(name)
        me.from_pydata(verts_local, [], self.f)
        for m in materials:
            me.materials.append(m)
        for pi, poly in enumerate(me.polygons):
            poly.material_index = min(self.fm[pi], max(0, len(materials) - 1))
            poly.use_smooth = True

        bm = bmesh.new()
        bm.from_mesh(me)
        bm.faces.ensure_lookup_table()
        if recalc_normals:
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        ang_lim = math.radians(sharp_deg)
        for e in bm.edges:
            if len(e.link_faces) == 2:
                if e.link_faces[0].normal.angle(e.link_faces[1].normal, 0.0) > ang_lim:
                    e.smooth = False
        bm.to_mesh(me)
        bm.free()

        uvl = me.uv_layers.new(name="UVMap")
        for pi, poly in enumerate(me.polygons):
            custom = self.f_uv[pi]
            if custom is not None:
                for k, li in enumerate(poly.loop_indices):
                    uvl.data[li].uv = custom[k % len(custom)]
            elif uv_mode == "airframe":
                # 100% 무중첩(Zero-Overlap) 단사 투영 항공기 UV 아틀라스:
                #   [1A 상부] 동체·레이돔 상반부(LEX·도살스파인): U ∈ [0.02..0.74], V ∈ [0.205..0.360] (X 단사 투영)
                #   [1A 하부] 동체·레이돔 하반부(벨리·나셀):     U ∈ [0.02..0.74], V ∈ [0.020..0.190] (하향 단조 각도 투영)
                #   [1B 외장] 캐노피프레임·기관포해치·인테이크카울: U ∈ [0.02..0.74], V ∈ [0.375..0.490] (전용 독립 슬라이스)
                #   [2/3] 주익·수평미익 상면/하면:               U ∈ [0.02..0.74], V ∈ [0.76..0.98] / [0.52..0.74]
                #   [4] 수직미익·방향타 좌/우면:                 U ∈ [0.76..0.99], V ∈ [0.76..0.98] / [0.52..0.74]
                #   [5] 파일런·익단레일·탱크·기어도어·브레이크:   U ∈ [0.76..0.99], V ∈ [0.03..0.48]
                wn = (m3_w @ poly.normal).normalized()
                pts_w = [mw @ me.vertices[me.loops[li].vertex_index].co for li in poly.loop_indices]
                cx = sum(p.x for p in pts_w) / len(pts_w)
                cy = sum(p.y for p in pts_w) / len(pts_w)
                cz = sum(p.z for p in pts_w) / len(pts_w)
                is_aux_part = name.startswith(("Pylon_", "Rail_", "Tank_", "GearDoor_", "SpeedBrake_", "Arresting_", "Refuel_"))
                is_vfin = (not is_aux_part) and ((name == "Rudder") or ((cz > 2.05) and (cy > 1.55) and (abs(cx) < 0.36)))
                is_planar_wing = (not is_aux_part) and (not is_vfin) and (
                    name.startswith(("LEFlap_", "Flaperon_", "Stabilator_"))
                    or (abs(cx) > 1.182)
                    or ((cy > 3.90) and (abs(cx) > 0.455) and (abs(wn.z) > 0.35))
                )
                is_frame_panel = name in ("Canopy_Frame", "Windshield_Frame")
                is_gun_door = (name == "Gun_Bay_Door")
                is_intake_cowl = (name == "FA50_Airframe" and poly.material_index == 3)
                is_upper_fus = (cz >= Z_AXIS + 0.14) or ((wn.z >= -0.02) and (cz >= Z_AXIS + 0.04))
                fin_left = (wn.x >= 0.0) if abs(wn.x) > 0.05 else (cx >= 0.0)
                for li, pw in zip(poly.loop_indices, pts_w):
                    if is_aux_part:
                        u_a = 0.76 + 0.22 * max(0.0, min(1.0, (pw.y + 5.00) / 11.50))
                        v_a = 0.04 + 0.43 * max(0.0, min(1.0, (pw.x + 4.80) / 9.60))
                        uvl.data[li].uv = (u_a, v_a)
                    elif is_vfin:
                        u_fin = 0.76 + 0.22 * max(0.0, min(1.0, (pw.y - 1.60) / 4.50))
                        t_fz = max(0.0, min(1.0, (pw.z - 2.12) / 2.72))
                        v_fin = (0.76 + 0.22 * t_fz) if fin_left else (0.52 + 0.22 * t_fz)
                        uvl.data[li].uv = (u_fin, v_fin)
                    elif is_planar_wing:
                        u_w = 0.02 + 0.72 * max(0.0, min(1.0, (pw.y + 1.20) / 7.80))
                        t_wx = max(0.0, min(1.0, (pw.x + 4.80) / 9.60))
                        v_w = (0.76 + 0.22 * t_wx) if wn.z >= 0.0 else (0.52 + 0.22 * t_wx)
                        uvl.data[li].uv = (u_w, v_w)
                    elif is_frame_panel:
                        u_fr = 0.02 + 0.33 * max(0.0, min(1.0, (pw.y + 4.45) / 4.05))
                        v_fr = 0.375 + 0.115 * max(0.0, min(1.0, (pw.x + 0.50) / 1.00))
                        uvl.data[li].uv = (u_fr, v_fr)
                    elif is_gun_door:
                        u_gd = 0.37 + 0.14 * max(0.0, min(1.0, (pw.y + 2.20) / 1.30))
                        v_gd = 0.375 + 0.115 * max(0.0, min(1.0, (pw.x - 0.18) / 0.65))
                        uvl.data[li].uv = (u_gd, v_gd)
                    elif is_intake_cowl:
                        u_ic = 0.53 + 0.21 * max(0.0, min(1.0, (pw.y + 2.55) / 1.15))
                        t_ic = max(0.0, min(1.0, (pw.z - (Z_AXIS - 0.42)) / 0.58))
                        v_ic = (0.436 + 0.054 * t_ic) if (cx >= 0.0) else (0.375 + 0.054 * t_ic)
                        uvl.data[li].uv = (u_ic, v_ic)
                    elif is_upper_fus:
                        u_f = 0.02 + 0.72 * max(0.0, min(1.0, (pw.y + 6.80) / 13.40))
                        v_f = 0.205 + 0.155 * max(0.0, min(1.0, (pw.x + 1.24) / 2.48))
                        uvl.data[li].uv = (u_f, v_f)
                    else:
                        u_f = 0.02 + 0.72 * max(0.0, min(1.0, (pw.y + 6.80) / 13.40))
                        dz_b = max(0.03, (Z_AXIS + 0.20) - pw.z)
                        ang_b = math.atan2(pw.x, dz_b)  # -pi/2 (우측 LEX 하면) -> 0 (벨리 중앙) -> +pi/2 (좌측 LEX 하면)
                        v_f = 0.105 + 0.082 * max(-1.0, min(1.0, ang_b / (0.52 * math.pi)))
                        uvl.data[li].uv = (u_f, v_f)
            else:
                # 금속/기계 부품 박스 트라이플래너 UV
                wn = (m3_w @ poly.normal).normalized()
                for li in poly.loop_indices:
                    pw = mw @ me.vertices[me.loops[li].vertex_index].co
                    if abs(wn.z) > 0.65:
                        uvl.data[li].uv = ((pw.x * 0.45) % 1.0, (pw.y * 0.45) % 1.0)
                    elif abs(wn.x) > 0.65:
                        uvl.data[li].uv = ((pw.y * 0.45) % 1.0, (pw.z * 0.45) % 1.0)
                    else:
                        uvl.data[li].uv = ((pw.x * 0.45) % 1.0, (pw.z * 0.45) % 1.0)

        me.update()
        ob = bpy.data.objects.new(name, me)
        ob.matrix_world = mw
        bpy.context.scene.collection.objects.link(ob)
        return ob


def _save_packed_image(img_name, filepath, rgba_arr, colorspace="sRGB"):
    H, W, _ = rgba_arr.shape
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    old = bpy.data.images.get(img_name)
    if old is not None:
        bpy.data.images.remove(old)
    im = bpy.data.images.new(img_name, width=W, height=H, alpha=True)
    im.colorspace_settings.name = colorspace
    im.pixels.foreach_set(np.clip(rgba_arr, 0.0, 1.0).astype(np.float32).ravel())
    im.update()
    im.filepath_raw = filepath
    im.file_format = 'PNG'
    im.save()
    im.colorspace_settings.name = colorspace
    im.pack()
    return im


def build_fa50_pbr_materials_and_liveries(tex_dir, lod="high"):
    """FA-50 외피용 4K/2K 리벳·패널라인 탄젠트 노멀맵 + ORM + 4종 공식 도색(ROKAF 양산기, 블랙이글스 T-50B,
    폴란드 FA-50PL, KAI 골든이글 시제기) PBR 텍스처 및 엔진/콕핏/유리 재질 세트를 일괄 생성."""
    import kf21_livery as LIV_FONT
    import kf21_liveries_all as LIV_ALL  # EXTRA_GLYPHS 등록 보장

    S = 4096 if lod == "high" else 2048
    os.makedirs(tex_dir, exist_ok=True)
    liv_dir = os.path.join(tex_dir, "liveries")
    os.makedirs(liv_dir, exist_ok=True)

    uu_1d = (np.arange(S, dtype=np.float32) + 0.5) / S
    vv_1d = (np.arange(S, dtype=np.float32) + 0.5) / S
    uu, vv = np.meshgrid(uu_1d, vv_1d)

    # 해석적 초기 좌표 (실제 3D 메쉬 빌드 완료 직후 bake_fa50_skin_textures_from_meshes()가 정확한 바리센트릭 3D 좌표로 2차 덮어쓰기!)
    in_fin = (uu >= 0.755) & (vv >= 0.505)
    in_wing_top = (~in_fin) & (vv >= 0.75)
    in_wing_bot = (~in_fin) & (vv >= 0.50) & (vv < 0.75)
    in_fus_cyl = (~in_fin) & (vv < 0.50)

    ang_cyl = ((vv - 0.255) / 0.215) * math.pi
    py = np.where(
        in_fin,
        1.60 + ((uu - 0.76) / 0.22) * 4.50,
        np.where(
            in_fus_cyl,
            ((uu - 0.02) / 0.72) * 13.40 - 6.80,
            ((uu - 0.02) / 0.72) * 7.80 - 1.20,
        ),
    )
    px = np.where(
        in_fin,
        np.where(vv >= 0.75, +0.06, -0.06),
        np.where(
            in_fus_cyl,
            np.sin(ang_cyl) * 0.62,
            np.where(
                in_wing_top,
                ((vv - 0.76) / 0.22) * 9.60 - 4.80,
                ((vv - 0.52) / 0.22) * 9.60 - 4.80,
            ),
        ),
    )
    pz = np.where(
        in_fin,
        np.where(vv >= 0.75, 2.18 + ((vv - 0.76) / 0.22) * 2.66, 2.18 + ((vv - 0.52) / 0.22) * 2.66),
        np.where(
            in_fus_cyl,
            Z_AXIS + np.cos(ang_cyl) * 0.48,
            np.where(in_wing_top, Z_AXIS + 0.14, Z_AXIS + 0.06),
        ),
    )
    is_top = (~in_fin) & (in_wing_top | (in_fus_cyl & (np.cos(ang_cyl) >= -0.12)))
    is_bot = (~in_fin) & (~is_top)
    ax = np.abs(px)
    fin_side = np.where(vv >= 0.75, 1.0, -1.0)

    # =========================================================================
    # 1. 수천 개 정밀 패널라인 · 점검 해치 · 리벳 점선 높이맵(Height) -> 탄젠트 노멀맵 & AO!
    # =========================================================================
    # 스테이션 패널 심 (전후 0.65m 간격 동체 프레임 + 좌우 0.55m 리브/스트링거 + 주익 사선 스파)
    seam_y = np.abs(((py + 6.8) / 0.62) - np.round((py + 6.8) / 0.62)) * 0.62
    seam_x = np.abs((ax / 0.54) - np.round(ax / 0.54)) * 0.54
    wing_spar = np.abs(((py - 0.62 * ax) / 0.58) - np.round((py - 0.62 * ax) / 0.58)) * 0.58
    in_wing_zone = (ax > 1.15) & (~in_fin)

    line_w = 0.0065 if lod == "high" else 0.010
    p_y = 1.0 - smoothstep_np(line_w * 0.4, line_w, seam_y)
    p_x = (1.0 - smoothstep_np(line_w * 0.4, line_w, seam_x)) * (~in_wing_zone).astype(np.float32)
    p_w = (1.0 - smoothstep_np(line_w * 0.4, line_w, wing_spar)) * in_wing_zone.astype(np.float32)
    panel_groove = np.maximum.reduce([p_y, p_x * 0.85, p_w * 0.90])

    # 패널라인 양옆 미세 리벳 도트 열 (간격 3.8cm)
    riv_phase_x = np.abs(((ax / 0.038) - np.round(ax / 0.038))) * 0.038
    riv_phase_y = np.abs(((py / 0.038) - np.round(py / 0.038))) * 0.038
    near_seam_y = np.abs(seam_y - 0.022)
    near_spar = np.abs(wing_spar - 0.022)
    riv_r = 0.0045 if lod == "high" else 0.007
    riv1 = 1.0 - smoothstep_np(riv_r * 0.5, riv_r, np.sqrt(near_seam_y ** 2 + riv_phase_x ** 2))
    riv2 = (1.0 - smoothstep_np(riv_r * 0.5, riv_r, np.sqrt(near_spar ** 2 + riv_phase_y ** 2))) * in_wing_zone.astype(np.float32)
    rivets = np.maximum(riv1, riv2)

    height_map = -0.32 * panel_groove - 0.22 * rivets
    # 중앙 차분 탄젠트 노멀맵 계산 (은은하고 사실적인 항공기 플러시 리벳·패널라인 강도)
    dh_du = np.roll(height_map, -1, axis=1) - np.roll(height_map, 1, axis=1)
    dh_dv = np.roll(height_map, -1, axis=0) - np.roll(height_map, 1, axis=0)
    strength = 0.85
    nx_t = -dh_du * strength
    ny_t = -dh_dv * strength
    nz_t = np.ones_like(nx_t)
    n_len = np.sqrt(nx_t * nx_t + ny_t * ny_t + nz_t * nz_t) + 1e-8
    nrm_rgba = np.ones((S, S, 4), dtype=np.float32)
    nrm_rgba[:, :, 0] = 0.5 + 0.5 * (nx_t / n_len)
    nrm_rgba[:, :, 1] = 0.5 + 0.5 * (ny_t / n_len)
    nrm_rgba[:, :, 2] = 0.5 + 0.5 * (nz_t / n_len)

    detail_ao = np.clip(1.0 - 0.065 * panel_groove - 0.045 * rivets, 0.88, 1.0)
    streak_w = 1.0 + 0.015 * np.sin(py * 3.2 + ax * 6.5) * np.cos(py * 9.1)

    orm_rgba = np.ones((S, S, 4), dtype=np.float32)
    orm_rgba[:, :, 0] = detail_ao
    orm_rgba[:, :, 1] = np.clip(0.44 + 0.04 * panel_groove, 0.32, 0.58)
    orm_rgba[:, :, 2] = 0.015

    im_nrm = _save_packed_image(f"FA50_Airframe_Normal_{S}", os.path.join(tex_dir, f"FA50_Airframe_Normal_{S}.png"), nrm_rgba, colorspace="Non-Color")
    im_orm = _save_packed_image(f"FA50_Airframe_ORM_{S}", os.path.join(tex_dir, f"FA50_Airframe_ORM_{S}.png"), orm_rgba, colorspace="Non-Color")

    # =========================================================================
    # 2. 4종 FA-50 공식 & 스페셜 도색 생성!
    # =========================================================================
    def _make_rokaf_fa50():
        # 대한민국 공군 제8전투비행단(원주) FA-50 양산기 표준 투톤 청회색 저시인성 위장 (13-001)
        c_lt = np.array([0.395, 0.418, 0.452], dtype=np.float32)  # FS 36375 Compass Ghost Gray
        c_dk = np.array([0.238, 0.262, 0.302], dtype=np.float32)  # FS 36270/36118 Tactical Blue-Gray
        c_rad = np.array([0.192, 0.205, 0.225], dtype=np.float32) # FA-50 다크 건쉽 레이돔
        st_dk = np.array([0.135, 0.148, 0.168], dtype=np.float32)
        st_lt = np.array([0.465, 0.485, 0.515], dtype=np.float32)

        wv = np.sin(py * 0.72 + ax * 0.95) + 0.55 * np.cos(py * 1.45 - px * 0.85)
        camo = smoothstep_np(-0.16, 0.16, wv) * is_top.astype(np.float32)
        rgb = c_lt[None, None, :] * (1.0 - camo[:, :, None]) + c_dk[None, None, :] * camo[:, :, None]

        # 기수 레이돔(y < -4.62m) 및 전방 방현 패널
        rad_m = smoothstep_np(-4.58, -4.64, py) * (~in_fin).astype(np.float32)
        rgb = rgb * (1.0 - rad_m[:, :, None]) + c_rad[None, None, :] * rad_m[:, :, None]

        # 주익 상·하면 저시인성 공군 태극 윙 라운델
        w_zone = (~in_fin) & (ax > 2.25) & (ax < 3.85) & (py > 0.75) & (py < 2.55)
        if np.any(w_zone):
            sgn_x = np.where(px[w_zone] >= 0.0, 1.0, -1.0)
            dm, lm = LIV_FONT._render_lowvis_rokaf_roundel(px[w_zone] - sgn_x * 3.05, -(py[w_zone] - 1.72), 0.18, aa_m=0.003)
            sub = rgb[w_zone]
            sub = sub * (1.0 - 0.80 * dm[:, None]) + st_dk[None, :] * (0.80 * dm[:, None])
            sub = sub * (1.0 - 0.65 * lm[:, None]) + st_lt[None, :] * (0.65 * lm[:, None])
            rgb[w_zone] = sub

        # 수직미익 마킹 (제8전투비행단 블랙이글스/파이팅이글 테일밴드 + 태극 라운델 + '대한민국 공군' + 'ROKAF 13-001')
        if np.any(in_fin):
            fy = py[in_fin]
            fz = pz[in_fin]
            fsd = fin_side[in_fin]
            f_camo = smoothstep_np(-0.05, 0.05, fy - (4.35 - 0.35 * (fz - 2.50)))
            f_rgb = c_lt[None, :] * (1.0 - f_camo[:, None]) + c_dk[None, :] * f_camo[:, None]

            # 상단 전술 체크/셰브론 테일밴드 (z = 4.46m)
            tb = 1.0 - smoothstep_np(0.055, 0.062, np.abs(fz - 4.46))
            f_rgb = f_rgb * (1.0 - 0.85 * tb[:, None]) + st_dk[None, :] * (0.85 * tb[:, None])

            # 중앙 라운델 (z = 3.86m, y = 4.45m)
            dm_f, lm_f = LIV_FONT._render_lowvis_rokaf_roundel((fy - 4.45) * fsd, fz - 3.86, 0.135, aa_m=0.003)
            f_rgb = f_rgb * (1.0 - 0.82 * dm_f[:, None]) + st_dk[None, :] * (0.82 * dm_f[:, None])
            f_rgb = f_rgb * (1.0 - 0.68 * lm_f[:, None]) + st_lt[None, :] * (0.68 * lm_f[:, None])

            kor_m = LIV_FONT._render_hangul_string((fy - 4.45) * fsd, fz - 3.52, "대한민국 공군", 0.11, 0.095, 0.020)
            rok_m = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.16, "ROKAF", 0.088, 0.068, 0.018)
            sn_m = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 2.90, "13-001", 0.21, 0.135, 0.026)
            for m_st in (kor_m, rok_m, sn_m):
                f_rgb = f_rgb * (1.0 - 0.84 * m_st[:, None]) + st_dk[None, :] * (0.84 * m_st[:, None])
            rgb[in_fin] = f_rgb

        out = np.ones((S, S, 4), dtype=np.float32)
        out[:, :, :3] = np.clip(rgb * (detail_ao * streak_w)[:, :, None], 0.0, 1.0)
        return out

    def _make_black_eagles_t50b():
        # 원조 T-50B / FA-50 블랙이글스 공식 도색 (세미글로스 블랙 + 상면 화이트 독수리 깃털 + 하면 초대형 황금독수리!)
        C_BLK = np.array([0.015, 0.016, 0.020], dtype=np.float32)
        C_WHT = np.array([0.89, 0.90, 0.92], dtype=np.float32)
        C_GLD = np.array([0.96, 0.52, 0.012], dtype=np.float32)
        rgb = np.broadcast_to(C_BLK, (S, S, 3)).copy()

        # [A] 상면 화이트&골드 스피어 & 주익 6갈래 순백 독수리 날개깃
        if np.any(is_top):
            xt, axt, yt = px[is_top], ax[is_top], py[is_top]
            ct = np.broadcast_to(C_BLK, (xt.shape[0], 3)).copy()
            # 기수~LEX 화이트·골드 스피어
            ch_x = np.where(yt < -2.6, 0.05 + 0.52 * np.clip((yt + 6.45) / 3.85, 0.0, 1.0), 0.57 + 0.65 * np.clip((yt + 2.6) / 2.3, 0.0, 1.0))
            taper = np.clip((-0.10 - yt) / 1.25, 0.0, 1.0)
            in_cy = smoothstep_np(-6.46, -6.32, yt) * (1.0 - smoothstep_np(-0.15, -0.05, yt))
            ws = (0.10 + 0.08 * np.clip((yt + 6.4) / 4.8, 0.0, 1.0)) * (taper ** 0.75)
            sp_w = (1.0 - smoothstep_np(np.maximum(ws - 0.012, 0.002), ws + 0.012, np.abs(axt - ch_x))) * in_cy * (ws > 0.005).astype(np.float32)
            sp_g = (1.0 - smoothstep_np(0.020, 0.028, np.abs(np.abs(axt - ch_x) - (ws + 0.032)))) * in_cy

            # 주익 상면 6갈래 화이트 독수리 날개깃
            dxw = axt - 0.85
            dyw = yt + 0.35
            rw = np.sqrt(dxw * dxw + dyw * dyw)
            aw = np.arctan2(dyw, np.maximum(dxw, 1e-4))
            yle_w = -0.52 + 0.645 * np.maximum(axt - 1.18, 0.0)
            mw_w = np.zeros_like(yt, dtype=np.float32)
            for fa, fmr in zip((0.26, 0.37, 0.48, 0.59, 0.70, 0.80), (3.65, 3.76, 3.68, 3.50, 3.25, 2.95)):
                tr = np.clip((rw - 0.95) / (fmr - 0.95), 0.0, 1.15)
                ahw = 0.038 * (1.0 - 0.68 * (np.clip(tr, 0.0, 1.0) ** 1.7))
                mw_w = np.maximum(mw_w, (1.0 - smoothstep_np(ahw - 0.005, ahw + 0.005, np.abs(aw - fa))) * smoothstep_np(1.18, 1.32, axt) * (1.0 - smoothstep_np(fmr - 0.04, fmr + 0.04, rw)) * smoothstep_np(yle_w + 0.12, yle_w + 0.16, yt))
            mw_g = (1.0 - smoothstep_np(0.038, 0.050, np.abs(yt - (yle_w + 0.09)))) * smoothstep_np(1.20, 1.30, axt) * (1.0 - smoothstep_np(4.45, 4.55, axt))

            # 등판 골드/화이트 스파인
            in_sp = smoothstep_np(-0.55, -0.40, yt) * (1.0 - smoothstep_np(3.80, 4.00, yt))
            spn_w = (1.0 - smoothstep_np(0.022, 0.030, axt)) * in_sp
            spn_g = (1.0 - smoothstep_np(0.015, 0.022, np.abs(axt - 0.072))) * in_sp

            wt = np.clip(np.maximum.reduce([sp_w, mw_w, spn_w]), 0.0, 1.0)
            gt = np.clip(np.maximum.reduce([sp_g, mw_g, spn_g]), 0.0, 1.0)
            ct = ct * (1.0 - wt[:, None]) + C_WHT[None, :] * wt[:, None]
            ct = ct * (1.0 - gt[:, None]) + C_GLD[None, :] * gt[:, None]

            # 주익 상면 풀컬러 태극 라운델
            wr = (axt > 2.45) & (axt < 3.75) & (yt > 1.05) & (yt < 2.45)
            if np.any(wr):
                sgn_x = np.where(xt[wr] >= 0.0, 1.0, -1.0)
                ra_m, ra_c = LIV_ALL._render_color_rokaf_roundel(xt[wr] - sgn_x * 3.12, -(yt[wr] - 1.82), 0.165, aa_m=0.003)
                ct[wr] = ct[wr] * (1.0 - ra_m[:, None]) + ra_c * ra_m[:, None]
            rgb[is_top] = ct

        # [B] 하면 초대형 황금독수리 (Golden Eagle Belly!)
        if np.any(is_bot):
            xb, axb, yb = px[is_bot], ax[is_bot], py[is_bot]
            cb = np.broadcast_to(C_BLK, (xb.shape[0], 3)).copy()
            # 독수리 머리 & 갈고리 부리
            m_hd = 1.0 - smoothstep_np(0.96, 1.03, np.sqrt((xb / 0.36) ** 2 + ((yb + 4.25) / 0.72) ** 2))
            tbk = np.clip((-4.65 - yb) / 0.95, 0.0, 1.0)
            wbk = 0.20 * (1.0 - 0.90 * (tbk ** 0.85))
            m_bk = (1.0 - smoothstep_np(wbk - 0.012, wbk + 0.012, np.abs(xb + 0.14 * (tbk ** 1.6)))) * smoothstep_np(-5.65, -5.55, yb) * (1.0 - smoothstep_np(-4.58, -4.50, yb))
            # 가슴 몸통
            thw = 0.30 + 0.52 * np.exp(-((yb - 0.45) / 2.15) ** 2)
            m_tr = (1.0 - smoothstep_np(thw - 0.02, thw + 0.02, axb)) * smoothstep_np(-3.85, -3.65, yb) * (1.0 - smoothstep_np(3.25, 3.45, yb))
            # 좌우 거대 황금 날개 & 7갈래 초풍절우
            y_wf = -0.45 + 0.645 * np.maximum(axb - 1.10, 0.0)
            m_inw = smoothstep_np(0.55, 0.62, axb) * (1.0 - smoothstep_np(2.35, 2.50, axb)) * smoothstep_np(y_wf - 0.02, y_wf + 0.02, yb) * (1.0 - smoothstep_np(2.72, 2.80, yb))
            dxf, dyf = axb - 0.70, yb + 0.25
            rf = np.sqrt(dxf * dxf + dyf * dyf)
            af = np.arctan2(dyf, np.maximum(dxf, 1e-4))
            m_pr = np.zeros_like(yb, dtype=np.float32)
            for fa, fmr in zip((0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80), (3.85, 3.96, 3.90, 3.75, 3.52, 3.25, 2.95)):
                tr = np.clip((rf - 1.15) / (fmr - 1.15), 0.0, 1.15)
                ahw = 0.044 * (1.0 - 0.74 * (np.clip(tr, 0.0, 1.0) ** 1.8))
                m_pr = np.maximum(m_pr, (1.0 - smoothstep_np(ahw - 0.005, ahw + 0.005, np.abs(af - fa))) * smoothstep_np(1.10, 1.25, rf) * (1.0 - smoothstep_np(fmr - 0.04, fmr + 0.04, rf)) * smoothstep_np(y_wf - 0.01, y_wf + 0.02, yb))
            # 부채꼴 황금 꼬리깃 (수평미익 하면 포함!)
            dyt = yb - 2.90
            rt = np.sqrt(axb * axb + np.maximum(dyt, 0.0) ** 2)
            at = np.arctan2(axb, np.maximum(dyt, 1e-4))
            m_tf = np.zeros_like(yb, dtype=np.float32)
            for ti, ta in enumerate((0.00, 0.14, 0.28, 0.42, 0.56)):
                tmr = 3.35 - ti * 0.10
                thw = 0.055 * (1.0 - 0.58 * (np.clip((rt - 0.4) / (tmr - 0.4), 0.0, 1.0) ** 2.0))
                m_tf = np.maximum(m_tf, (1.0 - smoothstep_np(thw - 0.005, thw + 0.005, np.abs(at - ta))) * smoothstep_np(3.05, 3.20, yb) * (1.0 - smoothstep_np(tmr - 0.04, tmr + 0.04, rt)))

            eg = np.clip(np.maximum.reduce([m_hd, m_bk, m_tr, m_inw, m_pr, m_tf]), 0.0, 1.0)
            cb = cb * (1.0 - eg[:, None]) + C_GLD[None, :] * eg[:, None]
            rgb[is_bot] = cb

        # [C] 수직미익: 제트 블랙 + 화이트/골드 비상 스트라이프 + 풀컬러 태극기 + 'BLACK EAGLES' + '1'
        if np.any(in_fin):
            fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
            cf = np.broadcast_to(C_BLK, (fy.shape[0], 3)).copy()
            diag = (fy - 4.75) + 0.55 * (fz - 3.10)
            mw1 = 1.0 - smoothstep_np(0.065, 0.080, np.abs(diag - 0.42))
            mg1 = 1.0 - smoothstep_np(0.036, 0.046, np.abs(diag - 0.26))
            cf = cf * (1.0 - mw1[:, None]) + C_WHT[None, :] * mw1[:, None]
            cf = cf * (1.0 - mg1[:, None]) + C_GLD[None, :] * mg1[:, None]

            fa_m, fa_c = LIV_ALL._render_taegukgi_flag((fy - 4.55) * fsd, fz - 4.24, 0.18, 0.12, aa_m=0.0025)
            cf = cf * (1.0 - fa_m[:, None]) + fa_c * fa_m[:, None]
            be_m = LIV_FONT._render_mil_stencil_string((fy - 4.50) * fsd, fz - 3.80, "BLACK EAGLES", 0.080, 0.052, 0.012, stroke_rel=0.082, stencil_slit=False)
            cf = cf * (1.0 - be_m[:, None]) + C_GLD[None, :] * be_m[:, None]
            n1_g = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.18, "1", 0.44, 0.26, 0.02, stroke_rel=0.115, stencil_slit=False)
            n1_w = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.18, "1", 0.44, 0.26, 0.02, stroke_rel=0.074, stencil_slit=False)
            cf = cf * (1.0 - n1_g[:, None]) + C_GLD[None, :] * n1_g[:, None]
            cf = cf * (1.0 - n1_w[:, None]) + C_WHT[None, :] * n1_w[:, None]
            rgb[in_fin] = cf

        ao_be = np.clip(0.35 + 0.65 * detail_ao, 0.80, 1.0)
        out = np.ones((S, S, 4), dtype=np.float32)
        out[:, :, :3] = np.clip(rgb * ao_be[:, :, None], 0.0, 1.0)
        return out

    def _make_poland_fa50pl():
        # 폴란드 공군 수출형 FA-50GF/PL 유럽 전술 투톤 그레이 위장 & 적·백 체커보드(Szachownica) 5001
        c_lt = np.array([0.415, 0.428, 0.442], dtype=np.float32)
        c_dk = np.array([0.248, 0.260, 0.278], dtype=np.float32)
        c_rad = np.array([0.310, 0.320, 0.335], dtype=np.float32)
        C_RED = np.array([0.70, 0.035, 0.045], dtype=np.float32)
        C_WHT = np.array([0.89, 0.90, 0.92], dtype=np.float32)
        st_dk = np.array([0.13, 0.14, 0.16], dtype=np.float32)

        wv = np.sin(py * 0.85 - ax * 1.05) + 0.5 * np.cos(py * 1.55 + px * 0.75)
        camo = smoothstep_np(-0.15, 0.15, wv)
        rgb = c_lt[None, None, :] * (1.0 - camo[:, :, None]) + c_dk[None, None, :] * camo[:, :, None]
        rad_m = smoothstep_np(-4.58, -4.64, py) * (~in_fin).astype(np.float32)
        rgb = rgb * (1.0 - rad_m[:, :, None]) + c_rad[None, None, :] * rad_m[:, :, None]

        # 폴란드 공군 적·백 4분할 체커보드(Szachownica) 헬퍼
        def _checker(tx, tz, hw):
            m = (1.0 - smoothstep_np(hw - 0.003, hw + 0.003, np.abs(tx))) * (1.0 - smoothstep_np(hw - 0.003, hw + 0.003, np.abs(tz)))
            in_core = (np.abs(tx) < hw * 0.82) & (np.abs(tz) < hw * 0.82)
            q_red = ((tx * tz >= 0.0) & in_core) | ((tx * tz < 0.0) & (~in_core))
            c = np.where(q_red[:, None], C_RED[None, :], C_WHT[None, :])
            return m, c

        if np.any(in_fin):
            fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
            f_rgb = rgb[in_fin].copy()
            cm, cc = _checker((fy - 4.50) * fsd, fz - 3.92, 0.145)
            f_rgb = f_rgb * (1.0 - cm[:, None]) + cc * cm[:, None]
            sn_m = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.05, "5001", 0.22, 0.14, 0.028)
            f_rgb = f_rgb * (1.0 - 0.85 * sn_m[:, None]) + st_dk[None, :] * (0.85 * sn_m[:, None])
            rgb[in_fin] = f_rgb

        out = np.ones((S, S, 4), dtype=np.float32)
        out[:, :, :3] = np.clip(rgb * (detail_ao * streak_w)[:, :, None], 0.0, 1.0)
        return out

    def _make_golden_eagle_proto():
        # KAI 골든이글 초도기 화이트 · 코발트블루 · 레드 · 골드 롤아웃 시제 도색 (001)
        C_WHT = np.array([0.84, 0.86, 0.89], dtype=np.float32)
        C_BLU = np.array([0.025, 0.14, 0.52], dtype=np.float32)
        C_RED = np.array([0.74, 0.04, 0.05], dtype=np.float32)
        C_GLD = np.array([0.92, 0.52, 0.02], dtype=np.float32)
        rgb = np.broadcast_to(C_WHT, (S, S, 3)).copy()

        # 차인~주익 앞전 블루 & 레드 리본 스트라이프
        yle_w = -0.52 + 0.645 * np.maximum(ax - 1.18, 0.0)
        b_band = (1.0 - smoothstep_np(0.16, 0.19, np.abs(py - (yle_w + 0.22)))) * (~in_fin).astype(np.float32) * (ax > 0.55).astype(np.float32)
        r_band = (1.0 - smoothstep_np(0.06, 0.08, np.abs(py - (yle_w + 0.48)))) * (~in_fin).astype(np.float32) * (ax > 0.55).astype(np.float32)
        rgb = rgb * (1.0 - b_band[:, :, None]) + C_BLU[None, None, :] * b_band[:, :, None]
        rgb = rgb * (1.0 - r_band[:, :, None]) + C_RED[None, None, :] * r_band[:, :, None]

        if np.any(in_fin):
            fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
            cf = np.broadcast_to(C_BLU, (fy.shape[0], 3)).copy()
            sw1 = 1.0 - smoothstep_np(0.09, 0.11, np.abs((fy - 4.35) - 0.55 * (fz - 3.30)))
            sw2 = 1.0 - smoothstep_np(0.05, 0.07, np.abs((fy - 4.58) - 0.55 * (fz - 3.30)))
            cf = cf * (1.0 - sw1[:, None]) + C_WHT[None, :] * sw1[:, None]
            cf = cf * (1.0 - sw2[:, None]) + C_GLD[None, :] * sw2[:, None]
            sn_m = LIV_FONT._render_mil_stencil_string((fy - 4.50) * fsd, fz - 2.95, "FA-50", 0.20, 0.13, 0.025, stencil_slit=False)
            cf = cf * (1.0 - sn_m[:, None]) + C_WHT[None, :] * sn_m[:, None]
            rgb[in_fin] = cf

        out = np.ones((S, S, 4), dtype=np.float32)
        out[:, :, :3] = np.clip(rgb * detail_ao[:, :, None], 0.0, 1.0)
        return out

    schemes = [
        ("rokaf_fa50", "대한민국 공군 제8전비 FA-50 양산기 (13-001 표준 저시인성)", _make_rokaf_fa50()),
        ("black_eagles_t50b", "ROKAF 특수비행팀 블랙이글스 (T-50B/FA-50 #1 황금독수리)", _make_black_eagles_t50b()),
        ("poland_fa50pl", "폴란드 공군 수출형 FA-50GF/PL (5001 체커보드 위장)", _make_poland_fa50pl()),
        ("golden_eagle_proto", "KAI FA-50 골든이글 롤아웃 시제기 도색", _make_golden_eagle_proto()),
    ]

    manifest = []
    im_default_base = None
    for idx_s, (sid, sdesc, s_rgba) in enumerate(schemes):
        out_p = os.path.join(liv_dir, f"FA50_Livery_{sid}_{S}.png")
        im_s = _save_packed_image(f"FA50_Livery_{sid}_{S}", out_p, s_rgba, colorspace="sRGB")
        if idx_s == 0:
            im_default_base = im_s
        else:
            # 기본 재질 외 보조 도색 이미지는 외부 PNG 저장 후 메모리 절약을 위해 언팩 가능하되 경로 유지
            pass
        manifest.append({"id": sid, "name": sdesc, "texture": os.path.basename(out_p)})

    with open(os.path.join(liv_dir, "fa50_livery_manifest.json"), "w", encoding="utf-8") as fp:
        json.dump(manifest, fp, ensure_ascii=False, indent=2)

    # 3. Blender Principled BSDF 재질 세트 생성
    def _make_pbr_mat(mname, base_col=(0.5, 0.5, 0.5, 1.0), metallic=0.0, roughness=0.45, alpha=1.0, emit_col=None, emit_str=0.0):
        m = bpy.data.materials.new(mname)
        m.use_nodes = True
        if alpha < 0.999:
            try:
                m.surface_render_method = 'BLENDED'
            except Exception:
                pass
        nt = m.node_tree
        bsdf = nt.nodes.get("Principled BSDF")
        bsdf.inputs["Base Color"].default_value = base_col
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Alpha"].default_value = alpha
        if emit_col is not None and "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = emit_col
            bsdf.inputs["Emission Strength"].default_value = emit_str
        return m

    mat_skin = _make_pbr_mat("FA50_Mat_Airframe_Skin", metallic=0.02, roughness=0.44)
    nt_s = mat_skin.node_tree
    bsdf_s = nt_s.nodes.get("Principled BSDF")
    nd_bc = nt_s.nodes.new("ShaderNodeTexImage")
    nd_bc.image = im_default_base
    nt_s.links.new(nd_bc.outputs["Color"], bsdf_s.inputs["Base Color"])

    nd_orm = nt_s.nodes.new("ShaderNodeTexImage")
    nd_orm.image = im_orm
    sep = nt_s.nodes.new("ShaderNodeSeparateColor")
    nt_s.links.new(nd_orm.outputs["Color"], sep.inputs["Color"])
    nt_s.links.new(sep.outputs["Green"], bsdf_s.inputs["Roughness"])
    nt_s.links.new(sep.outputs["Blue"], bsdf_s.inputs["Metallic"])

    nd_nm = nt_s.nodes.new("ShaderNodeTexImage")
    nd_nm.image = im_nrm
    nmap = nt_s.nodes.new("ShaderNodeNormalMap")
    nmap.inputs["Strength"].default_value = 1.0
    nt_s.links.new(nd_nm.outputs["Color"], nmap.inputs["Color"])
    nt_s.links.new(nmap.outputs["Normal"], bsdf_s.inputs["Normal"])

    mats = {
        "skin": mat_skin,
        "titanium_dark": _make_pbr_mat("FA50_Mat_Titanium_Nozzle", (0.14, 0.135, 0.13, 1.0), metallic=0.88, roughness=0.30),
        "engine_alloy": _make_pbr_mat("FA50_Mat_F404_Alloy", (0.34, 0.36, 0.39, 1.0), metallic=0.86, roughness=0.28),
        "chrome": _make_pbr_mat("FA50_Mat_Chrome", (0.88, 0.91, 0.95, 1.0), metallic=0.98, roughness=0.06),
        "brass": _make_pbr_mat("FA50_Mat_Brass_Gold", (0.78, 0.56, 0.16, 1.0), metallic=0.90, roughness=0.24),
        "gear_white": _make_pbr_mat("FA50_Mat_Gear_White", (0.82, 0.84, 0.86, 1.0), metallic=0.08, roughness=0.32),
        "tire_rubber": _make_pbr_mat("FA50_Mat_Tire_Rubber", (0.045, 0.046, 0.050, 1.0), metallic=0.02, roughness=0.84),
        "cockpit_dark": _make_pbr_mat("FA50_Mat_Cockpit_Tub", (0.11, 0.12, 0.135, 1.0), metallic=0.08, roughness=0.62),
        "canopy_glass": _make_pbr_mat("FA50_Mat_Canopy_Glass", (0.14, 0.18, 0.16, 1.0), metallic=0.05, roughness=0.04, alpha=0.26),
        "ordnance_gray": _make_pbr_mat("FA50_Mat_Ordnance", (0.37, 0.39, 0.42, 1.0), metallic=0.06, roughness=0.42),
        "ordnance_olive": _make_pbr_mat("FA50_Mat_Ordnance_Olive", (0.20, 0.23, 0.14, 1.0), metallic=0.05, roughness=0.52),
        "aesa_gold": _make_pbr_mat("FA50_Mat_Radar_AESA", (0.68, 0.52, 0.18, 1.0), metallic=0.85, roughness=0.22),
    }

    # 4. 복좌 전·후석 CMFD & HUD 자체발광 아비오닉스 재질 생성
    av_sz = 1024
    av_arr = np.zeros((av_sz, av_sz, 4), dtype=np.float32)
    av_arr[:, :, :3] = 0.015
    av_arr[:, :, 3] = 1.0
    # 좌측 CMFD (u=0.02..0.48, v=0.52..0.98): AESA 전술 레이더 B-Scope / TSD
    # 우측 CMFD (u=0.52..0.98, v=0.52..0.98): ADI 자세계(하늘/지면) + F404 엔진 EICAS
    # 하단 IUFC & 보조 엔진게이지 (v=0.04..0.48)
    yy_a, xx_a = np.meshgrid(np.linspace(0, 1, av_sz), np.linspace(0, 1, av_sz), indexing="ij")
    # 우상단 ADI 하늘/땅
    in_adi = (xx_a > 0.55) & (xx_a < 0.95) & (yy_a > 0.72) & (yy_a < 0.95)
    av_arr[in_adi & (yy_a >= 0.835), :3] = (0.08, 0.44, 0.88)
    av_arr[in_adi & (yy_a < 0.835), :3] = (0.52, 0.28, 0.08)
    # 좌상단 TSD 동심원 링 & 그리드
    r_tsd = np.sqrt((xx_a - 0.25) ** 2 + (yy_a - 0.75) ** 2)
    rings_tsd = ((np.abs(r_tsd - 0.18) < 0.004) | (np.abs(r_tsd - 0.11) < 0.003) | (np.abs(r_tsd - 0.05) < 0.003)) & (xx_a < 0.48) & (yy_a > 0.52)
    av_arr[rings_tsd, :3] = (0.10, 0.92, 0.45)
    # 베젤 프레임 라인
    bdr = (
        ((np.abs(xx_a - 0.03) < 0.005) | (np.abs(xx_a - 0.47) < 0.005) | (np.abs(xx_a - 0.53) < 0.005) | (np.abs(xx_a - 0.97) < 0.005)) & (yy_a > 0.52)
    ) | (((np.abs(yy_a - 0.53) < 0.005) | (np.abs(yy_a - 0.97) < 0.005)) & ((xx_a < 0.47) | (xx_a > 0.53)))
    av_arr[bdr, :3] = (0.15, 0.85, 0.75)
    # 하단 IUFC 녹색 발광 텍스트 바
    iufc_bars = (yy_a > 0.12) & (yy_a < 0.44) & (xx_a > 0.08) & (xx_a < 0.92) & ((np.sin(yy_a * 95.0) > 0.45) & (np.sin(xx_a * 65.0) > -0.2))
    av_arr[iufc_bars, :3] = (0.12, 0.92, 0.38)

    im_av = _save_packed_image("FA50_Cockpit_CMFD_1024", os.path.join(tex_dir, "FA50_Cockpit_CMFD_1024.png"), av_arr)
    mat_cmfd = _make_pbr_mat("FA50_Mat_Cockpit_CMFD", roughness=0.18, emit_col=(1, 1, 1, 1), emit_str=1.65)
    nd_av = mat_cmfd.node_tree.nodes.new("ShaderNodeTexImage")
    nd_av.image = im_av
    bsdf_av = mat_cmfd.node_tree.nodes.get("Principled BSDF")
    mat_cmfd.node_tree.links.new(nd_av.outputs["Color"], bsdf_av.inputs["Base Color"])
    if "Emission Color" in bsdf_av.inputs:
        mat_cmfd.node_tree.links.new(nd_av.outputs["Color"], bsdf_av.inputs["Emission Color"])
    mats["cmfd"] = mat_cmfd

    # HUD 홀로그램 발광 재질
    hud_arr = np.zeros((512, 512, 4), dtype=np.float32)
    yh, xh = np.meshgrid(np.linspace(-1, 1, 512), np.linspace(-1, 1, 512), indexing="ij")
    rh = np.sqrt(xh * xh + yh * yh)
    hud_g = (
        (np.abs(rh - 0.72) < 0.012)
        | (np.abs(rh - 0.08) < 0.012)
        | ((np.abs(yh) < 0.010) & (np.abs(xh) > 0.10) & (np.abs(xh) < 0.62))
        | ((np.abs(np.abs(yh) - 0.28) < 0.010) & (np.abs(xh) > 0.14) & (np.abs(xh) < 0.42))
        | ((np.abs(np.abs(xh) - 0.76) < 0.010) & (np.abs(yh) < 0.65))
    )
    hud_arr[hud_g, 0] = 0.15
    hud_arr[hud_g, 1] = 0.98
    hud_arr[hud_g, 2] = 0.42
    hud_arr[hud_g, 3] = 0.88
    im_hud = _save_packed_image("FA50_HUD_Hologram_512", os.path.join(tex_dir, "FA50_HUD_Hologram_512.png"), hud_arr)
    mat_hud = _make_pbr_mat("FA50_Mat_HUD_Hologram", roughness=0.05, alpha=0.35, emit_col=(0.15, 0.98, 0.42, 1.0), emit_str=2.2)
    nd_hd = mat_hud.node_tree.nodes.new("ShaderNodeTexImage")
    nd_hd.image = im_hud
    bsdf_hd = mat_hud.node_tree.nodes.get("Principled BSDF")
    mat_hud.node_tree.links.new(nd_hd.outputs["Color"], bsdf_hd.inputs["Base Color"])
    mat_hud.node_tree.links.new(nd_hd.outputs["Alpha"], bsdf_hd.inputs["Alpha"])
    if "Emission Color" in bsdf_hd.inputs:
        mat_hud.node_tree.links.new(nd_hd.outputs["Color"], bsdf_hd.inputs["Emission Color"])
    mats["hud"] = mat_hud

    return mats, manifest


def rebake_fa50_liveries_exact_3d(built_objs, mats, tex_dir, lod="high"):
    """빌드(및 하이폴리 Subsurf) 완료된 실제 3D 메쉬 삼각형들의 정확한 월드 버텍스 좌표(px,py,pz)와
    버텍스 법선(nx,ny,nz)을 UV 평면에 바리센트릭 보간 라스터라이징하여 이음새 오차 0.0px로 4종 도색을 재베이킹!"""
    import kf21_livery as LIV_FONT
    import kf21_liveries_all as LIV_ALL

    S = 2048  # 고속·고해상도 2K 정확한 3D 바리센트릭 베이킹
    liv_dir = os.path.join(tex_dir, "liveries")
    os.makedirs(liv_dir, exist_ok=True)

    valid = np.zeros((S, S), dtype=bool)
    pos_x = np.zeros((S, S), dtype=np.float32)
    pos_y = np.zeros((S, S), dtype=np.float32)
    pos_z = np.zeros((S, S), dtype=np.float32)
    nrm_x = np.zeros((S, S), dtype=np.float32)
    nrm_z = np.zeros((S, S), dtype=np.float32)

    mat_skin = mats["skin"]
    for ob in built_objs:
        if ob.type != 'MESH' or not ob.data.uv_layers.active:
            continue
        me = ob.data
        slots = {i for i, m in enumerate(me.materials) if m == mat_skin}
        if not slots:
            continue
        me.calc_loop_triangles()
        uvl = me.uv_layers.active.data
        mw = ob.matrix_world
        m3 = mw.to_3x3().normalized()
        vw = [mw @ v.co for v in me.vertices]
        vn = [(m3 @ v.normal).normalized() for v in me.vertices]

        for tri in me.loop_triangles:
            if tri.material_index not in slots:
                continue
            i0, i1, i2 = tri.vertices
            v0, v1, v2 = vw[i0], vw[i1], vw[i2]
            n0, n1, n2 = vn[i0], vn[i1], vn[i2]
            uv0, uv1, uv2 = uvl[tri.loops[0]].uv, uvl[tri.loops[1]].uv, uvl[tri.loops[2]].uv

            u0, w0 = uv0.x * S - 0.5, uv0.y * S - 0.5
            u1, w1 = uv1.x * S - 0.5, uv1.y * S - 0.5
            u2, w2 = uv2.x * S - 0.5, uv2.y * S - 0.5
            umin = max(0, int(math.floor(min(u0, u1, u2))) - 3)
            umax = min(S - 1, int(math.ceil(max(u0, u1, u2))) + 3)
            vmin = max(0, int(math.floor(min(w0, w1, w2))) - 3)
            vmax = min(S - 1, int(math.ceil(max(w0, w1, w2))) + 3)
            if umax < umin or vmax < vmin:
                continue
            denom = (w1 - w2) * (u0 - u2) + (u2 - u1) * (w0 - w2)
            if abs(denom) < 1e-8:
                continue

            uu_g, vv_g = np.meshgrid(
                np.arange(umin, umax + 1, dtype=np.float32),
                np.arange(vmin, vmax + 1, dtype=np.float32),
            )
            b0 = ((w1 - w2) * (uu_g - u2) + (u2 - u1) * (vv_g - w2)) / denom
            b1 = ((w2 - w0) * (uu_g - u2) + (u0 - u2) * (vv_g - w2)) / denom
            b2 = 1.0 - b0 - b1

            inside = (b0 >= -0.004) & (b1 >= -0.004) & (b2 >= -0.004)
            near = (~inside) & (b0 >= -0.14) & (b1 >= -0.14) & (b2 >= -0.14)
            sl_v, sl_u = slice(vmin, vmax + 1), slice(umin, umax + 1)
            cur = valid[sl_v, sl_u]
            upd = inside | (near & (~cur))
            if not np.any(upd):
                continue

            bc0, bc1, bc2 = np.clip(b0, 0.0, 1.0), np.clip(b1, 0.0, 1.0), np.clip(b2, 0.0, 1.0)
            bs = bc0 + bc1 + bc2 + 1e-8
            bc0 /= bs
            bc1 /= bs
            bc2 /= bs

            cur[upd] = True
            valid[sl_v, sl_u] = cur
            pos_x[sl_v, sl_u][upd] = (bc0 * v0.x + bc1 * v1.x + bc2 * v2.x)[upd]
            pos_y[sl_v, sl_u][upd] = (bc0 * v0.y + bc1 * v1.y + bc2 * v2.y)[upd]
            pos_z[sl_v, sl_u][upd] = (bc0 * v0.z + bc1 * v1.z + bc2 * v2.z)[upd]
            nrm_x[sl_v, sl_u][upd] = (bc0 * n0.x + bc1 * n1.x + bc2 * n2.x)[upd]
            nrm_z[sl_v, sl_u][upd] = (bc0 * n0.z + bc1 * n1.z + bc2 * n2.z)[upd]

    px, py, pz, nx, nz = pos_x, pos_y, pos_z, nrm_x, nrm_z
    ax = np.abs(px)
    uu_full, vv_full = np.meshgrid((np.arange(S, dtype=np.float32) + 0.5) / S, (np.arange(S, dtype=np.float32) + 0.5) / S)
    in_fin = valid & (uu_full >= 0.755) & (vv_full >= 0.505)
    fin_side = np.where(vv_full >= 0.75, 1.0, -1.0)
    is_bot = valid & (~in_fin) & ((nz < -0.15) | ((pz < Z_AXIS - 0.16) & (nz < 0.15)))
    is_top = valid & (~in_fin) & (~is_bot)

    # 은은한 항공기 패널라인 & 리벳 노멀·AO도 실제 3D 좌표로 재정합!
    seam_y = np.abs(((py + 6.8) / 0.62) - np.round((py + 6.8) / 0.62)) * 0.62
    seam_x = np.abs((ax / 0.54) - np.round(ax / 0.54)) * 0.54
    wing_spar = np.abs(((py - 0.62 * ax) / 0.58) - np.round((py - 0.62 * ax) / 0.58)) * 0.58
    in_wz = (ax > 1.15) & (~in_fin)
    lw = 0.008
    pg = np.maximum.reduce([
        1.0 - smoothstep_np(lw * 0.4, lw, seam_y),
        (1.0 - smoothstep_np(lw * 0.4, lw, seam_x)) * (~in_wz).astype(np.float32) * 0.75,
        (1.0 - smoothstep_np(lw * 0.4, lw, wing_spar)) * in_wz.astype(np.float32) * 0.85,
    ]) * valid.astype(np.float32)
    detail_ao = np.clip(1.0 - 0.032 * pg, 0.93, 1.0)
    streak_w = 1.0 + 0.008 * np.sin(py * 3.0 + ax * 6.0)

    h_map = -0.045 * pg
    dh_u = np.roll(h_map, -1, axis=1) - np.roll(h_map, 1, axis=1)
    dh_v = np.roll(h_map, -1, axis=0) - np.roll(h_map, 1, axis=0)
    nx_t, ny_t, nz_t = -dh_u * 0.45, -dh_v * 0.45, np.ones_like(h_map)
    nl = np.sqrt(nx_t ** 2 + ny_t ** 2 + nz_t ** 2) + 1e-8
    nrm_rgba = np.ones((S, S, 4), dtype=np.float32)
    nrm_rgba[:, :, 0] = 0.5 + 0.5 * (nx_t / nl)
    nrm_rgba[:, :, 1] = 0.5 + 0.5 * (ny_t / nl)
    nrm_rgba[:, :, 2] = 0.5 + 0.5 * (nz_t / nl)
    orm_rgba = np.ones((S, S, 4), dtype=np.float32)
    orm_rgba[:, :, 0] = detail_ao
    orm_rgba[:, :, 1] = np.clip(0.43 + 0.04 * pg, 0.32, 0.55)
    orm_rgba[:, :, 2] = 0.015

    im_nrm = _save_packed_image(f"FA50_Exact_Normal_{S}", os.path.join(tex_dir, f"FA50_Exact_Normal_{S}.png"), nrm_rgba, colorspace="Non-Color")
    im_orm = _save_packed_image(f"FA50_Exact_ORM_{S}", os.path.join(tex_dir, f"FA50_Exact_ORM_{S}.png"), orm_rgba, colorspace="Non-Color")

    # 1) 대한민국 공군 FA-50 양산기 (13-001)
    c_lt = np.array([0.395, 0.418, 0.452], dtype=np.float32)
    c_dk = np.array([0.238, 0.262, 0.302], dtype=np.float32)
    c_rad = np.array([0.192, 0.205, 0.225], dtype=np.float32)
    st_dk = np.array([0.135, 0.148, 0.168], dtype=np.float32)
    st_lt = np.array([0.465, 0.485, 0.515], dtype=np.float32)

    wv = np.sin(py * 0.72 + ax * 0.95) + 0.55 * np.cos(py * 1.45 - px * 0.85)
    camo = smoothstep_np(-0.16, 0.16, wv) * smoothstep_np(-0.25, 0.15, nz)
    rgb_rok = c_lt[None, None, :] * (1.0 - camo[:, :, None]) + c_dk[None, None, :] * camo[:, :, None]
    rad_m = smoothstep_np(-4.60, -4.64, py) * (~in_fin).astype(np.float32)
    rgb_rok = rgb_rok * (1.0 - rad_m[:, :, None]) + c_rad[None, None, :] * rad_m[:, :, None]

    wz = (~in_fin) & valid & (ax > 2.25) & (ax < 3.85) & (py > 0.75) & (py < 2.55)
    if np.any(wz):
        sgn_x = np.where(px[wz] >= 0.0, 1.0, -1.0)
        dm, lm = LIV_FONT._render_lowvis_rokaf_roundel(px[wz] - sgn_x * 3.05, -(py[wz] - 1.72), 0.18, aa_m=0.003)
        sub = rgb_rok[wz]
        sub = sub * (1.0 - 0.80 * dm[:, None]) + st_dk[None, :] * (0.80 * dm[:, None])
        sub = sub * (1.0 - 0.65 * lm[:, None]) + st_lt[None, :] * (0.65 * lm[:, None])
        rgb_rok[wz] = sub

    if np.any(in_fin):
        fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
        fc = smoothstep_np(-0.05, 0.05, fy - (4.35 - 0.35 * (fz - 2.50)))
        fr = c_lt[None, :] * (1.0 - fc[:, None]) + c_dk[None, :] * fc[:, None]
        tb = 1.0 - smoothstep_np(0.052, 0.058, np.abs(fz - 4.46))
        fr = fr * (1.0 - 0.85 * tb[:, None]) + st_dk[None, :] * (0.85 * tb[:, None])
        dm_f, lm_f = LIV_FONT._render_lowvis_rokaf_roundel((fy - 4.45) * fsd, fz - 3.86, 0.135, aa_m=0.003)
        fr = fr * (1.0 - 0.82 * dm_f[:, None]) + st_dk[None, :] * (0.82 * dm_f[:, None])
        fr = fr * (1.0 - 0.68 * lm_f[:, None]) + st_lt[None, :] * (0.68 * lm_f[:, None])
        for m_st in (
            LIV_FONT._render_hangul_string((fy - 4.45) * fsd, fz - 3.52, "대한민국 공군", 0.11, 0.095, 0.020),
            LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.16, "ROKAF", 0.088, 0.068, 0.018),
            LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 2.90, "13-001", 0.21, 0.135, 0.026),
        ):
            fr = fr * (1.0 - 0.84 * m_st[:, None]) + st_dk[None, :] * (0.84 * m_st[:, None])
        rgb_rok[in_fin] = fr

    out_rok = np.ones((S, S, 4), dtype=np.float32)
    out_rok[:, :, :3] = np.clip(rgb_rok * (detail_ao * streak_w)[:, :, None], 0.0, 1.0)

    # 2) 블랙이글스 (T-50B / FA-50): 3D 연속 좌표이므로 기수·인테이크 측면 계단 어긋남 0.0px 완벽 해결!
    C_BLK = np.array([0.015, 0.016, 0.020], dtype=np.float32)
    C_WHT = np.array([0.89, 0.90, 0.92], dtype=np.float32)
    C_GLD = np.array([0.96, 0.52, 0.012], dtype=np.float32)
    rgb_be = np.broadcast_to(C_BLK, (S, S, 3)).copy()

    # 측면~상면 연속 차인 화이트·골드 스피어 밴드 (3D 높이 pz 기준 매끄러운 단일 곡선!)
    non_fin = valid & (~in_fin)
    if np.any(non_fin):
        xn, axn, yn, zn, nzn = px[non_fin], ax[non_fin], py[non_fin], pz[non_fin], nz[non_fin]
        cn = np.broadcast_to(C_BLK, (xn.shape[0], 3)).copy()

        # 기수 끝(y=-6.48, z=Z0-0.08)에서 인테이크 상단 LEX 어깨(y=-0.52, z=Z0+0.12)로 뻗는 매끈한 3D 사이드 스피어!
        z_spear_ctr = (Z_AXIS - 0.08) + 0.22 * np.clip((yn + 6.48) / 5.96, 0.0, 1.0)
        taper_sp = np.clip((-0.20 - yn) / 1.35, 0.0, 1.0)
        in_sp_y = smoothstep_np(-6.48, -6.36, yn) * (1.0 - smoothstep_np(-0.22, -0.10, yn)) * smoothstep_np(0.08, 0.16, axn)
        h_sp = (0.09 + 0.11 * np.clip((yn + 6.48) / 4.2, 0.0, 1.0)) * (taper_sp ** 0.75)
        dz_sp = np.abs(zn - z_spear_ctr)
        sp_w = (1.0 - smoothstep_np(np.maximum(h_sp - 0.012, 0.002), h_sp + 0.012, dz_sp)) * in_sp_y * (h_sp > 0.005).astype(np.float32)
        sp_g = (1.0 - smoothstep_np(0.018, 0.026, np.abs(dz_sp - (h_sp + 0.028)))) * in_sp_y

        # 상향면(nzn >= 0): 주익 6갈래 순백 독수리 날개깃 & 등판 스파인 & 풀컬러 라운델
        up_m = (nzn >= -0.05)
        dxw, dyw = axn - 0.85, yn + 0.35
        rw = np.sqrt(dxw ** 2 + dyw ** 2)
        aw = np.arctan2(dyw, np.maximum(dxw, 1e-4))
        yle_w = -0.52 + 0.645 * np.maximum(axn - 1.18, 0.0)
        mw_w = np.zeros_like(yn, dtype=np.float32)
        for fa, fmr in zip((0.26, 0.37, 0.48, 0.59, 0.70, 0.80), (3.65, 3.76, 3.68, 3.50, 3.25, 2.95)):
            tr = np.clip((rw - 0.95) / (fmr - 0.95), 0.0, 1.15)
            ahw = 0.038 * (1.0 - 0.68 * (np.clip(tr, 0.0, 1.0) ** 1.7))
            mw_w = np.maximum(mw_w, (1.0 - smoothstep_np(ahw - 0.005, ahw + 0.005, np.abs(aw - fa))) * smoothstep_np(1.18, 1.30, axn) * (1.0 - smoothstep_np(fmr - 0.04, fmr + 0.04, rw)) * smoothstep_np(yle_w + 0.12, yle_w + 0.16, yn))
        mw_w *= up_m.astype(np.float32)
        mw_g = (1.0 - smoothstep_np(0.038, 0.050, np.abs(yn - (yle_w + 0.09)))) * smoothstep_np(1.20, 1.30, axn) * (1.0 - smoothstep_np(4.45, 4.55, axn)) * up_m.astype(np.float32)

        in_spn = smoothstep_np(-0.52, -0.38, yn) * (1.0 - smoothstep_np(3.80, 4.00, yn)) * (zn > Z_AXIS + 0.32).astype(np.float32)
        spn_w = (1.0 - smoothstep_np(0.022, 0.030, axn)) * in_spn
        spn_g = (1.0 - smoothstep_np(0.015, 0.022, np.abs(axn - 0.072))) * in_spn

        # 하향면(nzn < -0.10): 배면 초대형 황금독수리!
        bot_m = (nzn < -0.12) & ((zn < Z_AXIS + 0.15))
        m_hd = 1.0 - smoothstep_np(0.96, 1.03, np.sqrt((xn / 0.34) ** 2 + ((yn + 4.25) / 0.72) ** 2))
        tbk = np.clip((-4.65 - yn) / 0.95, 0.0, 1.0)
        wbk = 0.18 * (1.0 - 0.90 * (tbk ** 0.85))
        m_bk = (1.0 - smoothstep_np(wbk - 0.012, wbk + 0.012, np.abs(xn + 0.13 * (tbk ** 1.6)))) * smoothstep_np(-5.65, -5.55, yn) * (1.0 - smoothstep_np(-4.58, -4.50, yn))
        thw = 0.28 + 0.46 * np.exp(-((yn - 0.45) / 2.15) ** 2)
        m_tr = (1.0 - smoothstep_np(thw - 0.02, thw + 0.02, axn)) * smoothstep_np(-3.85, -3.65, yn) * (1.0 - smoothstep_np(3.25, 3.45, yn))
        y_wf = -0.45 + 0.645 * np.maximum(axn - 1.10, 0.0)
        m_inw = smoothstep_np(0.55, 0.62, axn) * (1.0 - smoothstep_np(2.35, 2.50, axn)) * smoothstep_np(y_wf - 0.02, y_wf + 0.02, yn) * (1.0 - smoothstep_np(2.72, 2.80, yn))
        dxf, dyf = axn - 0.70, yn + 0.25
        rf = np.sqrt(dxf ** 2 + dyf ** 2)
        af = np.arctan2(dyf, np.maximum(dxf, 1e-4))
        m_pr = np.zeros_like(yn, dtype=np.float32)
        for fa, fmr in zip((0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80), (3.85, 3.96, 3.90, 3.75, 3.52, 3.25, 2.95)):
            tr = np.clip((rf - 1.15) / (fmr - 1.15), 0.0, 1.15)
            ahw = 0.044 * (1.0 - 0.74 * (np.clip(tr, 0.0, 1.0) ** 1.8))
            m_pr = np.maximum(m_pr, (1.0 - smoothstep_np(ahw - 0.005, ahw + 0.005, np.abs(af - fa))) * smoothstep_np(1.10, 1.25, rf) * (1.0 - smoothstep_np(fmr - 0.04, fmr + 0.04, rf)) * smoothstep_np(y_wf - 0.01, y_wf + 0.02, yn))
        dyt = yn - 2.90
        rt = np.sqrt(axn ** 2 + np.maximum(dyt, 0.0) ** 2)
        at = np.arctan2(axn, np.maximum(dyt, 1e-4))
        m_tf = np.zeros_like(yn, dtype=np.float32)
        for ti, ta in enumerate((0.00, 0.14, 0.28, 0.42, 0.56)):
            tmr = 3.35 - ti * 0.10
            thw_t = 0.055 * (1.0 - 0.58 * (np.clip((rt - 0.4) / (tmr - 0.4), 0.0, 1.0) ** 2.0))
            m_tf = np.maximum(m_tf, (1.0 - smoothstep_np(thw_t - 0.005, thw_t + 0.005, np.abs(at - ta))) * smoothstep_np(3.05, 3.20, yn) * (1.0 - smoothstep_np(tmr - 0.04, tmr + 0.04, rt)))
        eg_belly = np.clip(np.maximum.reduce([m_hd, m_bk, m_tr, m_inw, m_pr, m_tf]), 0.0, 1.0) * bot_m.astype(np.float32)

        wt = np.clip(np.maximum.reduce([sp_w, mw_w, spn_w]), 0.0, 1.0)
        gt = np.clip(np.maximum.reduce([sp_g, mw_g, spn_g, eg_belly]), 0.0, 1.0)
        cn = cn * (1.0 - wt[:, None]) + C_WHT[None, :] * wt[:, None]
        cn = cn * (1.0 - gt[:, None]) + C_GLD[None, :] * gt[:, None]

        wr = up_m & (axn > 2.45) & (axn < 3.75) & (yn > 1.05) & (yn < 2.45)
        if np.any(wr):
            sgn_x = np.where(xn[wr] >= 0.0, 1.0, -1.0)
            ra_m, ra_c = LIV_ALL._render_color_rokaf_roundel(xn[wr] - sgn_x * 3.12, -(yn[wr] - 1.82), 0.165, aa_m=0.003)
            cn[wr] = cn[wr] * (1.0 - ra_m[:, None]) + ra_c * ra_m[:, None]
        rgb_be[non_fin] = cn

    if np.any(in_fin):
        fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
        cf = np.broadcast_to(C_BLK, (fy.shape[0], 3)).copy()
        diag = (fy - 4.75) + 0.55 * (fz - 3.10)
        mw1 = 1.0 - smoothstep_np(0.065, 0.080, np.abs(diag - 0.42))
        mg1 = 1.0 - smoothstep_np(0.036, 0.046, np.abs(diag - 0.26))
        cf = cf * (1.0 - mw1[:, None]) + C_WHT[None, :] * mw1[:, None]
        cf = cf * (1.0 - mg1[:, None]) + C_GLD[None, :] * mg1[:, None]
        fa_m, fa_c = LIV_ALL._render_taegukgi_flag((fy - 4.55) * fsd, fz - 4.24, 0.18, 0.12, aa_m=0.0025)
        cf = cf * (1.0 - fa_m[:, None]) + fa_c * fa_m[:, None]
        be_m = LIV_FONT._render_mil_stencil_string((fy - 4.50) * fsd, fz - 3.80, "BLACK EAGLES", 0.080, 0.052, 0.012, stroke_rel=0.082, stencil_slit=False)
        cf = cf * (1.0 - be_m[:, None]) + C_GLD[None, :] * be_m[:, None]
        n1_g = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.18, "1", 0.44, 0.26, 0.02, stroke_rel=0.115, stencil_slit=False)
        n1_w = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.18, "1", 0.44, 0.26, 0.02, stroke_rel=0.074, stencil_slit=False)
        cf = cf * (1.0 - n1_g[:, None]) + C_GLD[None, :] * n1_g[:, None]
        cf = cf * (1.0 - n1_w[:, None]) + C_WHT[None, :] * n1_w[:, None]
        rgb_be[in_fin] = cf

    out_be = np.ones((S, S, 4), dtype=np.float32)
    out_be[:, :, :3] = np.clip(rgb_be * np.clip(0.35 + 0.65 * detail_ao, 0.85, 1.0)[:, :, None], 0.0, 1.0)

    # 3) 폴란드 공군 수출형 FA-50GF/PL (5001)
    c_lt_p = np.array([0.415, 0.428, 0.442], dtype=np.float32)
    c_dk_p = np.array([0.248, 0.260, 0.278], dtype=np.float32)
    C_RED = np.array([0.70, 0.035, 0.045], dtype=np.float32)
    wv_p = np.sin(py * 0.85 - ax * 1.05) + 0.5 * np.cos(py * 1.55 + px * 0.75)
    camo_p = smoothstep_np(-0.15, 0.15, wv_p) * smoothstep_np(-0.25, 0.15, nz)
    rgb_pl = c_lt_p[None, None, :] * (1.0 - camo_p[:, :, None]) + c_dk_p[None, None, :] * camo_p[:, :, None]
    rgb_pl = rgb_pl * (1.0 - rad_m[:, :, None]) + np.array([0.30, 0.31, 0.33], dtype=np.float32)[None, None, :] * rad_m[:, :, None]
    if np.any(in_fin):
        fy, fz, fsd = py[in_fin], pz[in_fin], fin_side[in_fin]
        f_pl = rgb_pl[in_fin].copy()
        tx_c, tz_c = (fy - 4.50) * fsd, fz - 3.92
        hw_c = 0.145
        cm = (1.0 - smoothstep_np(hw_c - 0.003, hw_c + 0.003, np.abs(tx_c))) * (1.0 - smoothstep_np(hw_c - 0.003, hw_c + 0.003, np.abs(tz_c)))
        in_core = (np.abs(tx_c) < hw_c * 0.82) & (np.abs(tz_c) < hw_c * 0.82)
        q_red = ((tx_c * tz_c >= 0.0) & in_core) | ((tx_c * tz_c < 0.0) & (~in_core))
        cc = np.where(q_red[:, None], C_RED[None, :], C_WHT[None, :])
        f_pl = f_pl * (1.0 - cm[:, None]) + cc * cm[:, None]
        sn_p = LIV_FONT._render_mil_stencil_string((fy - 4.45) * fsd, fz - 3.05, "5001", 0.22, 0.14, 0.028)
        f_pl = f_pl * (1.0 - 0.85 * sn_p[:, None]) + st_dk[None, :] * (0.85 * sn_p[:, None])
        rgb_pl[in_fin] = f_pl
    out_pl = np.ones((S, S, 4), dtype=np.float32)
    out_pl[:, :, :3] = np.clip(rgb_pl * (detail_ao * streak_w)[:, :, None], 0.0, 1.0)

    im_rok = _save_packed_image(f"FA50_Livery_rokaf_fa50_{S}", os.path.join(liv_dir, f"FA50_Livery_rokaf_fa50_{S}.png"), out_rok)
    _save_packed_image(f"FA50_Livery_black_eagles_t50b_{S}", os.path.join(liv_dir, f"FA50_Livery_black_eagles_t50b_{S}.png"), out_be)
    _save_packed_image(f"FA50_Livery_poland_fa50pl_{S}", os.path.join(liv_dir, f"FA50_Livery_poland_fa50pl_{S}.png"), out_pl)

    # 메인 외피 재질 노드를 정확한 3D 바리센트릭 베이킹 텍스처로 연결
    nt_s = mat_skin.node_tree
    bsdf_s = nt_s.nodes.get("Principled BSDF")
    if bsdf_s:
        if bsdf_s.inputs["Base Color"].is_linked:
            bsdf_s.inputs["Base Color"].links[0].from_node.image = im_rok
        if bsdf_s.inputs["Roughness"].is_linked:
            sep_nd = bsdf_s.inputs["Roughness"].links[0].from_node
            if sep_nd.inputs["Color"].is_linked:
                sep_nd.inputs["Color"].links[0].from_node.image = im_orm
        if bsdf_s.inputs["Normal"].is_linked:
            nm_nd = bsdf_s.inputs["Normal"].links[0].from_node
            if nm_nd.inputs["Color"].is_linked:
                nm_nd.inputs["Color"].links[0].from_node.image = im_nrm
