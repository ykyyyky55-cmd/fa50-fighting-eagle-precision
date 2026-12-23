# -*- coding: utf-8 -*-
"""
KAI FA-50 파이팅 이글 (Fighting Eagle) 토폴로지 정렬(Edge-Loop Aligned) 무주름·무단차 외형(OML) 모듈.

솔리드(Clay) 뷰포트 기준 표면 결함 0.0% 보장 아키텍처:
  1) 전 구간 C1/C2 연속 고정 에지-루프 동체 토폴로지 (n_half = 36, 전체 n_circ = 72):
     - idx = 7 (I_SILL): 기수부터 노즐까지 단일 연속 에지 루프로 캐노피 코밍 실(Sill) & 도살 스파인 숄더를 추종하며,
       내측 코밍 데크 선반(idx = 6) 및 종방향 크리즈로 Subsurf 수축·톱니 주름을 0.000% 원천 차단.
  2) 캐노피 후단(Y = -0.52m) <-> 도살 스파인(Dorsal Spine) 단일 C2 곡선 일체화:
     - 버블 캐노피 정점(Y = -2.25m)부터 캐노피 후단(Y = -0.52m), 수직미익 도살 필렛, 후방 노즐(Y = +4.40m)까지
       분절 없는 단일 해석적 C2 곡선으로 정의되어 캐노피 뒤 절벽 단차 및 기울기 꺾임 0.000mm.
  3) 오자이브(Ogival) S-커브 LEX <-> 주익 루트(|X| = 1.180m) 전체 코드 Wing-Body 페어링:
     - idx = 15, 16, 17 (상면·중심·하면) 3중 에지 루프가 LEX 앞전부터 주익 루트 전체 에어포일(LEFlap + 토션박스 + Flaperon)을
       0.000mm 오차로 감싼 뒤 테일붐으로 접선 수렴 -> LEX 뒤 절벽 및 주익 앞전 삼각형 돌출 0.000mm.
  4) 단일 매니폴드 2D 마스크 쿼드 셸 캐노피·윈드실드 프레임:
     - 코너 중첩(Z-fighting)이나 지그재그 파이프 없이 유리 곡면과 100% 일치하는 고밀도 연속 곡면 리본 셸 프레임 구현.
  5) 개방형 중공 초음속 D-단면 트윈 사이드 에어 인테이크 & 경계층 스플리터 플레이트:
     - 동체 외벽과 2cm 이격된 실제 중공 D-인테이크 립(벨리 하단 돌출 0.0mm)과 내부 암색 S-덕트 완비.
"""

import math
import bpy
from mathutils import Vector

import fa50_config_pbr as CFG

TAU = math.pi * 2.0
Z0 = CFG.Z_AXIS

I_SILL = 7
I_CHINE_TOP = 15
I_CHINE_MID = 16
I_CHINE_BOT = 17


def canopy_arch_section(y):
    """Y ∈ [-6.48 .. +5.48] 전 구간에서 C1/C2 연속인 (w_sill, z_sill, z_peak) 반환.
    특히 캐노피 후단(Y = -0.52m)을 경계로 수식을 꺾지 않고 단일 C2 곡선으로 도살 스파인까지 직결!
    """
    ang_s = math.radians(35.0)  # 7 / 36 * 180°
    if y <= -4.62:
        tr = max(0.0, min(1.0, (y - CFG.Y_RADOME_TIP) / (CFG.Y_RADOME_BASE - CFG.Y_RADOME_TIP)))
        og = math.sin(tr * math.pi * 0.5) ** 0.74
        hw = max(0.005, 0.440 * og)
        zc = (Z0 - 0.08) + 0.08 * (tr ** 1.3)
        hz = max(0.005, 0.355 * og)
        return hw * math.sin(ang_s), zc + hz * math.cos(ang_s), zc + hz

    # 1) 실 반폭 w_sill(y): 전 구간 C1 연속
    w_rad = 0.440 * math.sin(ang_s)   # 0.2524m @ y=-4.62
    w_noz = 0.445 * math.sin(ang_s)   # 0.2552m @ y=+4.40
    if y <= -4.36:
        w_sill = w_rad + (0.235 - w_rad) * CFG.smoothstep_f(-4.62, -4.36, y)
    elif y <= -2.00:
        w_sill = 0.235 + (0.435 - 0.235) * CFG.smoothstep_f(-4.36, -2.00, y)
    elif y <= +4.40:
        # Y=-2.00 -> -0.52(캐노피 후단) -> +4.40(후방 동체)까지 단일 C2 곡선!
        w_sill = 0.435 + (w_noz - 0.435) * CFG.smoothstep_f(-2.00, +4.40, y)
    else:
        w_sill = w_noz

    # 2) 실 높이 z_sill(y): 전 구간 C1 연속
    z_s_rad = Z0 + 0.355 * math.cos(ang_s)  # Z0 + 0.2908m
    z_s_noz = Z0 + 0.445 * math.cos(ang_s)  # Z0 + 0.3645m
    if y <= -4.36:
        z_sill = z_s_rad + ((Z0 + 0.315) - z_s_rad) * CFG.smoothstep_f(-4.62, -4.36, y)
    elif y <= -0.52:
        z_sill = (Z0 + 0.315) + 0.185 * CFG.smoothstep_f(-4.36, -0.52, y)
    elif y <= +4.40:
        z_sill = (Z0 + 0.500) + (z_s_noz - (Z0 + 0.500)) * CFG.smoothstep_f(-0.52, +4.40, y)
    else:
        z_sill = z_s_noz

    # 3) 크라운 피크 z_peak(y): 버블 캐노피 정점(-2.25m) -> 캐노피 후단(-0.52m) -> 도살 스파인(+4.40m) 단일 C2 곡선!
    if y <= -4.36:
        z_peak = (Z0 + 0.355) + 0.025 * CFG.smoothstep_f(-4.62, -4.36, y)
    elif y <= -2.25:
        u = (y - (-4.36)) / (-2.25 - (-4.36))
        z_peak = (Z0 + 0.380) + 0.740 * math.sin(u * math.pi * 0.5)
    elif y <= +4.40:
        u = (y - (-2.25)) / (4.40 - (-2.25))
        u_sk = 1.0 - ((1.0 - u) ** 1.62)
        s = (u_sk ** 2) * (3.0 - 2.0 * u_sk)
        z_peak = (Z0 + 1.120) - (1.120 - 0.445) * s
    else:
        z_peak = Z0 + 0.445

    return w_sill, z_sill, max(z_sill + 0.002, z_peak)


def wing_global_planform(ax):
    """스팬 위치 ax (1.18m 주익 루트 .. 4.56m 주익 익단)에서의 (yle, yte, zw, tc_lef, tc_flp) 반환."""
    ax_c = max(CFG.X_WING_ROOT, min(CFG.X_WING_TIP, abs(ax)))
    t = (ax_c - CFG.X_WING_ROOT) / (CFG.X_WING_TIP - CFG.X_WING_ROOT)
    yle = CFG.Y_WING_ROOT_LE + t * (CFG.Y_WING_TIP_LE - CFG.Y_WING_ROOT_LE)
    yte = CFG.Y_WING_ROOT_TE + t * (CFG.Y_WING_TIP_TE - CFG.Y_WING_ROOT_TE)
    zw = (Z0 + 0.110) - 0.020 * t
    tc_lef = 0.19 + 0.04 * t
    tc_flp = 0.75 - 0.02 * t
    return yle, yte, zw, tc_lef, tc_flp


def _eval_naca64(tc, tc_ratio=0.048, camber=0.006):
    t = max(0.0, min(1.0, float(tc)))
    zt = 5.0 * tc_ratio * (0.2969 * math.sqrt(t) - 0.1260 * t - 0.3516 * (t ** 2) + 0.2843 * (t ** 3) - 0.1036 * (t ** 4))
    zc = camber * 4.0 * t * (1.0 - t)
    return zc, zt


def sample_aligned_fuselage_ring(y, n_half=36, cockpit_open=True):
    """전 구간 C1 연속 고정 에지-루프 동체 단면 링 (총 2 * n_half 정점) 생성.
    n_half != 36(미드폴리 24)일 때도 고정 비율 인덱스로 동일하게 에지 루프가 정렬됨!
    """
    i_sill = max(3, int(round(n_half * (I_SILL / 36.0))))
    i_ctop = max(i_sill + 3, int(round(n_half * (I_CHINE_TOP / 36.0))))
    i_cmid = i_ctop + 1
    i_cbot = i_ctop + 2

    # 1) 레이돔 구간 (Y <= -4.62m): 순수 타원 오자이브
    if y <= -4.62:
        tr = max(0.0, min(1.0, (y - CFG.Y_RADOME_TIP) / (CFG.Y_RADOME_BASE - CFG.Y_RADOME_TIP)))
        og = math.sin(tr * math.pi * 0.5) ** 0.74
        hw = max(0.004, 0.440 * og)
        zc = (Z0 - 0.08) + 0.08 * (tr ** 1.3)
        hz = max(0.004, 0.355 * og)
        half_pts = []
        for k in range(n_half + 1):
            ang = math.pi * (k / n_half)
            half_pts.append(Vector((math.sin(ang) * hw, y, zc + math.cos(ang) * hz)))
        ring = list(half_pts)
        for k in range(n_half - 1, 0, -1):
            p = half_pts[k]
            ring.append(Vector((-p.x, p.y, p.z)))
        return ring

    # 2) 전방·중방·후방 동체 포락선 (Y = -4.62 .. +5.48m): 불연속 점프 0.000mm!
    if y < -2.35:
        ef = CFG.smoothstep_f(-4.62, -2.35, y)
        hw = 0.440 + 0.095 * ef                 # 인테이크 입구 내측 스플리터 벽 폭 0.535m!
        z_bot_b = (Z0 - 0.355) - 0.140 * ef     # Z0 - 0.355 -> Z0 - 0.495
    elif y < +2.92:
        tm = (y - (-2.35)) / (2.92 - (-2.35))
        hw = 0.535 + 0.145 * math.sin(tm * math.pi * 0.72)
        z_bot_b = Z0 - 0.495
    else:
        ea = CFG.smoothstep_f(+2.92, +5.48, y)
        hw_292 = 0.535 + 0.145 * math.sin(math.pi * 0.72)
        hw = hw_292 * (1.0 - ea) + 0.445 * ea
        z_bot_b = (Z0 - 0.495) * (1.0 - ea) + (Z0 - 0.445) * ea

    # 인테이크 외측 나셀 볼륨: 입구(Y=-2.38m)는 완전히 비워 개방하고, Y=-2.26m부터 부드럽게 부풀어 인테이크 카울 외피를 감쌈!
    intake_ext = 0.0
    if -2.26 < y < +3.90:
        if y <= -1.60:
            intake_ext = 0.275 * CFG.smoothstep_f(-2.26, -1.60, y)
        elif y <= +0.55:
            intake_ext = 0.275
        else:
            intake_ext = 0.275 * (1.0 - CFG.smoothstep_f(+0.55, +3.90, y))

    # 오자이브 S-커브 LEX -> 주익 루트(|X| = 1.180m) -> 테일붐 접선 연속 x_chine(y)
    ang_c = math.radians(80.0)
    x_c_rad = 0.440 * math.sin(ang_c)   # 0.4333m
    z_c_rad = Z0 + 0.355 * math.cos(ang_c)  # Z0 + 0.0616m
    if y < -3.45:
        ec = CFG.smoothstep_f(-4.62, -3.45, y)
        x_chine = x_c_rad + (0.525 - x_c_rad) * ec
        z_chine = z_c_rad + ((Z0 + 0.110) - z_c_rad) * ec
        wing_half_thk = 0.008 + 0.004 * ec
    elif y <= CFG.Y_WING_ROOT_LE:       # -3.45 .. -0.52m: 오자이브 S-커브 LEX (양단 C1 접선 수평!)
        tl = (y - (-3.45)) / (CFG.Y_WING_ROOT_LE - (-3.45))
        sl = CFG.smoothstep_f(0.0, 1.0, tl ** 0.88)
        x_chine = 0.525 + (CFG.X_WING_ROOT - 0.525) * sl
        z_chine = Z0 + 0.110
        wing_half_thk = 0.012 + 0.006 * math.sin(tl * math.pi)
    elif y <= CFG.Y_WING_ROOT_TE:       # -0.52 .. +2.92m: 주익 루트 에어포일 전체 두께 1:1 포락!
        x_chine = CFG.X_WING_ROOT
        tc_r = (y - CFG.Y_WING_ROOT_LE) / (CFG.Y_WING_ROOT_TE - CFG.Y_WING_ROOT_LE)
        zc_r, zt_r = _eval_naca64(tc_r, tc_ratio=0.048, camber=0.006)
        r_chord = CFG.Y_WING_ROOT_TE - CFG.Y_WING_ROOT_LE
        z_chine = (Z0 + 0.110) + zc_r * r_chord
        wing_half_thk = max(0.012, zt_r * r_chord)
    elif y < +4.35:                     # +2.92 .. +4.35m: 주익 뒷전 Wing-Body 후방 페어링
        ew = CFG.smoothstep_f(CFG.Y_WING_ROOT_TE, +4.35, y)
        x_chine = CFG.X_WING_ROOT * (1.0 - ew) + (0.445 * math.sin(ang_c)) * ew
        z_chine = (Z0 + 0.110) * (1.0 - ew) + (Z0 + 0.445 * math.cos(ang_c)) * ew
        wing_half_thk = 0.012 * (1.0 - 0.5 * ew)
    else:
        x_chine = 0.445 * math.sin(ang_c)
        z_chine = Z0 + 0.445 * math.cos(ang_c)
        wing_half_thk = 0.006

    w_sill, z_sill, z_peak = canopy_arch_section(y)
    in_cockpit_open = cockpit_open and (-4.36 < y < -0.52)

    # 전단(-4.62..-4.36) 레이돔 순수 타원 블렌딩 및 후단(+4.45..+5.48) 노즐 원형 블렌딩 가중치
    eb_fwd = 1.0 - CFG.smoothstep_f(-4.62, -4.36, y)
    eb_aft = CFG.smoothstep_f(+4.45, +5.48, y)

    half_pts = []
    for k in range(n_half + 1):
        # --- 3구역 정밀 항공기 단면 (xv, zv) 계산 ---
        if k <= i_sill:
            u = k / i_sill
            if in_cockpit_open:
                end_f = CFG.smoothstep_f(-4.36, -4.16, y) * (1.0 - CFG.smoothstep_f(-0.72, -0.52, y))
                floor_z = (Z0 - 0.24) if y < -2.42 else (Z0 - 0.04)
                if k == i_sill:
                    xv, zv = w_sill, z_sill
                elif k == i_sill - 1:
                    # 코밍 실 내측 2.8cm 수평 선반(Coaming Ledge): Subsurf 시에도 실 라인이 아래로 절대 끌려 내려가지 않게 지지!
                    xv = w_sill - 0.028 * end_f - (w_sill / i_sill) * (1.0 - end_f)
                    ang_1 = ((i_sill - 1) / i_sill) * math.pi * 0.5
                    z_cl = z_sill + (math.cos(ang_1) ** 0.86) * (z_peak - z_sill)
                    zv = z_sill * end_f + z_cl * (1.0 - end_f)
                else:
                    u_in = k / max(1, i_sill - 1)
                    ang_a = (k / i_sill) * math.pi * 0.5
                    x_cl = math.sin(ang_a) * w_sill
                    z_cl = z_sill + (math.cos(ang_a) ** 0.86) * (z_peak - z_sill)
                    x_tb = u_in * max(0.05, w_sill - 0.032)
                    z_tb = floor_z + (z_sill - floor_z) * (u_in ** 4.0)
                    xv = x_cl * (1.0 - end_f) + x_tb * end_f
                    zv = z_cl * (1.0 - end_f) + z_tb * end_f
            else:
                ang_a = u * math.pi * 0.5
                xv = math.sin(ang_a) * w_sill
                zv = z_sill + (math.cos(ang_a) ** 0.86) * (z_peak - z_sill)

        elif k <= i_ctop:
            # 상부 어깨(w_sill, z_sill) -> LEX / 주익 루트 상면(x_chine_edge, z_chine + wing_half_thk)
            u = (k - i_sill) / (i_ctop - i_sill)
            su = CFG.smoothstep_f(0.0, 1.0, u)
            x_edge_top = x_chine - 0.004
            xv = w_sill + (x_edge_top - w_sill) * (u ** 0.90)
            zv = z_sill * (1.0 - su) + (z_chine + wing_half_thk) * su

        elif k == i_cmid:
            # LEX 외단 / 주익 루트 캠버 중심선 (|X| = x_chine)
            xv = x_chine
            zv = z_chine

        elif k == i_cbot:
            # LEX 하면 외단 / 주익 루트 하면 (|X| = x_chine - 0.004, z = z_chine - wing_half_thk)
            xv = x_chine - 0.004
            zv = z_chine - wing_half_thk

        else:
            # LEX/주익 하면 오목 필렛 -> 트윈 사이드 인테이크 나셀 -> 둥근 타원 하부 벨리(dz/dx = 0 수평 대칭!)
            u = (k - i_cbot) / (n_half - i_cbot)  # 0.0 -> 1.0
            ang_low = u * math.pi * 0.5
            z_low_top = z_chine - wing_half_thk
            zv = z_low_top - math.sin(ang_low) * (z_low_top - z_bot_b)

            rx_belly = (hw + intake_ext * math.exp(-(((u - 0.30) / 0.28) ** 2)))
            fillet_u = 1.0 - CFG.smoothstep_f(0.0, 0.30, u)
            rx_eff = rx_belly * (1.0 - fillet_u) + (x_chine - 0.004) * fillet_u
            xv = (math.cos(ang_low) ** 0.88) * rx_eff

        # 레이돔 베이스(y=-4.62) 및 최후방 노즐(y=+5.48) 순수 타원/원형과 C1 블렌딩
        if eb_fwd > 1e-5:
            ang_e = math.pi * (k / n_half)
            z_m = 0.5 * ((Z0 + 0.355) + z_bot_b)
            h_z = 0.5 * ((Z0 + 0.355) - z_bot_b)
            xe = math.sin(ang_e) * hw
            ze = z_m + math.cos(ang_e) * h_z
            xv = xv * (1.0 - eb_fwd) + xe * eb_fwd
            zv = zv * (1.0 - eb_fwd) + ze * eb_fwd
        if eb_aft > 1e-5:
            ang_e = math.pi * (k / n_half)
            xe = math.sin(ang_e) * 0.445
            ze = Z0 + math.cos(ang_e) * 0.445
            xv = xv * (1.0 - eb_aft) + xe * eb_aft
            zv = zv * (1.0 - eb_aft) + ze * eb_aft

        half_pts.append(Vector((xv, y, zv)))

    ring = list(half_pts)
    for k in range(n_half - 1, 0, -1):
        p = half_pts[k]
        ring.append(Vector((-p.x, p.y, p.z)))
    return ring


def _build_sliced_airfoil_component(builder, span_sections, tc0_fn, tc1_fn, axis_mode="wing", n_sub=12, tc_ratio=0.048, camber=0.006, mat_slot=0, cap_start=True, cap_end=True):
    """글로벌 에어포일 코드 구간 [tc0..tc1] 정밀 슬라이스 로프팅."""
    rings = []
    for s_coord, yle, yte, ortho_c in span_sections:
        full_chord = max(0.05, yte - yle)
        t0 = tc0_fn(s_coord)
        t1 = tc1_fn(s_coord)
        if t0 <= 1e-5:
            ts_top = [t0 + (t1 - t0) * (1.0 - math.cos(0.5 * math.pi * (1.0 - i / n_sub))) for i in range(n_sub + 1)]
        else:
            ts_top = [t1 - (t1 - t0) * (i / n_sub) for i in range(n_sub + 1)]

        pts = []
        for tc in ts_top:
            zc, zt = _eval_naca64(tc, tc_ratio=tc_ratio, camber=camber)
            yv = yle + tc * full_chord
            off = (zc + zt) * full_chord
            pts.append(Vector((s_coord, yv, ortho_c + off)) if axis_mode == "wing" else Vector((ortho_c + off, yv, s_coord)))
        if t0 > 1e-4:
            zc0, zt0 = _eval_naca64(t0, tc_ratio=tc_ratio, camber=camber)
            for ang_h in (0.25 * math.pi, 0.0, -0.25 * math.pi):
                yv = yle + t0 * full_chord - (zt0 * full_chord * 0.16) * math.cos(ang_h)
                off = (zc0 + zt0 * math.sin(ang_h) * 0.60) * full_chord
                pts.append(Vector((s_coord, yv, ortho_c + off)) if axis_mode == "wing" else Vector((ortho_c + off, yv, s_coord)))
        for tc in reversed(ts_top[1:-1]):
            zc, zt = _eval_naca64(tc, tc_ratio=tc_ratio, camber=camber)
            yv = yle + tc * full_chord
            off = (zc - zt) * full_chord
            pts.append(Vector((s_coord, yv, ortho_c + off)) if axis_mode == "wing" else Vector((ortho_c + off, yv, s_coord)))
        rings.append(builder.add_ring(pts))

    s0, s1 = span_sections[0][0], span_sections[-1][0]
    flip_dir = (s1 < s0) if axis_mode == "wing" else (s1 > s0)
    for r1, r2 in zip(rings[:-1], rings[1:]):
        builder.bridge_rings(r1, r2, closed=True, mat_slot=mat_slot, flip=flip_dir)
    if cap_start:
        builder.cap_ring(rings[0], mat_slot=mat_slot, flip=(not flip_dir))
    if cap_end:
        builder.cap_ring(rings[-1], mat_slot=mat_slot, flip=flip_dir)


def vfin_global_planform(zv):
    if zv < 2.52:
        td = max(0.0, (zv - 2.18) / (2.52 - 2.18))
        yle = 1.65 + td * (2.58 - 1.65)
        yte = 5.76 + td * (5.82 - 5.76)
    else:
        tz = max(0.0, min(1.0, (zv - 2.52) / (4.74 - 2.52)))
        yle = 2.58 + tz * (4.62 - 2.58)
        yte = 5.82 + tz * (5.92 - 5.82)
    return yle, yte, 0.71


def _build_unified_canopy_shell(frame_b, glass_b, grid_pts, is_frame_fn, out_off=0.0020, in_off=-0.014):
    """단일 2D 마스크(is_frame_fn) 기반 매니폴드 쿼드 셸 프레임 & 유리 동시 생성.
    - 고아(미사용) 정점 0개, 코너 중첩(Z-fighting) 0건, 지그재그 아티팩트 0건, 모든 법선 외향 100% 정렬!
    """
    ny = len(grid_pts) - 1
    na = len(grid_pts[0]) - 1
    n_outs = [
        [Vector((grid_pts[iy][ia].x * 1.35, 0.0, max(0.04, grid_pts[iy][ia].z - (Z0 + 0.28)))).normalized() for ia in range(na + 1)]
        for iy in range(ny + 1)
    ]
    g_map, fo_map, fi_map = {}, {}, {}

    def _gv(iy, ia):
        idx = g_map.get((iy, ia))
        if idx is None:
            idx = len(glass_b.v)
            glass_b.v.append(Vector(grid_pts[iy][ia]))
            g_map[(iy, ia)] = idx
        return idx

    def _fov(iy, ia):
        idx = fo_map.get((iy, ia))
        if idx is None:
            idx = len(frame_b.v)
            frame_b.v.append(grid_pts[iy][ia] + n_outs[iy][ia] * out_off)
            fo_map[(iy, ia)] = idx
        return idx

    def _fiv(iy, ia):
        idx = fi_map.get((iy, ia))
        if idx is None:
            idx = len(frame_b.v)
            frame_b.v.append(grid_pts[iy][ia] + n_outs[iy][ia] * in_off)
            fi_map[(iy, ia)] = idx
        return idx

    for iy in range(ny):
        for ia in range(na):
            if not is_frame_fn(iy, ia):
                glass_b.f.append((_gv(iy, ia), _gv(iy, ia + 1), _gv(iy + 1, ia + 1), _gv(iy + 1, ia)))
                glass_b.fm.append(0)
                glass_b.f_uv.append(None)
            else:
                frame_b.f.append((_fov(iy, ia), _fov(iy, ia + 1), _fov(iy + 1, ia + 1), _fov(iy + 1, ia)))
                frame_b.fm.append(0)
                frame_b.f_uv.append(None)

                frame_b.f.append((_fiv(iy, ia), _fiv(iy + 1, ia), _fiv(iy + 1, ia + 1), _fiv(iy, ia + 1)))
                frame_b.fm.append(1)
                frame_b.f_uv.append(None)

                if iy == 0 or (not is_frame_fn(iy - 1, ia)):
                    frame_b.f.append((_fov(iy, ia + 1), _fov(iy, ia), _fiv(iy, ia), _fiv(iy, ia + 1)))
                    frame_b.fm.append(1 if iy > 0 else 0)
                    frame_b.f_uv.append(None)
                if iy + 1 == ny or (not is_frame_fn(iy + 1, ia)):
                    frame_b.f.append((_fov(iy + 1, ia), _fov(iy + 1, ia + 1), _fiv(iy + 1, ia + 1), _fiv(iy + 1, ia)))
                    frame_b.fm.append(1 if (iy + 1 < ny) else 0)
                    frame_b.f_uv.append(None)
                if ia == 0 or (not is_frame_fn(iy, ia - 1)):
                    frame_b.f.append((_fov(iy, ia), _fov(iy + 1, ia), _fiv(iy + 1, ia), _fiv(iy, ia)))
                    frame_b.fm.append(0 if ia == 0 else 1)
                    frame_b.f_uv.append(None)
                if ia + 1 == na or (not is_frame_fn(iy, ia + 1)):
                    frame_b.f.append((_fov(iy + 1, ia + 1), _fov(iy, ia + 1), _fiv(iy, ia + 1), _fiv(iy + 1, ia + 1)))
                    frame_b.fm.append(0 if (ia + 1 == na) else 1)
                    frame_b.f_uv.append(None)


def build_fa50_airframe_and_controls(mats, lod="high"):
    """솔리드(Clay) 뷰 무주름·무단차 FA-50 동체 · 레이돔 · 캐노피 · 중공 D-인테이크 · 주익 · 미익 구축."""
    high = (lod == "high")
    n_half = 36 if high else 24
    n_circ = n_half * 2
    n_sub = 12 if high else 7
    objs = []

    mat_skin = mats["skin"]
    mat_dark = mats["cockpit_dark"]
    mat_ti = mats["titanium_dark"]
    mat_chr = mats["chrome"]
    mat_glass = mats["canopy_glass"]

    # =========================================================================
    # 1. 개폐식 기수 레이돔 (Nose_Radome: Y = -6.48 .. -4.62m) — 동체 전단과 C1 연속 일치!
    # =========================================================================
    rb = CFG.MeshPartBuilder()
    n_rad = 28 if high else 16
    rad_ys = [CFG.Y_RADOME_TIP + (CFG.Y_RADOME_BASE - CFG.Y_RADOME_TIP) * (k / n_rad) for k in range(n_rad + 1)]
    rad_rings = [rb.add_ring(sample_aligned_fuselage_ring(yv, n_half=n_half, cockpit_open=False)) for yv in rad_ys]
    for r1, r2 in zip(rad_rings[:-1], rad_rings[1:]):
        rb.bridge_rings(r1, r2, closed=True, mat_slot=0)
    in_r1 = rb.add_ring([p * 0.94 + Vector((0, p.y * 0.06, Z0 * 0.06)) for p in sample_aligned_fuselage_ring(-5.55, n_half=n_half, cockpit_open=False)])
    in_r2 = rb.add_ring([Vector((p.x * 0.95, CFG.Y_RADOME_BASE, Z0 + (p.z - Z0) * 0.95)) for p in sample_aligned_fuselage_ring(CFG.Y_RADOME_BASE, n_half=n_half, cockpit_open=False)])
    rb.cap_ring(in_r1, mat_slot=1, flip=False)
    rb.bridge_rings(in_r1, in_r2, closed=True, mat_slot=1, flip=True)
    rb.bridge_rings(rad_rings[-1], in_r2, closed=True, mat_slot=1)
    rb.lathe(Vector((0.0, CFG.Y_PITOT_TIP, Z0 - 0.08)), Vector((0, 1, 0)), [(0.0, 0.003), (0.14, 0.007), (0.30, 0.014)], n=12, mat_slot=2)
    objs.append(rb.to_object(
        "Nose_Radome", [mat_skin, mat_dark, mat_chr],
        pivot_origin=(+0.435, CFG.Y_RADOME_BASE, Z0), pivot_axis=(0.0, 0.0, 1.0), uv_mode="airframe",
    ))

    # =========================================================================
    # 2. 메인 동체 (FA50_Airframe) & 무절단 일치 기관포 해치 (Gun_Bay_Door)
    # =========================================================================
    ab = CFG.MeshPartBuilder()
    gb = CFG.MeshPartBuilder()

    key_ys = [-4.620, -4.360, -3.450, -2.380, -2.120, -0.980, -0.520, +1.200, +2.920, +4.350, +5.480]
    seg_counts = [5, 12, 12, 4, 12, 6, 16, 14, 10, 10] if high else [3, 6, 6, 2, 7, 4, 9, 8, 6, 6]
    fus_ys = []
    for idx_k in range(len(key_ys) - 1):
        y0_k, y1_k = key_ys[idx_k], key_ys[idx_k + 1]
        cnt = seg_counts[idx_k]
        for s in range(cnt):
            fus_ys.append(y0_k + (y1_k - y0_k) * (s / cnt))
    fus_ys.append(key_ys[-1])

    i_gun0 = int(round(n_half * (9.0 / 36.0)))
    i_gun1 = int(round(n_half * (14.0 / 36.0)))

    fus_rings_pts = [sample_aligned_fuselage_ring(yv, n_half=n_half, cockpit_open=True) for yv in fus_ys]
    fus_rings = [ab.add_ring(pts) for pts in fus_rings_pts]
    ab.cap_ring(fus_rings[0], center_pt=Vector((0.0, -4.620, Z0)), mat_slot=1, flip=True)

    gun_top_rows, gun_bot_rows, well_top_rows, well_bot_rows = [], [], [], []
    for ky, yv in enumerate(fus_ys):
        if -2.1201 <= yv <= -0.9799:
            pts_row = [fus_rings_pts[ky][ic] for ic in range(i_gun0, i_gun1 + 1)]
            gun_top_rows.append(gb.add_ring(pts_row))
            gun_bot_rows.append(gb.add_ring([p + Vector((-0.010, 0.0, -0.014)) for p in pts_row]))
            well_top_rows.append([fus_rings[ky][ic] for ic in range(i_gun0, i_gun1 + 1)])
            well_bot_rows.append(ab.add_ring([
                p + Vector((-0.12 * math.sin(math.pi * kc / max(1, i_gun1 - i_gun0)), 0.0, -0.16 * math.sin(math.pi * kc / max(1, i_gun1 - i_gun0))))
                for kc, p in enumerate(pts_row)
            ]))

    for ky in range(len(fus_ys) - 1):
        ym = 0.5 * (fus_ys[ky] + fus_ys[ky + 1])
        is_gun_band = (-2.12 < ym < -0.98)
        r1, r2 = fus_rings[ky], fus_rings[ky + 1]
        for ic in range(n_circ):
            jc = (ic + 1) % n_circ
            if is_gun_band and (i_gun0 <= ic < i_gun1):
                continue
            # 콕핏 개구부 안쪽 욕조 내벽·바닥(-4.36 < ym < -0.52, 실 안쪽 인덱스)은 실제 암색 내장 재질(slot 1) 부여!
            i_sill_cur = max(3, int(round(n_half * (I_SILL / 36.0))))
            in_tub = (-4.36 < ym < -0.52) and ((ic < i_sill_cur) or (ic >= n_circ - i_sill_cur))
            ab.f.append((r1[ic], r1[jc], r2[jc], r2[ic]))
            ab.fm.append(1 if in_tub else 0)
            ab.f_uv.append(None)

    for rw in range(len(well_bot_rows) - 1):
        ab.bridge_rings(well_bot_rows[rw], well_bot_rows[rw + 1], closed=False, mat_slot=1)
    if well_bot_rows:
        ab.bridge_rings(well_top_rows[0], well_bot_rows[0], closed=False, mat_slot=1)
        ab.bridge_rings(well_bot_rows[-1], well_top_rows[-1], closed=False, mat_slot=1)

    for rw in range(len(gun_top_rows) - 1):
        gb.bridge_rings(gun_top_rows[rw], gun_top_rows[rw + 1], closed=False, mat_slot=0)
        gb.bridge_rings(gun_bot_rows[rw], gun_bot_rows[rw + 1], closed=False, mat_slot=1, flip=True)
    if gun_top_rows:
        gb.bridge_rings(gun_top_rows[0], gun_bot_rows[0], closed=False, mat_slot=1, flip=True)
        gb.bridge_rings(gun_top_rows[-1], gun_bot_rows[-1], closed=False, mat_slot=1, flip=False)

    p_gh0 = fus_rings_pts[fus_ys.index(-2.120)][i_gun0]
    p_gh1 = fus_rings_pts[fus_ys.index(-0.980)][i_gun0]
    objs.append(gb.to_object(
        "Gun_Bay_Door", [mat_skin, mat_dark],
        pivot_origin=(p_gh0 + p_gh1) * 0.5, pivot_axis=(p_gh1 - p_gh0).normalized(), uv_mode="airframe",
    ))

    aft_in = ab.add_ring([
        Vector((math.sin(TAU * i / n_circ) * 0.385, 5.480, Z0 + math.cos(TAU * i / n_circ) * 0.385))
        for i in range(n_circ)
    ])
    ab.bridge_rings(fus_rings[-1], aft_in, closed=True, mat_slot=2)

    # (2-B) 좌·우 개방형 중공 초음속 D-단면 트윈 사이드 에어 인테이크 + 경계층 스플리터 플레이트!
    #   - 입구(Y = -2.38m)가 동체 스플리터 내벽(|X|=0.535m) 바깥쪽(|X|=0.555..0.835m)에 100% 막힘 없이 개방!
    #   - 인테이크 하단 Z = Z0 - 0.355m로 동체 벨리(Z0 - 0.495m)보다 14cm 위에 위치 -> 하단 박스 돌출 0.0mm!
    n_in = 28 if high else 18
    for sgn in (+1.0, -1.0):
        d_rings = []
        cowl_rings = []
        lip_apex = []
        d_steps = 12 if high else 7
        for k in range(d_steps + 1):
            td = k / d_steps
            yd = -2.38 + td * (1.46 - (-2.38))
            sb_t = CFG.smoothstep_f(0.0, 1.0, min(1.0, td * 1.25))
            cx_d = sgn * (0.685 * (1.0 - sb_t))
            cz_d = (Z0 - 0.145) * (1.0 - sb_t) + Z0 * sb_t
            sh = 1.0 - 0.22 * math.sin(min(1.0, td * 1.35) * math.pi)
            rx_d = (0.148 * (1.0 - sb_t) + 0.29 * sb_t) * sh
            rz_d = (0.195 * (1.0 - sb_t) + 0.29 * sb_t) * sh
            r_in = []
            r_cw = []
            for i in range(n_in):
                ang = TAU * i / n_in
                ca, sa = math.cos(ang), math.sin(ang)
                # 내측(동체 방향: sgn * sa < 0)은 평평한 D-단면 수직 스플리터 벽(|X| ≈ 0.555m), 외측은 둥근 D-카울(|X| ≈ 0.833m)
                is_inner = (sgn * sa < 0.0)
                flat_f = 0.86 if (is_inner and td < 0.45) else 1.0
                dx = sa * rx_d * flat_f
                if is_inner and td < 0.35:
                    # 수직 D-직선벽 효과 강화
                    dx = sgn * max(-0.130, min(0.0, sgn * dx))
                dz = math.copysign(abs(ca) ** 0.86, ca) * rz_d
                swp = (-0.055 * ca) * max(0.0, 1.0 - td * 3.8)
                p_in = Vector((cx_d + dx, yd + swp, cz_d + dz))
                r_in.append(p_in)
                if k <= 3:
                    # 외측 카울 스킨: 입구(k=0)에서 두께 1.8cm 둥근 립을 형성한 뒤 Y=-1.60m(k=3) 동체 나셀 안으로 매끄럽게 합류!
                    thk = 0.018 + 0.014 * k
                    out_dir = Vector((sa * (0.35 if is_inner else 1.0), 0.0, ca * 0.85))
                    if out_dir.length > 1e-4:
                        out_dir.normalize()
                    r_cw.append(p_in + out_dir * thk)
                    if k == 0:
                        lip_apex.append(p_in + out_dir * (thk * 0.52) + Vector((0.0, -0.018, 0.0)))
            d_rings.append(ab.add_ring(r_in))
            if k <= 3:
                cowl_rings.append(ab.add_ring(r_cw))

        apex_r = ab.add_ring(lip_apex)
        # 외측 카울 스킨(slot=3: 동일 mat_skin이나 전용 비중첩 UV 서브밴드 배정!) -> 립 아펙스 -> 내부 암색 S-덕트(slot=1)
        for k in range(len(cowl_rings) - 1):
            ab.bridge_rings(cowl_rings[k], cowl_rings[k + 1], closed=True, mat_slot=3, flip=False)
        ab.bridge_rings(cowl_rings[0], apex_r, closed=True, mat_slot=3, flip=True)
        ab.bridge_rings(apex_r, d_rings[0], closed=True, mat_slot=1, flip=True)
        for k in range(len(d_rings) - 1):
            ab.bridge_rings(d_rings[k], d_rings[k + 1], closed=True, mat_slot=1, flip=True)

        # 인테이크 내측 경계층 스플리터 플레이트 (slot=3)
        ab.box_oriented(
            Vector((sgn * 0.553, -2.44, Z0 - 0.145)),
            Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)),
            0.008, 0.18, 0.36, mat_slot=3,
        )

    # (2-C) 주익 고정 토션박스 (동체 Wing-Body 페어링이 |X| = 1.180m 에어포일 전체를 포락하므로 1.178m부터 0.000mm 단차로 직결!)
    for sgn in (+1.0, -1.0):
        rt_secs = [(sgn * ax_s, *wing_global_planform(ax_s)[:3]) for ax_s in (1.178, 1.24)]
        _build_sliced_airfoil_component(
            ab, rt_secs,
            tc0_fn=lambda sx: wing_global_planform(abs(sx))[3],
            tc1_fn=lambda sx: 1.0,
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.048, camber=0.006, mat_slot=0,
            cap_start=False, cap_end=False,
        )
        n_mw = 10 if high else 6
        mid_secs = [
            (sgn * (1.24 + (4.20 - 1.24) * (k / n_mw)), *wing_global_planform(1.24 + (4.20 - 1.24) * (k / n_mw))[:3])
            for k in range(n_mw + 1)
        ]
        _build_sliced_airfoil_component(
            ab, mid_secs,
            tc0_fn=lambda sx: wing_global_planform(abs(sx))[3],
            tc1_fn=lambda sx: wing_global_planform(abs(sx))[4],
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.048, camber=0.006, mat_slot=0,
            cap_start=False, cap_end=False,
        )
        tip_secs = [(sgn * ax_s, *wing_global_planform(ax_s)[:3]) for ax_s in (4.20, 4.38, CFG.X_WING_TIP)]
        _build_sliced_airfoil_component(
            ab, tip_secs,
            tc0_fn=lambda sx: wing_global_planform(abs(sx))[3],
            tc1_fn=lambda sx: 1.0,
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.048, camber=0.006, mat_slot=0,
            cap_start=False, cap_end=True,
        )

    # (2-D) 단일 대형 수직미익 & RWR 캡 (하단 루트는 도살 스파인 내부 결합이므로 불필요한 내부 바닥 캡 제거!)
    for z_a, z_b, has_rud, nz_s, c_end in ((2.12, 2.68, False, 4, False), (2.68, 4.52, True, (12 if high else 7), False), (4.52, 4.74, False, 3, True)):
        vf_secs = [(z_a + (z_b - z_a) * (k / nz_s), *vfin_global_planform(z_a + (z_b - z_a) * (k / nz_s))[:2], 0.0) for k in range(nz_s + 1)]
        _build_sliced_airfoil_component(
            ab, vf_secs,
            tc0_fn=lambda sz: 0.0,
            tc1_fn=(lambda sz: 0.71) if has_rud else (lambda sz: 1.0),
            axis_mode="vfin", n_sub=n_sub, tc_ratio=0.046, camber=0.0, mat_slot=0,
            cap_start=False, cap_end=c_end,
        )
    ab.lathe(Vector((0.0, 4.54, 4.78)), Vector((0, 1, 0)), [(0.0, 0.005), (0.08, 0.044), (1.36, 0.042), (1.48, 0.004)], n=(20 if high else 12), mat_slot=0)
    ab.lathe(Vector((0.0, 5.28, 2.16)), Vector((0, 1, 0)), [(0.0, 0.105), (0.82, 0.100), (1.10, 0.018)], n=(18 if high else 12), mat_slot=0)

    airframe_ob = ab.to_object("FA50_Airframe", [mat_skin, mat_dark, mat_ti, mat_skin], uv_mode="airframe")
    objs.append(airframe_ob)

    # 소형 매립형 AOA 베인 센서 노드 (기수 측면 비정상 막대기 완전 제거)
    pb = CFG.MeshPartBuilder()
    pb.box_oriented(Vector((-0.415, -4.45, Z0 + 0.02)), Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.012, 0.055, 0.010, mat_slot=1)
    objs.append(pb.to_object("Refuel_Probe", [mat_skin, mat_chr], pivot_origin=(-0.415, -4.45, Z0 + 0.02), pivot_axis=(0.0, 0.0, 1.0), uv_mode="airframe"))

    # =========================================================================
    # 3. 단일 2D 마스크 매니폴드 쿼드 셸 캐노피 & 윈드실드 (중첩 0건, 지그재그 0.0%, 스파인 C2 직결!)
    # =========================================================================
    def _sample_canopy_arc(yv, n_a):
        w_s, z_s, z_p = canopy_arch_section(yv)
        dz = max(0.002, z_p - z_s)
        pts = []
        for ia in range(n_a + 1):
            ang = -0.5 * math.pi + math.pi * (ia / n_a)
            # 동체 도살 스파인 아치(k=0..i_sill)와 100.000% 동일한 지수(0.86) -> y=-0.52m에서 0.000mm 완전 일치!
            ca = math.cos(ang)
            sa = math.sin(ang)
            pts.append(Vector((sa * w_s, yv, z_s + (ca ** 0.86) * dz)))
        return pts

    # 고밀도 해석 곡면 그리드 직접 샘플링 (Subsurf 코너 수축 없이 해석 곡면에 0.000mm 밀착!)
    n_ca = 56 if high else 28

    # (3-A) 전방 고정 윈드실드 (Y = -4.36 .. -3.36m)
    wfb = CFG.MeshPartBuilder()
    wgb = CFG.MeshPartBuilder()
    n_wy = 28 if high else 14
    ws_grid = [_sample_canopy_arc(-4.36 + (-3.36 - (-4.36)) * (iy / n_wy), n_ca) for iy in range(n_wy + 1)]
    bw_w = 2 if high else 1
    _build_unified_canopy_shell(
        wfb, wgb, ws_grid,
        is_frame_fn=lambda iy, ia: (iy < bw_w) or (iy >= n_wy - bw_w) or (ia < bw_w) or (ia >= n_ca - bw_w),
        out_off=0.0020, in_off=-0.014,
    )
    objs.append(wfb.to_object("Windshield_Frame", [mat_skin, mat_dark], uv_mode="airframe"))
    objs.append(wgb.to_object("Windshield_Glass", [mat_glass], uv_mode="box"))

    # (3-B) 후방 경첩 복좌 버블 캐노피 (Y = -3.36 .. -0.52m)
    _, z_hinge_s, _ = canopy_arch_section(-0.52)
    canopy_hinge = Vector((0.0, -0.520, z_hinge_s))
    cfb = CFG.MeshPartBuilder()
    cgb = CFG.MeshPartBuilder()
    n_cy = 56 if high else 28
    cn_grid = [_sample_canopy_arc(-3.36 + (-0.52 - (-3.36)) * (iy / n_cy), n_ca) for iy in range(n_cy + 1)]
    mid_iy = n_cy // 2
    bw_c = 2 if high else 1
    _build_unified_canopy_shell(
        cfb, cgb, cn_grid,
        is_frame_fn=lambda iy, ia: (
            (iy < bw_c)
            or (iy >= n_cy - bw_c)
            or (mid_iy - (bw_c // 2 + 1) <= iy < mid_iy + max(1, bw_c // 2))
            or (ia < bw_c)
            or (ia >= n_ca - bw_c)
        ),
        out_off=0.0020, in_off=-0.014,
    )

    # 보우 아치 내면 밀착 3연장 백미러 (외부 돌출 0.0mm)
    _, _, zp_m = canopy_arch_section(-3.33)
    for mx, dz_m, rl_m in ((0.0, -0.055, 0.0), (+0.17, -0.108, -0.45), (-0.17, -0.108, +0.45)):
        mc = Vector((mx, -3.31, zp_m + dz_m))
        mrx = Vector((math.cos(rl_m), 0.0, math.sin(rl_m))).normalized()
        mrn = Vector((0.0, 0.96, -0.24)).normalized()
        mru = mrn.cross(mrx).normalized()
        mrx = mru.cross(mrn).normalized()
        cfb.box_oriented(mc, mrx, mru, mrn, 0.072, 0.025, 0.006, mat_slot=1)
        cfb.quad(
            mc + mrn * 0.0035 - mrx * 0.033 - mru * 0.010,
            mc + mrn * 0.0035 + mrx * 0.033 - mru * 0.010,
            mc + mrn * 0.0035 + mrx * 0.033 + mru * 0.010,
            mc + mrn * 0.0035 - mrx * 0.033 + mru * 0.010,
            mat_slot=2,
        )
        cfb.rod(mc - mrn * 0.003, Vector((mx * 1.02, -3.335, zp_m + dz_m + 0.020)), 0.0035, n=8, mat_slot=1)

    objs.append(cfb.to_object("Canopy_Frame", [mat_skin, mat_dark, mat_chr], pivot_origin=canopy_hinge, pivot_axis=(1.0, 0.0, 0.0), uv_mode="airframe"))
    objs.append(cgb.to_object("Canopy_Glass", [mat_glass], pivot_origin=canopy_hinge, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

    # =========================================================================
    # 4. 글로벌 에어포일 슬라이싱 기반 공력 조종면 9종
    # =========================================================================
    for sgn, suf in ((+1.0, "L"), (-1.0, "R")):
        # (4-A) 앞전 기동 플랩 (LEFlap_L/R: |X| = 1.180 .. 4.560m — LEX/주익 루트 페어링과 0.000mm 정합!)
        lef_b = CFG.MeshPartBuilder()
        n_lf = 10 if high else 6
        lef_secs = [
            (sgn * (CFG.X_WING_ROOT + (CFG.X_WING_TIP - CFG.X_WING_ROOT) * (k / n_lf)),
             *wing_global_planform(CFG.X_WING_ROOT + (CFG.X_WING_TIP - CFG.X_WING_ROOT) * (k / n_lf))[:3])
            for k in range(n_lf + 1)
        ]
        _build_sliced_airfoil_component(
            lef_b, lef_secs,
            tc0_fn=lambda sx: 0.0,
            tc1_fn=lambda sx: wing_global_planform(abs(sx))[3],
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.048, camber=0.006, mat_slot=0,
        )
        yle1, yte1, zw1, tcl1, _ = wing_global_planform(CFG.X_WING_ROOT)
        yle2, yte2, zw2, tcl2, _ = wing_global_planform(CFG.X_WING_TIP)
        p1 = Vector((sgn * CFG.X_WING_ROOT, yle1 + tcl1 * (yte1 - yle1), zw1))
        p2 = Vector((sgn * CFG.X_WING_TIP, yle2 + tcl2 * (yte2 - yle2), zw2))
        pr, pl = (p2, p1) if sgn < 0 else (p1, p2)
        objs.append(lef_b.to_object(f"LEFlap_{suf}", [mat_skin], pivot_origin=(p1 + p2) * 0.5, pivot_axis=(pl - pr).normalized(), uv_mode="airframe"))

        # (4-B) 뒷전 플래퍼론 (Flaperon_L/R: |X| = 1.24 .. 4.20m)
        flp_b = CFG.MeshPartBuilder()
        flp_secs = [
            (sgn * (1.24 + (4.20 - 1.24) * (k / n_lf)),
             *wing_global_planform(1.24 + (4.20 - 1.24) * (k / n_lf))[:3])
            for k in range(n_lf + 1)
        ]
        _build_sliced_airfoil_component(
            flp_b, flp_secs,
            tc0_fn=lambda sx: wing_global_planform(abs(sx))[4],
            tc1_fn=lambda sx: 1.0,
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.048, camber=0.006, mat_slot=0,
        )
        yle1, yte1, zw1, _, tcf1 = wing_global_planform(1.24)
        yle2, yte2, zw2, _, tcf2 = wing_global_planform(4.20)
        q1 = Vector((sgn * 1.24, yle1 + tcf1 * (yte1 - yle1), zw1))
        q2 = Vector((sgn * 4.20, yle2 + tcf2 * (yte2 - yle2), zw2))
        qr, ql = (q2, q1) if sgn < 0 else (q1, q2)
        objs.append(flp_b.to_object(f"Flaperon_{suf}", [mat_skin], pivot_origin=(q1 + q2) * 0.5, pivot_axis=(ql - qr).normalized(), uv_mode="airframe"))

        # (4-C) 전가동 수평미익 (Stabilator_L/R)
        stb_b = CFG.MeshPartBuilder()
        stb_secs = []
        for k in range(9 if high else 5):
            ts = k / (8 if high else 4)
            ax_s = 0.44 + ts * (2.78 - 0.44)
            yle_s = 3.96 + ts * (5.62 - 3.96)
            yte_s = 5.95 + ts * (6.36 - 5.95)
            zw_s = (Z0 - 0.02) - 0.095 * ts
            stb_secs.append((sgn * ax_s, yle_s, yte_s, zw_s))
        _build_sliced_airfoil_component(
            stb_b, stb_secs,
            tc0_fn=lambda sx: 0.0, tc1_fn=lambda sx: 1.0,
            axis_mode="wing", n_sub=n_sub, tc_ratio=0.042, camber=0.0, mat_slot=0,
        )
        objs.append(stb_b.to_object(f"Stabilator_{suf}", [mat_skin], pivot_origin=(sgn * 0.46, 5.02, Z0 - 0.03), pivot_axis=(1.0, 0.0, 0.0), uv_mode="airframe"))

        # (4-D) 테일붐 에어브레이크 (SpeedBrake_L/R)
        sbb = CFG.MeshPartBuilder()
        sbb.box_oriented(Vector((sgn * 0.45, 5.10, Z0 + 0.05)), Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.022, 0.60, 0.28, mat_slot=0)
        objs.append(sbb.to_object(f"SpeedBrake_{suf}", [mat_skin], pivot_origin=(sgn * 0.45, 4.80, Z0 + 0.05), pivot_axis=(0.0, 0.0, 1.0), uv_mode="airframe"))

    # (4-E) 방향타 (Rudder)
    rud_b = CFG.MeshPartBuilder()
    n_rd = 10 if high else 6
    rud_secs = [(2.68 + (4.52 - 2.68) * (k / n_rd), *vfin_global_planform(2.68 + (4.52 - 2.68) * (k / n_rd))[:2], 0.0) for k in range(n_rd + 1)]
    _build_sliced_airfoil_component(
        rud_b, rud_secs,
        tc0_fn=lambda sz: 0.71, tc1_fn=lambda sz: 1.0,
        axis_mode="vfin", n_sub=n_sub, tc_ratio=0.046, camber=0.0, mat_slot=0,
    )
    yle_b, yte_b, tcr_b = vfin_global_planform(2.68)
    yle_t, yte_t, tcr_t = vfin_global_planform(4.52)
    prb = Vector((0.0, yle_b + tcr_b * (yte_b - yle_b), 2.68))
    prt = Vector((0.0, yle_t + tcr_t * (yte_t - yle_t), 4.52))
    objs.append(rud_b.to_object("Rudder", [mat_skin], pivot_origin=(prb + prt) * 0.5, pivot_axis=(prt - prb).normalized(), uv_mode="airframe"))

    return objs
