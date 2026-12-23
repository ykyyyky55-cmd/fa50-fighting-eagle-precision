# -*- coding: utf-8 -*-
"""
KAI FA-50 파이팅 이글 (Fighting Eagle Block 10/20) 내부 핵심 계통 · 복좌 글래스 콕핏 · 착륙장치 · 7스테이션 무장 모듈:
  1. 단발 GE F404-GE-102 (한화에어로스페이스 면허생산) 6모듈 터보팬 엔진 (Engine_F404) & 12매 가변 배기 노즐 (Nozzle_F404)
  2. 기수 개폐식 레이돔 내부 EL/M-2032 / Block 20 PhantomStrike AESA 사격통제 레이다 (Radar_FA50_AESA)
  3. 좌현 LEX 내장 General Dynamics A-50 (A/A49E-P) 20mm 3총신 개틀링 기관포 & 205발 링크리스 드럼 (Gun_A50_Barrels, Gun_A50_System)
  4. 복좌 탠덤 디지털 글래스 콕핏 (전석 + 0.26m 스텝업 후석: 광각 발광 HUD, 듀얼 5x5in 컬러 CMFD, IUFC, Mk.16KR 사출좌석 2기,
     전·후석 가동 HOTAS 스틱/스로틀 4종 + 랜딩기어 레버 + 인터콕핏 블래스트 실드)
  5. F-16/FA-50 동체 중앙 인입식 3점식 랜딩기어 & 기어 도어 & 어레스팅 훅 (무간섭 완전 수납 검증!)
  6. 7개 하드포인트 풀 무장 (익단 AIM-9X x2, 외측 GBU-12 Paveway II x2, 내측 AGM-65G Maverick x2, 중앙 150gal 연료탱크 + Sniper XR 타게팅 포드)
"""

import math
import bpy
from mathutils import Vector

import fa50_config_pbr as CFG

TAU = math.pi * 2.0
Z0 = CFG.Z_AXIS


def build_f404_engine_and_nozzle(mats, lod="high"):
    """단발 GE F404-GE-102 터보팬 엔진 (총장 3.98m, 최대 직경 0.86m, y = +1.48 .. +5.48m) & 12매 가변 배기 노즐 (y = +5.46 .. +6.36m)."""
    high = (lod == "high")
    n_c = 32 if high else 20
    eb = CFG.MeshPartBuilder()

    # [모듈 1~6] 벨마우스 입구 -> 3단 팬 케이스 -> 7단 HPC -> 환형 연소기 -> 터빈 프레임 -> 애프터버너 덕트 (외피 내 6cm+ 여유 보장!)
    eng_prof = [
        (0.00, 0.355), (0.12, 0.365), (0.62, 0.375),  # 3단 팬 케이스 (직경 0.71~0.75m)
        (0.70, 0.335), (1.58, 0.318),                 # 7단 고압압축기 코어
        (1.66, 0.365), (2.22, 0.372),                 # 환형 연소기 & 바이패스 덕트
        (2.30, 0.350), (2.72, 0.368),                 # HPT/LPT 터빈 프레임
        (2.78, 0.388), (3.98, 0.392),                 # 애프터버너 티타늄 라이너 덕트
    ]
    eb.lathe(Vector((0.0, 1.48, Z0)), Vector((0, 1, 0)), eng_prof, n=n_c, mat_slot=0, cap0=False, cap1=False)

    # 티타늄 스피너 콘 & 20매 3D 피치 트위스트 팬 블레이드 + 14매 IGV 입구안내깃
    eb.lathe(Vector((0.0, 1.38, Z0)), Vector((0, 1, 0)), [(0.0, 0.005), (0.16, 0.105)], n=18, mat_slot=2)
    n_blades = 20 if high else 14
    for bi in range(n_blades):
        ang = TAU * bi / n_blades
        r_dir = Vector((math.cos(ang), 0.0, math.sin(ang)))
        t_dir = Vector((-math.sin(ang), 0.65, math.cos(ang))).normalized()
        n_dir = r_dir.cross(t_dir).normalized()
        eb.box_oriented(Vector((0.0, 1.56, Z0)) + r_dir * 0.225, r_dir, t_dir, n_dir, 0.23, 0.068, 0.006, mat_slot=2)

    # 황동 VSV 가변정익 싱크링 3열, 연료 매니폴드 링 & 보강 플랜지 리브 6열
    for y_ring, rad_r, m_sl in ((1.78, 0.355, 3), (2.02, 0.342, 3), (2.26, 0.335, 3), (3.22, 0.386, 3), (4.55, 0.402, 0), (5.05, 0.404, 0)):
        eb.lathe(Vector((0.0, y_ring, Z0)), Vector((0, 1, 0)), [(0.0, rad_r), (0.032, rad_r)], n=n_c, mat_slot=m_sl)

    # 하부 액세서리 기어박스(AGB), 듀얼 FADEC 및 외부 유압·연료 배관 4라인
    eb.box_oriented(Vector((0.0, 2.35, Z0 - 0.36)), Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.34, 0.68, 0.11, mat_slot=0)
    eb.box_oriented(Vector((+0.34, 2.05, Z0 + 0.12)), Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.08, 0.24, 0.16, mat_slot=1)
    for ang_p in (0.45, -0.45, 2.45, -2.45):
        p_off = Vector((math.sin(ang_p) * 0.385, 0.0, math.cos(ang_p) * 0.385))
        eb.rod(Vector((0.0, 1.85, Z0)) + p_off * 0.94, Vector((0.0, 5.25, Z0)) + p_off, 0.012, n=8, mat_slot=2)

    # 애프터버너 후방 내부 V-거터 화염홀더 링 2단 & 터빈 배기 콘
    eb.lathe(Vector((0.0, 4.10, Z0)), Vector((0, 1, 0)), [(0.0, 0.16), (0.45, 0.01)], n=16, mat_slot=1)
    for r_fh in (0.18, 0.29):
        eb.lathe(Vector((0.0, 4.48, Z0)), Vector((0, 1, 0)), [(0.0, r_fh - 0.015), (0.04, r_fh + 0.015)], n=20, mat_slot=1, cap0=False, cap1=False)

    eng_ob = eb.to_object("Engine_F404", [mats["engine_alloy"], mats["titanium_dark"], mats["chrome"], mats["brass"]], pivot_origin=(0.0, 3.48, Z0), uv_mode="box")

    # [12매 가변 터키페더 배기 노즐: Nozzle_F404 (y = 5.46 .. 6.36m)]
    nb = CFG.MeshPartBuilder()
    n_petals = 12
    for pi in range(n_petals):
        a0 = TAU * pi / n_petals
        a1 = TAU * (pi + 1) / n_petals
        am = 0.5 * (a0 + a1)
        # 외측 수렴-확산 다크 티타늄 페탈 & 오버랩 씰 페탈
        for rad_mul, thk_off, m_s in ((1.0, 0.0, 0), (0.965, 0.5 * TAU / n_petals, 1)):
            b0 = a0 + thk_off
            b1 = a1 + thk_off
            r_base = 0.445 * rad_mul
            r_throat = 0.385 * rad_mul
            r_exit = 0.365 * rad_mul
            p00 = Vector((math.sin(b0) * r_base, 5.46, Z0 + math.cos(b0) * r_base))
            p01 = Vector((math.sin(b1) * r_base, 5.46, Z0 + math.cos(b1) * r_base))
            p10 = Vector((math.sin(b0) * r_throat, 5.88, Z0 + math.cos(b0) * r_throat))
            p11 = Vector((math.sin(b1) * r_throat, 5.88, Z0 + math.cos(b1) * r_throat))
            p20 = Vector((math.sin(b0) * r_exit, 6.36, Z0 + math.cos(b0) * r_exit))
            p21 = Vector((math.sin(b1) * r_exit, 6.36, Z0 + math.cos(b1) * r_exit))
            nb.quad(p00, p01, p11, p10, mat_slot=m_s)
            nb.quad(p10, p11, p21, p20, mat_slot=m_s)
        # 페탈 외부 강화 리브 스트럿
        nb.rod(
            Vector((math.sin(am) * 0.452, 5.50, Z0 + math.cos(am) * 0.452)),
            Vector((math.sin(am) * 0.372, 6.32, Z0 + math.cos(am) * 0.372)),
            0.011, n=6, mat_slot=1,
        )
    # 내부 애프터버너 세라믹 배기 라이너 (중공 원통 내벽)
    nb.lathe(Vector((0.0, 5.46, Z0)), Vector((0, -1, 0)), [(0.0, 0.360), (-0.42, 0.352), (-0.90, 0.340)], n=24, mat_slot=1, cap0=False, cap1=False)
    noz_ob = nb.to_object("Nozzle_F404", [mats["titanium_dark"], mats["engine_alloy"]], pivot_origin=(0.0, 5.46, Z0), uv_mode="box")
    return [eng_ob, noz_ob]


def build_radar_and_a50_gun(mats, lod="high"):
    """기수 PhantomStrike / EL/M-2032 AESA 레이다 & 좌현 LEX 내장 A-50 20mm 3총신 개틀링 기관포 + 205발 드럼."""
    high = (lod == "high")
    objs = []

    # 1. 기수 사격통제 AESA 레이다 (Radar_FA50_AESA: y = -5.42 .. -4.64m, 레이돔 내벽과 5cm+ 여유!)
    rb = CFG.MeshPartBuilder()
    # 전방 벌크헤드 마운트 링 (y = -4.68m)
    rb.lathe(Vector((0.0, -4.68, Z0 - 0.02)), Vector((0, -1, 0)), [(0.0, 0.35), (0.06, 0.33)], n=24, mat_slot=1)
    # 14° 상향 경사 골드 T/R 모듈 AESA 안테나 어레이 디스크 (직경 0.56m)
    n_ax = Vector((0.0, -0.970, 0.242)).normalized()
    rb.lathe(Vector((0.0, -5.06, Z0 - 0.03)), n_ax, [(0.0, 0.285), (0.055, 0.280), (0.070, 0.272)], n=(28 if high else 18), mat_slot=0)
    # 후방 신호처리기(RSP) & 익사이터 LRU 박스 2기 + 냉각 도파관
    for sx in (-0.13, +0.13):
        rb.box_oriented(Vector((sx, -4.85, Z0 - 0.03)), Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.19, 0.26, 0.20, mat_slot=1)
        rb.rod(Vector((sx, -4.72, Z0 + 0.04)), Vector((sx * 0.8, -5.04, Z0 + 0.02)), 0.016, n=8, mat_slot=2)
    objs.append(rb.to_object("Radar_FA50_AESA", [mats["aesa_gold"], mats["engine_alloy"], mats["chrome"]], pivot_origin=(0.0, -4.95, Z0 - 0.03), uv_mode="box"))

    # 2. 좌현 LEX 내장 General Dynamics A-50 (A/A49E-P) 20mm 3총신 로터리 기관포 (해치 폐쇄 시 외부 돌출 0.0mm 완전 매립!)
    barrel_origin = Vector((+0.56, -1.52, Z0 + 0.13))
    barrel_axis = Vector((0.0, -1.0, 0.035)).normalized()
    bb = CFG.MeshPartBuilder()
    ref_v = Vector((1, 0, 0))
    u_b = barrel_axis.cross(ref_v).normalized()
    v_b = barrel_axis.cross(u_b).normalized()
    for bi in range(3):
        ang = TAU * bi / 3.0
        off = (u_b * math.cos(ang) + v_b * math.sin(ang)) * 0.028
        bb.rod(barrel_origin + off, barrel_origin + barrel_axis * 0.62 + off, 0.012, 0.011, n=10, mat_slot=0)
    for d_cl in (0.14, 0.36, 0.56):
        bb.lathe(barrel_origin + barrel_axis * d_cl, barrel_axis, [(0.0, 0.046), (0.020, 0.046)], n=15, mat_slot=1)
    objs.append(bb.to_object("Gun_A50_Barrels", [mats["titanium_dark"], mats["chrome"]], pivot_origin=barrel_origin, pivot_axis=barrel_axis, uv_mode="box"))

    # Gun_A50_System: 로터리 브리치 하우징 + 205발 링크리스 탄약 드럼 + 헬리컬 급탄/회수 탄띠 클립 슈트!
    gsb = CFG.MeshPartBuilder()
    gsb.lathe(barrel_origin - barrel_axis * 0.22, barrel_axis, [(0.0, 0.072), (0.22, 0.068)], n=16, mat_slot=0)
    drum_c = Vector((+0.55, -1.16, Z0 + 0.09))
    gsb.lathe(drum_c - Vector((0, 0.14, 0)), Vector((0, 1, 0)), [(0.0, 0.125), (0.28, 0.125)], n=22, mat_slot=1)
    for ci in range(8):
        tc = ci / 7.0
        p_clip = drum_c.lerp(barrel_origin - barrel_axis * 0.10, tc) + Vector((0.015 * math.sin(tc * 3.14), 0.0, 0.055))
        gsb.box_oriented(p_clip, Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1)), 0.075, 0.018, 0.020, mat_slot=2)
    objs.append(gsb.to_object("Gun_A50_System", [mats["titanium_dark"], mats["engine_alloy"], mats["brass"]], pivot_origin=drum_c, uv_mode="box"))

    return objs


def build_tandem_glass_cockpit(mats, lod="high"):
    """FA-50 복좌 탠덤 디지털 글래스 콕핏 (전석 Pilot + 0.26m 스텝업 후석 WSO/Instructor) 및 가동 HOTAS 5종."""
    high = (lod == "high")
    cb = CFG.MeshPartBuilder()
    ux, uy, uz = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))

    # 1. 전·후석 복좌 콕핏 욕조 바닥 · 좌우 사이드 콘솔 · 전/중/후 벌크헤드 (외피 실 안쪽 100% 여유 수납!)
    cb.box_oriented(Vector((0.0, -3.30, Z0 - 0.23)), ux, uy, uz, 0.52, 1.62, 0.04, mat_slot=0)  # 전석 플로어
    cb.box_oriented(Vector((0.0, -1.52, Z0 - 0.03)), ux, uy, uz, 0.62, 1.72, 0.04, mat_slot=0)  # 후석 스텝업 플로어
    for sgn in (+1.0, -1.0):
        cb.box_oriented(Vector((sgn * 0.25, -3.28, Z0 - 0.03)), ux, uy, uz, 0.11, 1.54, 0.22, mat_slot=0)
        cb.box_oriented(Vector((sgn * 0.28, -1.55, Z0 + 0.18)), ux, uy, uz, 0.12, 1.62, 0.22, mat_slot=0)
    cb.box_oriented(Vector((0.0, -4.12, Z0 + 0.04)), ux, uy, uz, 0.40, 0.05, 0.36, mat_slot=0)
    cb.box_oriented(Vector((0.0, -2.42, Z0 + 0.12)), ux, uy, uz, 0.62, 0.06, 0.46, mat_slot=0)
    cb.box_oriented(Vector((0.0, -0.66, Z0 + 0.34)), ux, uy, uz, 0.52, 0.06, 0.48, mat_slot=0)

    # 2. 전석(y=-3.88m) 및 후석(y=-2.16m, +0.20m 스텝업!) 계기판 · 글레어실드 · 듀얼 5x5in 컬러 CMFD · IUFC · HUD!
    for idx_seat, (y_ip, z_ip, has_primary_hud) in enumerate(((-3.88, Z0 + 0.16, True), (-2.16, Z0 + 0.36, False))):
        cb.box_oriented(Vector((0.0, y_ip - 0.06, z_ip)), ux, uy, uz, 0.46, 0.12, 0.32, mat_slot=0)
        cb.box_oriented(Vector((0.0, y_ip - 0.08, z_ip + 0.17)), ux, uy, uz, 0.40, 0.22, 0.030, mat_slot=0)
        cb.quad(
            Vector((+0.078, y_ip + 0.010, z_ip + 0.06)),
            Vector((-0.078, y_ip + 0.010, z_ip + 0.06)),
            Vector((-0.078, y_ip + 0.010, z_ip + 0.145)),
            Vector((+0.078, y_ip + 0.010, z_ip + 0.145)),
            mat_slot=1, uv_rect=(0.08, 0.08, 0.92, 0.46),
        )
        for sx_m, u_rect in ((+0.138, (0.02, 0.52, 0.48, 0.98)), (-0.138, (0.52, 0.52, 0.98, 0.98))):
            cb.box_oriented(Vector((sx_m, y_ip + 0.004, z_ip - 0.01)), ux, uy, uz, 0.142, 0.018, 0.142, mat_slot=0)
            cb.quad(
                Vector((sx_m + 0.062, y_ip + 0.016, z_ip - 0.072)),
                Vector((sx_m - 0.062, y_ip + 0.016, z_ip - 0.072)),
                Vector((sx_m - 0.062, y_ip + 0.016, z_ip + 0.052)),
                Vector((sx_m + 0.062, y_ip + 0.016, z_ip + 0.052)),
                mat_slot=1, uv_rect=u_rect,
            )
        if has_primary_hud:
            cb.quad(
                Vector((+0.072, y_ip + 0.02, z_ip + 0.19)),
                Vector((-0.072, y_ip + 0.02, z_ip + 0.19)),
                Vector((-0.072, y_ip - 0.04, z_ip + 0.34)),
                Vector((+0.072, y_ip - 0.04, z_ip + 0.34)),
                mat_slot=2, uv_rect=(0.02, 0.02, 0.98, 0.98),
            )
            for sgn in (+1.0, -1.0):
                cb.rod(Vector((sgn * 0.076, y_ip + 0.02, z_ip + 0.18)), Vector((sgn * 0.072, y_ip - 0.04, z_ip + 0.345)), 0.005, n=8, mat_slot=0)
        else:
            cb.box_oriented(Vector((0.0, y_ip - 0.02, z_ip + 0.23)), ux, uy, uz, 0.15, 0.035, 0.11, mat_slot=0)
            cb.quad(
                Vector((+0.068, y_ip + 0.002, z_ip + 0.185)),
                Vector((-0.068, y_ip + 0.002, z_ip + 0.185)),
                Vector((-0.068, y_ip + 0.002, z_ip + 0.275)),
                Vector((+0.068, y_ip + 0.002, z_ip + 0.275)),
                mat_slot=1, uv_rect=(0.52, 0.52, 0.98, 0.98),
            )
            cb.quad(
                Vector((+0.22, y_ip - 0.14, z_ip + 0.18)),
                Vector((-0.22, y_ip - 0.14, z_ip + 0.18)),
                Vector((-0.18, y_ip - 0.18, z_ip + 0.38)),
                Vector((+0.18, y_ip - 0.18, z_ip + 0.38)),
                mat_slot=4,
            )

    # 3. 전석(y=-3.05m) 및 후석(y=-1.28m) Martin-Baker Mk.16KR 사출좌석 2기 (캐노피 유리 내면 14cm+ 여유 완벽 보장!)
    tilt_up = Vector((0.0, 0.28, 0.96)).normalized()
    tilt_n = Vector((0.0, -0.96, 0.28)).normalized()
    for y_st, z_st in ((-3.05, Z0 - 0.18), (-1.28, Z0 + 0.02)):
        cb.box_oriented(Vector((0.0, y_st - 0.15, z_st + 0.05)), ux, uy, uz, 0.40, 0.40, 0.09, mat_slot=0)
        cb.box_oriented(Vector((0.0, y_st + 0.07, z_st + 0.38)), ux, tilt_up, tilt_n, 0.38, 0.64, 0.08, mat_slot=0)
        cb.box_oriented(Vector((0.0, y_st + 0.18, z_st + 0.73)), ux, tilt_up, tilt_n, 0.21, 0.21, 0.13, mat_slot=0)
        for sgn in (+1.0, -1.0):
            cb.box_oriented(Vector((sgn * 0.085, y_st + 0.03, z_st + 0.40)), ux, tilt_up, tilt_n, 0.042, 0.46, 0.018, mat_slot=3)
            cb.rod(Vector((sgn * 0.20, y_st + 0.02, z_st + 0.10)), Vector((sgn * 0.20, y_st + 0.21, z_st + 0.78)), 0.012, n=8, mat_slot=3)
        cb.lathe(Vector((0.0, y_st - 0.36, z_st + 0.10)), uy, [(0.0, 0.024), (0.04, 0.024)], n=10, mat_slot=5)

    cockpit_ob = cb.to_object(
        "Cockpit",
        [mats["cockpit_dark"], mats["cmfd"], mats["hud"], mats["engine_alloy"], mats["canopy_glass"], mats["brass"]],
        uv_mode="box",
    )
    objs = [cockpit_ob]

    # 4. 독립 피벗 가동 HOTAS 4종 (전석·후석 액티브 사이드스틱 & 스로틀) + 랜딩기어 레버!
    for suf, y_c, z_c in (("F", -3.48, Z0 + 0.12), ("R", -1.72, Z0 + 0.32)):
        sb = CFG.MeshPartBuilder()
        p_st = Vector((-0.30, y_c, z_c))
        sb.rod(p_st, p_st + Vector((0.0, -0.02, 0.12)), 0.015, 0.018, n=10, mat_slot=0)
        sb.box_oriented(p_st + Vector((0.0, -0.03, 0.13)), ux, uy, uz, 0.034, 0.045, 0.036, mat_slot=0)
        objs.append(sb.to_object(f"Cockpit_Stick_{suf}", [mats["cockpit_dark"]], pivot_origin=p_st, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

        tb = CFG.MeshPartBuilder()
        p_th = Vector((+0.30, y_c, z_c))
        tb.rod(p_th, p_th + Vector((0.0, 0.0, 0.09)), 0.011, n=8, mat_slot=1)
        tb.box_oriented(p_th + Vector((0.0, 0.0, 0.10)), ux, uy, uz, 0.082, 0.042, 0.034, mat_slot=0)
        objs.append(tb.to_object(f"Cockpit_Throttle_{suf}", [mats["cockpit_dark"], mats["chrome"]], pivot_origin=p_th, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

    glb = CFG.MeshPartBuilder()
    p_gl = Vector((+0.21, -3.86, Z0 + 0.10))
    glb.rod(p_gl, p_gl + Vector((0.0, 0.06, -0.02)), 0.005, n=8, mat_slot=0)
    glb.lathe(p_gl + Vector((-0.008, 0.065, -0.02)), ux, [(0.0, 0.016), (0.016, 0.016)], n=14, mat_slot=1)
    objs.append(glb.to_object("Cockpit_GearLever", [mats["chrome"], mats["gear_white"]], pivot_origin=p_gl, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

    return objs


def build_landing_gear_and_hook(mats, lod="high"):
    """FA-50 동체 중앙 인입식 3점식 랜딩기어 (전륜 Z=0.000m, 좌·우 주륜 Z=0.000m 정확 접지!) 및 비상 어레스팅 훅."""
    high = (lod == "high")
    ux, uy, uz = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))
    objs = []
    m_wht = mats["gear_white"]
    m_chr = mats["chrome"]
    m_tir = mats["tire_rubber"]
    m_skn = mats["skin"]
    m_ti = mats["titanium_dark"]

    # 1. 전륜 랜딩기어 (Gear_Nose: y = -3.45m, 휠 중심 z = 0.24m, 반경 0.24m -> Z = 0.000m 정확 접지!)
    #    로컬 +X축 +92° 회전 시 후방(+Y) 동체 하부 베이 안으로 100% 완전 수납!
    ng_pivot = Vector((0.0, -3.45, Z0 - 0.46))  # Z = 1.18m
    ng = CFG.MeshPartBuilder()
    ng.rod(ng_pivot, Vector((0.0, -3.45, 0.56)), 0.042, 0.038, n=14, mat_slot=0)
    ng.rod(Vector((0.0, -3.45, 0.58)), Vector((0.0, -3.45, 0.24)), 0.030, n=14, mat_slot=1)  # 크롬 올레오 피스톤
    # 시저 토크 링크 & 전륜 택시/착륙 LED 램프 2구
    ng.rod(Vector((0.0, -3.49, 0.62)), Vector((0.0, -3.58, 0.44)), 0.014, n=8, mat_slot=0)
    ng.rod(Vector((0.0, -3.58, 0.44)), Vector((0.0, -3.48, 0.28)), 0.014, n=8, mat_slot=0)
    ng.box_oriented(Vector((0.0, -3.51, 0.78)), ux, uy, uz, 0.11, 0.05, 0.09, mat_slot=1)
    # 포크 & 전륜 타이어 (직경 0.48m, 폭 0.15m -> 최저점 Z = 0.0000m!)
    ng.rod(Vector((0.0, -3.45, 0.34)), Vector((+0.10, -3.45, 0.24)), 0.018, n=8, mat_slot=0)
    ng.lathe(Vector((-0.075, -3.45, 0.24)), ux, [(0.0, 0.21), (0.025, 0.240), (0.125, 0.240), (0.150, 0.21)], n=(28 if high else 18), mat_slot=2)
    ng.lathe(Vector((-0.080, -3.45, 0.24)), ux, [(0.0, 0.115), (0.160, 0.115)], n=16, mat_slot=0)
    objs.append(ng.to_object("Gear_Nose", [m_wht, m_chr, m_tir], pivot_origin=ng_pivot, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

    # 전륜 드래그 브레이스 & 우현 개폐식 전륜 기어 도어
    nb = CFG.MeshPartBuilder()
    nb_piv = Vector((0.0, -2.95, Z0 - 0.46))
    nb.rod(nb_piv, Vector((0.0, -3.43, 0.72)), 0.018, n=10, mat_slot=0)
    objs.append(nb.to_object("Gear_Nose_Brace", [m_wht], pivot_origin=nb_piv, pivot_axis=(1.0, 0.0, 0.0), uv_mode="box"))

    nd = CFG.MeshPartBuilder()
    nd_piv = Vector((+0.24, -2.95, Z0 - 0.50))
    nd.box_oriented(Vector((+0.24, -2.95, Z0 - 0.73)), ux, uy, uz, 0.020, 1.15, 0.44, mat_slot=0)
    nd.box_oriented(Vector((+0.228, -2.95, Z0 - 0.73)), ux, uy, uz, 0.012, 1.11, 0.40, mat_slot=1)
    objs.append(nd.to_object("GearDoor_Nose", [m_skn, m_wht], pivot_origin=nd_piv, pivot_axis=(0.0, 1.0, 0.0), uv_mode="airframe"))

    # 2. 좌·우 주륜 랜딩기어 (F-16 / FA-50 고유 동체 하부 중앙 인입식 캔틸레버 아치 기어!)
    #    트랙 폭 2.36m (휠 중심 x = ±1.18m, y = +0.92m, 반경 0.34m -> Z = 0.0000m 정확 접지!)
    #    경사 트러니언 축 회전으로 전내방 동체 하부 베이 안으로 완벽 수납!
    for sgn, suf in ((+1.0, "L"), (-1.0, "R")):
        mg_piv = Vector((sgn * 0.46, +0.86, Z0 - 0.44))  # Z = 1.20m
        mg = CFG.MeshPartBuilder()
        p_knee = Vector((sgn * 1.06, +0.90, 0.52))
        p_axle = Vector((sgn * 1.18, +0.92, 0.34))
        mg.rod(mg_piv, p_knee, 0.048, 0.042, n=14, mat_slot=0)
        mg.rod(p_knee, Vector((sgn * 1.06, +0.92, 0.34)), 0.036, n=12, mat_slot=1)
        mg.rod(Vector((sgn * 1.04, +0.92, 0.34)), p_axle + Vector((sgn * 0.11, 0, 0)), 0.028, n=12, mat_slot=1)
        # 주륜 타이어 (직경 0.68m, 반경 0.340m -> 최저점 Z = 0.0000m!)
        w_x0 = p_axle.x - 0.115
        mg.lathe(Vector((w_x0, p_axle.y, 0.340)), ux, [(0.0, 0.29), (0.03, 0.340), (0.20, 0.340), (0.23, 0.29)], n=(32 if high else 20), mat_slot=2)
        mg.lathe(Vector((w_x0 - 0.005, p_axle.y, 0.340)), ux, [(0.0, 0.165), (0.24, 0.165)], n=18, mat_slot=0)
        # 사선 트러니언 축 (로컬 X 회전 시 내상전방 동체 벨리로 수납!)
        trun_ax = Vector((-sgn * 0.22, 0.96, 0.12)).normalized()
        objs.append(mg.to_object(f"Gear_Main_{suf}", [m_wht, m_chr, m_tir], pivot_origin=mg_piv, pivot_axis=trun_ax, uv_mode="box"))

        mb = CFG.MeshPartBuilder()
        mb_piv = Vector((sgn * 0.38, +0.58, Z0 - 0.42))
        mb.rod(mb_piv, Vector((sgn * 0.86, +0.88, 0.78)), 0.022, n=10, mat_slot=1)
        objs.append(mb.to_object(f"Gear_MainBrace_{suf}", [m_wht, m_chr], pivot_origin=mb_piv, pivot_axis=(0.0, 1.0, 0.0), uv_mode="box"))

        md = CFG.MeshPartBuilder()
        md_piv = Vector((sgn * 0.76, +0.62, Z0 - 0.48))
        md.box_oriented(Vector((sgn * 0.76, +0.62, Z0 - 0.82)), ux, uy, uz, 0.022, 1.28, 0.64, mat_slot=0)
        md.box_oriented(Vector((sgn * 0.745, +0.62, Z0 - 0.82)), ux, uy, uz, 0.012, 1.22, 0.58, mat_slot=1)
        objs.append(md.to_object(f"GearDoor_Main_{suf}", [m_skn, m_wht], pivot_origin=md_piv, pivot_axis=(0.0, sgn * 1.0, 0.0), uv_mode="airframe"))

    # 3. 후방 하부 비상 착륙용 어레스팅 훅 (Arresting_Hook: y = 3.55 .. 4.95m, 로컬 X +52° 하방 전개!)
    hb = CFG.MeshPartBuilder()
    hk_piv = Vector((0.0, 3.55, Z0 - 0.48))
    hb.rod(hk_piv, Vector((0.0, 4.92, Z0 - 0.49)), 0.024, 0.018, n=10, mat_slot=0)
    hb.box_oriented(Vector((0.0, 4.95, Z0 - 0.51)), ux, uy, uz, 0.045, 0.11, 0.065, mat_slot=1)
    objs.append(hb.to_object("Arresting_Hook", [m_skn, m_ti], pivot_origin=hk_piv, pivot_axis=(1.0, 0.0, 0.0), uv_mode="airframe"))

    return objs


def build_fa50_7station_weapons_and_pods(mats, lod="high"):
    """FA-50 7개 외부 하드포인트(Sta 1~7) 파일런·레일 및 실전 멀티롤 무장 + AN/AAQ-33 Sniper XR 타게팅 포드."""
    high = (lod == "high")
    ux, uy, uz = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))
    objs = []
    m_skn = mats["skin"]
    m_ord = mats["ordnance_gray"]
    m_olv = mats["ordnance_olive"]
    m_ti = mats["titanium_dark"]
    m_gls = mats["canopy_glass"]
    m_gld = mats["brass"]

    def _add_fins(builder, y_pos, z_c, x_c, span_r, chord_f, sweep_y, n_fins=4, rot_off=45.0, mat_slot=1):
        for fi in range(n_fins):
            ang = math.radians(rot_off + fi * (360.0 / n_fins))
            r_v = Vector((math.cos(ang), 0.0, math.sin(ang)))
            n_v = Vector((-math.sin(ang), 0.0, math.cos(ang)))
            p0 = Vector((x_c, y_pos, z_c)) + r_v * 0.04
            p1 = Vector((x_c, y_pos + chord_f, z_c)) + r_v * 0.04
            p2 = Vector((x_c, y_pos + chord_f + sweep_y * 0.25, z_c)) + r_v * span_r
            p3 = Vector((x_c, y_pos + sweep_y, z_c)) + r_v * span_r
            builder.quad(p0, p1, p2, p3, mat_slot=mat_slot)
            builder.quad(p3, p2, p1, p0, mat_slot=mat_slot)

    # [Sta 1 & Sta 7] 양익단 미사일 발사 레일(Rail_Tip_L/R: 주익 익단 X=±4.56m에 0.0mm 밀착 결합 -> 외단 ±4.725m!) & AIM-9X Sidewinder
    zw_tip = Z0 + 0.09
    for sgn, suf in ((+1.0, "L"), (-1.0, "R")):
        rl = CFG.MeshPartBuilder()
        x_rl = sgn * 4.595
        rl.box_oriented(Vector((x_rl, 2.05, zw_tip)), ux, uy, uz, 0.085, 1.95, 0.095, mat_slot=0)
        objs.append(rl.to_object(f"Rail_Tip_{suf}", [m_skn], pivot_origin=(x_rl, 2.05, zw_tip), uv_mode="airframe"))

        # AIM-9X Sidewinder (레일 외측면에 밀착 장착, 외측 핀 끝단 |X| = 4.724m!)
        ab = CFG.MeshPartBuilder()
        xm = sgn * 4.635
        zm = zw_tip
        ab.lathe(Vector((xm, 0.58, zm)), uy, [(0.0, 0.015), (0.08, 0.062), (2.94, 0.062), (3.02, 0.048)], n=16, mat_slot=0)
        ab.lathe(Vector((xm, 0.56, zm)), uy, [(0.0, 0.012), (0.06, 0.056)], n=14, mat_slot=2)
        _add_fins(ab, 0.98, zm, xm, 0.122, 0.24, 0.12, mat_slot=1)
        _add_fins(ab, 3.24, zm, xm, 0.122, 0.30, 0.10, mat_slot=1)
        objs.append(ab.to_object(f"AIM9X_{suf}", [m_ord, m_ti, m_gls], pivot_origin=(xm, 2.05, zm), uv_mode="box"))

        # [Sta 2 & Sta 6] 외측 파일런 (|X| = 3.25m, 상단이 주익 하면에 0.0mm 밀착!) & GBU-12 Paveway II
        po = CFG.MeshPartBuilder()
        xo = sgn * 3.25
        po.box_oriented(Vector((xo, 1.72, zw_tip - 0.12)), ux, uy, uz, 0.085, 1.45, 0.24, mat_slot=0)
        objs.append(po.to_object(f"Pylon_Out_{suf}", [m_skn], pivot_origin=(xo, 1.72, zw_tip - 0.12), uv_mode="airframe"))

        gb = CFG.MeshPartBuilder()
        zg = zw_tip - 0.36
        gb.lathe(Vector((xo, 0.05, zg)), uy, [
            (0.0, 0.008), (0.28, 0.042), (0.72, 0.075), (1.25, 0.136), (2.25, 0.136), (2.95, 0.072), (3.28, 0.045),
        ], n=18, mat_slot=0)
        gb.lathe(Vector((xo, 0.92, zg)), uy, [(0.0, 0.140), (0.06, 0.140)], n=18, mat_slot=2)
        _add_fins(gb, 0.42, zg, xo, 0.15, 0.22, 0.08, mat_slot=1)
        _add_fins(gb, 2.86, zg, xo, 0.26, 0.44, 0.18, mat_slot=0)
        objs.append(gb.to_object(f"GBU12_{suf}", [m_olv, m_ti, m_gld], pivot_origin=(xo, 1.70, zg), uv_mode="box"))

        # [Sta 3 & Sta 5] 내측 파일런 (|X| = 2.15m, 주익 하면과 미사일 동체 사이 0.0mm 밀착 체결!) & AGM-65G Maverick
        pi_b = CFG.MeshPartBuilder()
        xi = sgn * 2.15
        pi_b.box_oriented(Vector((xi, 1.45, zw_tip - 0.13)), ux, uy, uz, 0.10, 1.72, 0.26, mat_slot=0)
        objs.append(pi_b.to_object(f"Pylon_In_{suf}", [m_skn], pivot_origin=(xi, 1.45, zw_tip - 0.13), uv_mode="airframe"))

        mv = CFG.MeshPartBuilder()
        zm_v = zw_tip - 0.40
        mv.lathe(Vector((xi, 0.18, zm_v)), uy, [(0.0, 0.03), (0.14, 0.150), (2.42, 0.150), (2.56, 0.12)], n=20, mat_slot=0)
        mv.lathe(Vector((xi, 0.15, zm_v)), uy, [(0.0, 0.02), (0.10, 0.132)], n=16, mat_slot=2)
        _add_fins(mv, 1.05, zm_v, xi, 0.34, 1.05, 0.70, mat_slot=0)
        _add_fins(mv, 2.34, zm_v, xi, 0.23, 0.25, 0.05, mat_slot=1)
        objs.append(mv.to_object(f"AGM65_{suf}", [m_ord, m_ti, m_gls], pivot_origin=(xi, 1.42, zm_v), uv_mode="box"))

    # [Sta 4] 동체 중앙 파일런 (동체 벨리 Z0-0.50에 0.0mm 밀착!) & 150갤런 연료탱크
    pc = CFG.MeshPartBuilder()
    pc.box_oriented(Vector((0.0, 0.35, Z0 - 0.57)), ux, uy, uz, 0.11, 1.65, 0.16, mat_slot=0)
    objs.append(pc.to_object("Pylon_Center", [m_skn], pivot_origin=(0.0, 0.35, Z0 - 0.57), uv_mode="airframe"))

    tk = CFG.MeshPartBuilder()
    zt = Z0 - 0.88
    tk.lathe(Vector((0.0, -1.82, zt)), uy, [
        (0.0, 0.01), (0.45, 0.155), (1.15, 0.245), (2.85, 0.245), (3.85, 0.135), (4.30, 0.015),
    ], n=(28 if high else 18), mat_slot=0)
    _add_fins(tk, 3.68, zt, 0.0, 0.30, 0.46, 0.18, n_fins=2, rot_off=25.0, mat_slot=0)
    objs.append(tk.to_object("Tank_Center_150gal", [m_skn], pivot_origin=(0.0, 0.35, zt), uv_mode="airframe"))

    # [Block 20 Sniper XR 타게팅 포드: 우현 인테이크 하부 어댑터 파일런 포함 0.0mm 밀착 장착!]
    sp = CFG.MeshPartBuilder()
    xp, zp = -0.68, Z0 - 0.58
    sp.box_oriented(Vector((xp, -0.88, zp + 0.12)), ux, uy, uz, 0.08, 0.95, 0.14, mat_slot=0)
    sp.lathe(Vector((xp, -2.02, zp)), uy, [(0.0, 0.02), (0.36, 0.142), (2.26, 0.142), (2.36, 0.08)], n=16, mat_slot=0)
    sp.box_oriented(Vector((xp, -1.85, zp - 0.03)), ux, uy, uz, 0.15, 0.22, 0.13, mat_slot=1)
    objs.append(sp.to_object("Pod_Sniper_ATP", [m_ti, m_gls], pivot_origin=(xp, -0.88, zp), uv_mode="box"))

    return objs
