# KAI FA-50 파이팅 이글 (Fighting Eagle Block 10/20) 정밀 3D 모델 패키지

> **1:1 실측 치수(`전장 13.14 m × 전폭 9.45 m × 전고 4.82 m`)**, T-50/FA-50 고유의 **복좌 탠덤 스텝업 버블 캐노피**, **좌·우 LEX 하부 D-단면 트윈 사이드 에어 인테이크 & 중공 Y-분기 S-덕트**, **단발 GE F404-GE-102 터보팬 엔진**, **좌현 A-50(A/A49E-P) 20mm 3총신 개틀링 기관포 & 205발 드럼**, **기수 개폐식 레이돔 & PhantomStrike AESA 레이다**, **복좌 전·후석 자체발광 디지털 글래스 콕핏(듀얼 CMFD · HUD · IUFC · Mk.16KR 사출좌석 2기 · 구동 HOTAS)**, **7개 스테이션 풀 무장** 및 **4종 공식·스페셜 PBR 도색(대한민국 공군 양산기 `13-001`, 원조 `T-50B/FA-50 블랙이글스` 황금독수리, 폴란드 공군 `FA-50PL 5001`, KAI 골든이글 시제기)**을 통합 구축한 시네마틱 하이폴리 & 시뮬레이터용 미드폴리 패키지입니다.

![FA-50 공군 양산기 전방 3/4](render/fa50_hero_front_rokaf.png)
![FA-50 솔리드 클레이 토폴로지 검증](render/fa50_clay_canopy_lex_verify.png)
![FA-50 블랙이글스 상면](render/fa50_black_eagles_top.png)
![FA-50 블랙이글스 배면 황금독수리](render/fa50_black_eagles_belly.png)

---

## 주요 산출물

| 구분 | 경로 | 포맷 | 설명 |
| :--- | :--- | :--- | :--- |
| **시네마틱 하이폴리** | [`FA50_High.blend`](FA50_High.blend) | Blender 5.x | 서브디비전 곡면 + 4K 리벳·패널라인 탄젠트 노멀·ORM·자체발광 콕핏 내장 |
| **시뮬레이터 미드폴리** | [`FA50_Mid.blend`](FA50_Mid.blend) | Blender 5.x | 전 구동부 로컬 `X` 피벗 정렬 및 2K PBR 최적화 |
| **glTF 2.0 바이너리** | [`export/FA50_Mid.glb`](export/FA50_Mid.glb) | `.glb` | Godot / Unity / Unreal / Three.js 즉시 로드 및 구동 호환 |
| **FBX 익스포트** | [`export/FA50_Mid.fbx`](export/FA50_Mid.fbx) | `.fbx` | 외부 3D DCC 및 시뮬레이터 호환 |
| **4종 공식 도색 팩** | [`textures/liveries/`](textures/liveries) | 4K / 2K PNG | `rokaf_fa50`, `black_eagles_t50b`, `poland_fa50pl`, `golden_eagle_proto` |
| **쇼케이스 렌더** | [`render/`](render) | `1440×810` PNG | 전/후방, 전 계통 개방 점검, 복좌 콕핏, 블랙이글스 상·하면, 폴란드 공군 |

## 재빌드 및 전수 검증 실행

```powershell
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python "C:\code\FA50_Precision\fa50_pipeline.py"
```
