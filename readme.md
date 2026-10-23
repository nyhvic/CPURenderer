# 레이트레이싱/래스터라이제이션 실습용 소프트렌더러(C++)  

## 간단한 패스트레이싱 구조 구현 + RIS, ReSTIR 구현 목표  
- mitsuba로 렌더링한 씬을 레퍼런스로 사용할 예정

#### 주석, 커밋메시지 : 영어로 작성
- 파일명: snake_case (vec3.h, mesh_gen.cpp)
- 타입 (class, struct, 별칭): PascalCase (Vec3, HitRecord, Point3)
- 함수, 멤버 함수, 지역 변수, 파라미터, 멤버 변수: camelCase (generateRay, closestT, imageWidth)
- 상수 (constexpr): k + PascalCase (kPi, kMaxPrimsInLeaf)
- 매크로: UPPER_SNAKE_CASE (RENDERER_OUTPUT_DIR)
- 약어는 대문자 유지 (BVH, writePPM, hasNaN), 단위는 일반 단어처럼 (elapsedMs)

#### 커밋메시지 양식

- TODO는 코드 안에 적기
- 제목 : Add or Fix, ... summary (day n)
- 본문 : - (파일 :) 새로 만들거나 이름을 바꾼 타입과 함수

#### 예시
Split main.cpp(render, integrator) (day 15A)

Split rendering out of main.cpp into renderer and integrator

- render/integrator: radiance(scene, ray, rng, RenderMode) with
  Normal / MaterialID / Visibility modes (Direct stubbed)
- render/renderer: RendererSettings, render() with per-pixel RNG
  and multithreaded row dispatch
- main.cpp: loadCornellBox, camera setup, render, save only
- Integrators are free functions for now (no state); move to
  classes once parameters/state appear (path depth, ReSTIR buffers)


#### 고려 중(아직 아님)
- class의 private 멤버 변수: m + PascalCase (mNodes, mImageWidth)
- public 필드, struct 멤버: 접두사 없이 camelCase (x, origin, hitPoint)
- 변경 가능한 전역 변수: g + PascalCase (가급적 쓰지 않음)


#### 성능 측정 양식(2026.10.16)  
- 사양  
- 실행 상황 설명(18thred) 등등  
- 5~10회 실행(실행횟수 표기) 후실행 시간 median  

#### TODO : 파일 구조, 함수 프로토타입, 설명 등등(주석으로 정리 or readme, or 둘다)


## assets

렌더러가 읽는 입력 데이터(씬, 메쉬). 코드에서는 CMake가 정의하는 `RENDERER_ASSET_DIR` 매크로로 이 폴더를 참조합니다.

```cpp
std::string(RENDERER_ASSET_DIR) + "/CornellBox-Original.obj"
```

### 파일 목록

| 파일 | 내용 | 출처 | 라이선스 |
|---|---|---|---|
| `CornellBox-Original.obj` | Cornell box (삼각형 36개, 재질 8개: floor, ceiling, backWall, rightWall, leftWall, shortBox, tallBox, light) | Morgan McGuire, Computer Graphics Archive (https://casual-effects.com/data/) 
|  CC BY 3.0 |
| `CornellBox-Original.mtl` | 위 OBJ의 재질 정의 (현재 로더는 사용하지 않음, 색 참고용) | Morgan McGuire, Computer Graphics Archive (https://casual-effects.com/data/) | CC BY 3.0 |
`CornellBox-Original.obj` / `.mtl`: Morgan McGuire, Computer Graphics Archive (https://casual-effects.com/data/), licensed under CC BY 3.0 (https://creativecommons.org/licenses/by/3.0/). Unmodified.
2026-10-16
