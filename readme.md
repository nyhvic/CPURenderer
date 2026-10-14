## 레이트레이싱/래스터라이제이션 실습용 소프트렌더러(C++)  

### 간단한 패스트레이싱 구조 구현 + RIS, ReSTIR 구현 목표  
- mitsuba로 렌더링한 씬을 레퍼런스로 사용할 예정

#### 주석, 커밋메시지 : 영어로 작성
- 파일명: snake_case (vec3.h, mesh_gen.cpp)
- 타입 (class, struct, 별칭): PascalCase (Vec3, HitRecord, Point3)
- 함수, 멤버 함수, 지역 변수, 파라미터, 멤버 변수: camelCase (generateRay, closestT, imageWidth)
- 상수 (constexpr): k + PascalCase (kPi, kMaxPrimsInLeaf)
- 매크로: UPPER_SNAKE_CASE (RENDERER_OUTPUT_DIR)
- 약어는 대문자 유지 (BVH, writePPM, hasNaN), 단위는 일반 단어처럼 (elapsedMs)

#### 고려 중(아직 아님)
- class의 private 멤버 변수: m + PascalCase (mNodes, mImageWidth)
- public 필드, struct 멤버: 접두사 없이 camelCase (x, origin, hitPoint)
- 변경 가능한 전역 변수: g + PascalCase (가급적 쓰지 않음)


#### TODO : 파일 구조, 함수 프로토타입, 설명 등등(주석으로 정리 or readme, or 둘다)