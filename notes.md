# 배운 부분들 정리

## intersection algorithm

### Moller–Trumbore

### slab method

## acceleration structure
- ray - triangle intersection 빠르게 하기 위해 사용함.

### BVH
- bounding volume hierachy
- build O(NlgN)
- traversal O(lgN), worst O(N)
- 객체들 트리 구조로 관리, median split으로 부모, 자식 노드 나눔
- AABB 겹칠 확률 큼

#### SAH
- surface area heuristic
- AABB 표면적(SA) $\propto$ ray 맞을 확률을 휴리스틱에 사용함
- 부모 node 지날 때 자식 노드 지날 확률 = SA(C)/SA(P)
- cost(split) = C_trav + SA(L)/SA(P) · N_L · C_isect + SA(R)/SA(P) · N_R · C_isect
- cost(leaf)  = N · C_isect
- split cost가 가장 작고 leaf로 두는 비용보다 작도록 나눔
- AABB가 최대한 안겹치도록
- build O(Nlg^2N) or O(NlgN) (???), worst O(N^2)
- traversal O(lgN), worst O(N)
- bucket(binned) SAH: 공간을 B개 bucket(bin)으로 나눠 bucket과 bucket 사이에서의 SAH 비용 계산해 최적화(기존 모든 축에 대해 정렬 후 triangle마다 비용 계산함)
- build O(NlgN), worst O(N^2), traversal O(lgN), worst O(N)

## Branchless Programming

### 왜
- 조건문, 조건 루프 없애고 CPU branch operation 최소화해 성능 향상하는 기법.  
- AABB slab test(intersection) 코드에 사용.  
- math/frame 코드에서 fromNoaml, orthogonal basis 코드에 사용.(Duff et al. 2017, “Building an Orthonormal Basis, Revisited)
- 

### CPU vs GPU
- day 15의 integrator 코드에선 switch case 사용(ray 하나마다 호출되며 render mode 검사함)
- mode가 실행 시간에 고정이며, CPU 프로그래밍에서 branch prediction 비용이 매우 낮아서 괜찮다!
- GPU에서는 #ifndf로 컴파일 타임에 결정하도록 하거나 integrator 상속하는 구조로 바꿔야 함

## BVH (Bounding Volume Hierarchy)

### 왜 쓰나
충돌, 레이 intersection에 사용할 좀 빠른 자료구조
레이당 약 O(log N) (linear - O(N))

### 구조
- 이진 트리. 각 노드는 자기 아래 삼각형 전체를 감싸는 AABB를 가짐
- 리프: 일정 개수 삼각형(최적화? 2~4 임의로 설정) 
- 배열 노드 구조가 GPU에 유리하다!
- 삼각형은 빌드 후 리프 순서로 재배열해서 복사 → 리프 삼각형이 메모리에 연속

### 빌드 (median split)
1. 노드에 해당하는 삼각형들의 중심 축 계산
2. 중심 축에서 중앙값 뽑아 작은쪽이 left, 큰 쪽이 right
3. left, right에 대해 반복
4. leaf는 미리 설정한 개수만큼의 삼각형
- 비용: O(N log N), 깊이 최대 ⌈log N⌉

### 순회
1. 스택으로부터 노드의 AABB slab test
2. intersection 없으면 continue
3. intersection 있다면 하위 노드 AABB or leaf일경우 삼각형 intersection
4. nearest child 우선 순회하도록 최적화, ray 방향 이용해서 야매로 nearest node 찾기

자세한건 코드 참조


### 한계 / 다음(TODO?)
- median split은 개수만 반으로 나눠서 자식 박스가 겹칠 수 있음 → SAH (표면적 기반 비용으로 분할 위치 선택)
- 가까운 자식부터 순회하면 closestT가 빨리 줄어 더 많이 건너뜀
- DXR의 BLAS가 이 역할을 하드웨어/드라이버에서 처리  

## 의사난수 생성기   

### PCG32  

#### 왜  
- c++ 라이브러리 std::mt19937에 비해 가벼움
- rand() 함수보다 품질 좋음, rand()는 멀티스레드에 부적합
- mitsuba로 렌더링한 씬을 레퍼런스로 사용하기 위함.


## 이미지 저장 형식  

### 왜
- 굳이 왜 PPM을 쓰나? - 간단해서  
- PFM은? - 간단+precision

#### +?
여러 이미지 저장 형식 / 색 표현(RGB,HSV) 등등 인지하고 호환 고려  

## 샘플링

### sphere, hemisphere sampling
- $u_1,u_2\ ~\ U\[0,1\]$을 이용하여 구, 반구를 샘플링 할 때 면적에 따른 왜곡이 발생하지 않도록 
- inverse transform sampling 또는 Shirley–Chiu(구) method를 사용해야 한다.
- sampling/sampling sampleCosineHemisphere에선 inverse transform 사용함.

## Render

### Progressive Rendering
- 점진적으로 n sample씩 계산하며 렌더
- 시각화, realtime, ...
- 시각화, + temporal reuse 대비해서 사용