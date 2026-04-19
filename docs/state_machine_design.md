# MSS (Moosinsa Smart Store) UML 상태 머신 설계 문서
> 작성일: 2026-04-20
> 규격: UML 2.0 State Machine Diagram (Hierarchical States, entry/do/exit action 포함)

UML 표준 규격에 따라 각 상태(State) 진입 시(`entry`), 머무는 동안(`do`), 빠져나갈 때(`exit`) 로봇이 수행해야 하는 내부 동작(Internal Behaviors)을 명시합니다. 특히 SShopy의 4개 시나리오(입고, 시착, 도움, 회수)에서 공통으로 발생하는 주행 및 대기 상태를 **계층형 상태(Composite State)**로 통합하여 고도화했습니다.

---

## 1. SShopy (물류 셔틀)

4가지 주요 업무(입고, 회수, 시착, 도움)를 수행할 때 발생하는 '이동', '상차 대기', '하차 대기' 등의 공통 상태를 `EXECUTING_TASK`라는 상위 상태(Superstate)로 묶어 관리합니다.

### 1.1 상태 정의 (Internal Actions)
| 상태 (State) | 진입 (entry) | 실행 (do) | 탈출 (exit) |
| :--- | :--- | :--- | :--- |
| **`STANDBY`** | 주행 파라미터 초기화 | 신규 Task 감시 | Active 모드 전환 |
| **`CHARGING`** | 충전 스테이션 도킹 | 배터리 충전 및 레벨 확인 | 스테이션 언도킹 |
| **`EXECUTING_TASK`** | Task 파라미터(목적지 등) 로드 | (하위 상태 흐름 실행) | Task 완료 보고 및 데이터 초기화 |
| ↳ **`NAVIGATING`** | Nav2 Goal 전송 | 장애물 회피, 경로 모니터링 | 모터 정지 |
| ↳ **`WAITING_FOR_LOAD`** | `/arrived` 신호 브로드캐스트 | `/load_complete` 신호 대기 | 적재 인지 (Acknowledge) |
| ↳ **`WAITING_FOR_UNLOAD`**| `/arrived` 신호 브로드캐스트 | `/unload_complete` 신호 대기 | 하역 인지 (Acknowledge) |
| ↳ **`INTERACTING`** | UI 출력 및 알림음 재생 | 고객 입력(앱/키오스크) 대기 | 작별 알림음 재생 |
| **`ERROR`** | 모든 모터 정지, 알람 발생 | 관리자 리셋 대기 | 에러 플래그 초기화 |

### 1.2 상태 다이어그램 (Hierarchical UML Statechart)
```mermaid
stateDiagram-v2
    [*] --> STANDBY
    
    STANDBY : entry / 주행 파라미터 초기화
    STANDBY : do / 신규 Task 감시
    STANDBY : exit / Active 모드 전환

    CHARGING : entry / 충전 스테이션 도킹
    CHARGING : do / 배터리 충전 및 레벨 확인
    CHARGING : exit / 스테이션 언도킹

    state EXECUTING_TASK {
        [*] --> NAVIGATING
        
        NAVIGATING : entry / Nav2 Goal 전송
        NAVIGATING : do / 장애물 회피 및 모니터링
        NAVIGATING : exit / 모터 정지
        
        WAITING_FOR_LOAD : entry / /arrived 발생
        WAITING_FOR_LOAD : do / /load_complete 대기
        
        WAITING_FOR_UNLOAD : entry / /arrived 발생
        WAITING_FOR_UNLOAD : do / /unload_complete 대기
        
        INTERACTING : entry / UI 출력 및 알림음
        INTERACTING : do / 고객 입력 모니터링
        
        NAVIGATING --> WAITING_FOR_LOAD : 적재지(Front/Ware) 도착
        WAITING_FOR_LOAD --> NAVIGATING : /load_complete 수신
        
        NAVIGATING --> WAITING_FOR_UNLOAD : 하역지(Ware) 도착
        WAITING_FOR_UNLOAD --> NAVIGATING : /unload_complete 수신 (연속작업)
        
        NAVIGATING --> INTERACTING : 시착존 도착
        
        WAITING_FOR_UNLOAD --> [*] : Task 종료 조건 충족
        INTERACTING --> [*] : 고객 수령 확인
    }
    EXECUTING_TASK : entry / Task 파라미터 로드
    EXECUTING_TASK : exit / Task 완료 보고

    ERROR : entry / 모든 모터 정지, 알람
    ERROR : do / 관리자 리셋 대기
    ERROR : exit / 에러 플래그 리셋

    STANDBY --> CHARGING : 배터리 부족
    CHARGING --> STANDBY : 충전 완료
    
    %% 4개 시나리오 모두 이 하나의 트랜지션으로 통합됨
    STANDBY --> EXECUTING_TASK : Task 할당 (입고/회수/시착/도움)
    EXECUTING_TASK --> STANDBY : 전체 Task 완료
    
    EXECUTING_TASK --> ERROR : 주행 실패 (장애물 고립 등)
    ERROR --> STANDBY : 관리자 리셋
```

---

## 2. FrontJet (입고/회수 암 로봇)

비전 센서를 이용해 박스를 탐지하고 Pick & Place를 수행합니다.

### 2.1 상태 정의 (Internal Actions)
| 상태 (State) | 진입 (entry) | 실행 (do) | 탈출 (exit) |
| :--- | :--- | :--- | :--- |
| **`IDLE`** | Home 포즈로 이동 | `/arrived` 신호 대기 | 로봇 팔 준비 상태로 전환 |
| **`DETECTING`** | 비전/초음파 센서 활성화 | 객체(박스) 좌표 계산 | 목표 좌표(Pose) 저장, 센서 비활성 |
| **`PICKING`** | Pre-pick 위치로 이동 | Pick 궤적 실행, 그리퍼 닫기 | 그리퍼 페이로드 확인 |
| **`PLACING`** | Pre-place 위치로 이동 | Place 궤적 실행, 그리퍼 열기 | `/load_complete` 신호 발행 |
| **`ERROR`** | 토크(Torque) 해제 | 관리자 리셋 대기 | 토크 재활성화, IK 초기화 |

### 2.2 상태 다이어그램 (UML Statechart)
```mermaid
stateDiagram-v2
    [*] --> IDLE
    
    IDLE : entry / Home 포즈 이동
    IDLE : do / /arrived 신호 대기
    IDLE : exit / 로봇 팔 준비

    DETECTING : entry / 센서 활성화
    DETECTING : do / 객체 좌표 연산
    DETECTING : exit / 목표 좌표 저장

    PICKING : entry / Pre-pick 위치 이동
    PICKING : do / Pick 궤적 실행, 그리퍼 닫기
    PICKING : exit / 페이로드 확인

    PLACING : entry / Pre-place 위치 이동
    PLACING : do / Place 궤적 실행, 그리퍼 열기
    PLACING : exit / /load_complete 신호 발행

    ERROR : entry / 토크 해제
    ERROR : do / 관리자 리셋 대기
    ERROR : exit / 토크 재활성화, IK 초기화

    IDLE --> DETECTING : /arrived 수신
    DETECTING --> PICKING : 좌표 연산 완료
    PICKING --> PLACING : Pick 완료
    PLACING --> IDLE : Place 완료
    
    DETECTING --> ERROR : 객체 미탐지 / 시야 가림
    PICKING --> ERROR : IK 계산 실패 / 충돌
    ERROR --> IDLE : 관리자 리셋
```

---

## 3. WareJet (창고 관리 암 로봇)

바코드 스캔과 선반(Shelf) 웨이포인트 기반의 수납/추출을 수행합니다.

### 3.1 상태 정의 (Internal Actions)
| 상태 (State) | 진입 (entry) | 실행 (do) | 탈출 (exit) |
| :--- | :--- | :--- | :--- |
| **`IDLE`** | Home 포즈로 이동 | 작업 큐(Queue) 또는 `/arrived` 대기 | 로봇 팔 준비 상태로 전환 |
| **`SCANNING`** | 바코드 스캔 위치로 이동 | 바코드 리더기 실행 | 상품 ID(DB) 검증 |
| **`PICK_FROM_SSHOPY`**| SShopy 상단 대기 위치로 이동 | Pick 궤적 실행, 그리퍼 닫기 | 그리퍼 페이로드 확인 |
| **`PLACE_TO_SHELF`** | 지정된 Shelf 웨이포인트로 이동| Place 궤적 실행, 그리퍼 열기 | DB 재고 업데이트, `/unload_complete` 발행 |
| **`PICK_FROM_SHELF`** | 지정된 Shelf 웨이포인트로 이동| Pick 궤적 실행, 그리퍼 닫기 | 그리퍼 페이로드 확인 |
| **`PLACE_TO_SSHOPY`** | SShopy 상단 대기 위치로 이동 | Place 궤적 실행, 그리퍼 열기 | `/load_complete` 신호 발행 |
| **`ERROR`** | 토크(Torque) 해제 | 관리자 리셋 대기 | 토크 재활성화, IK 초기화 |

### 3.2 상태 다이어그램 (UML Statechart)
```mermaid
stateDiagram-v2
    [*] --> IDLE
    
    IDLE : entry / Home 포즈 이동
    IDLE : do / 작업 큐 대기
    IDLE : exit / 로봇 팔 준비

    SCANNING : entry / 스캔 위치 이동
    SCANNING : do / 바코드 리딩
    SCANNING : exit / 상품 ID 검증

    PICK_FROM_SSHOPY : entry / SShopy 상단 이동
    PICK_FROM_SSHOPY : do / Pick 실행, 그리퍼 닫기
    PICK_FROM_SSHOPY : exit / 페이로드 확인

    PLACE_TO_SHELF : entry / Shelf 위치 이동
    PLACE_TO_SHELF : do / Place 실행, 그리퍼 열기
    PLACE_TO_SHELF : exit / 재고 DB 업데이트, /unload_complete 발행

    PICK_FROM_SHELF : entry / Shelf 위치 이동
    PICK_FROM_SHELF : do / Pick 실행, 그리퍼 닫기
    PICK_FROM_SHELF : exit / 페이로드 확인

    PLACE_TO_SSHOPY : entry / SShopy 상단 이동
    PLACE_TO_SSHOPY : do / Place 실행, 그리퍼 열기
    PLACE_TO_SSHOPY : exit / /load_complete 발행

    ERROR : entry / 토크 해제
    ERROR : do / 관리자 리셋 대기
    ERROR : exit / 토크 재활성화, IK 리셋

    %% 입고/회수 흐름
    IDLE --> SCANNING : /warejet_arrived 수신
    SCANNING --> PICK_FROM_SSHOPY : 스캔 완료
    PICK_FROM_SSHOPY --> PLACE_TO_SHELF : Pick 완료
    PLACE_TO_SHELF --> IDLE : Place 완료
    
    %% 시착(출고) 흐름
    IDLE --> PICK_FROM_SHELF : 출고 Task 수신
    PICK_FROM_SHELF --> PLACE_TO_SSHOPY : Pick 완료
    PLACE_TO_SSHOPY --> IDLE : Place 완료
    
    SCANNING --> ERROR : 바코드 인식 불가
    PICK_FROM_SHELF --> ERROR : IK 계산 실패 / 선반 충돌
    ERROR --> IDLE : 관리자 리셋
```

---

## 4. Orchestrator (중앙 스케줄러)

전체 시스템을 총괄하며 개별 Task(주문)의 라이프사이클을 관리합니다.

### 4.1 상태 정의 (Internal Actions)
| 상태 (State) | 진입 (entry) | 실행 (do) | 탈출 (exit) |
| :--- | :--- | :--- | :--- |
| **`PENDING`** | Task Request 로그 기록 | 파라미터(시나리오 타입, 목적지 등) 검증 | Task 인스턴스 생성 |
| **`ASSIGNING`** | 가용 SShopy 풀(Pool) 쿼리 | 스케줄링 알고리즘 실행 (거리, 배터리 기반) | 특정 SShopy를 Task에 바인딩 |
| **`EXECUTING`** | 초기 Nav2 Goal 전송 | 핑키/암 로봇 상태 모니터링, 핸드쉐이크 중계| 실행 소요 시간 기록 |
| **`COMPLETED`** | DB 상태 완료로 업데이트 | 관리자/고객 UI에 성공 알림 푸시 | Task 아카이브 (이력 저장) |
| **`FAILED`** | 에러 상세 원인 로그 기록 | 관리자 알람 발생, Fallback 루틴 실행 | 실패 Task 아카이브 |

### 4.2 상태 다이어그램 (UML Statechart)
```mermaid
stateDiagram-v2
    [*] --> PENDING
    
    PENDING : entry / Task 로그 기록
    PENDING : do / 파라미터 유효성 검증
    PENDING : exit / Task 인스턴스 생성

    ASSIGNING : entry / 가용 로봇 쿼리
    ASSIGNING : do / 최적 할당 알고리즘 실행
    ASSIGNING : exit / SShopy 바인딩

    EXECUTING : entry / 초기 목표 전송
    EXECUTING : do / 상태 모니터링 및 핸드쉐이크 중계
    EXECUTING : exit / 소요 시간 기록

    COMPLETED : entry / DB 상태 업데이트
    COMPLETED : do / UI 알림 푸시
    COMPLETED : exit / Task 이력 저장

    FAILED : entry / 에러 로그 기록
    FAILED : do / 관리자 알람 및 Fallback
    FAILED : exit / 실패 이력 저장

    PENDING --> ASSIGNING : 검증 통과
    ASSIGNING --> EXECUTING : 로봇 할당 성공
    EXECUTING --> COMPLETED : 모든 핸드쉐이크 및 주행 성공
    
    PENDING --> FAILED : 잘못된 파라미터
    ASSIGNING --> FAILED : 타임아웃 (가용 로봇 없음)
    EXECUTING --> FAILED : 로봇 하드웨어 에러 발생
    
    COMPLETED --> [*]
    FAILED --> [*]
```
