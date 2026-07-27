# 세션 상태

## 2026-07-27
- **버그 수정**: `orchestrator` 기동 즉시 `'NoneType' object has no attribute 'create_client'`
  → 원인은 이름 맹글링. `Robot.connect()`(클래스 안)의 `DR_init.__dsr__node = node` 가
  `DR_init._Robot__dsr__node` 로 저장됐다. 모듈 레벨 `robot.bind_dsr_node()` 로 이동.
  (`__dsr__id/__model` 은 모듈 레벨 대입이라 멀쩡했던 게 단서)
- **공정 3단계 확정**: 1) 원두(BEAN_DROP) 2) 그라인딩(GRINDING) 3) 갈린 원두 운반
  (BOTTLE_PICK→BOTTLE_MOVE→WAIT_TAP→BOTTLE_RETURN). `CoffeeSteps.dripper_in` →
  `transfer_grounds` 로 개명(앞으로 붙을 실제 '드립' 단계와 이름 충돌 방지).
- **probe_grip 분리**: orchestrator가 더 이상 호출하지 않음. STEPS에서 CUP_* 제거,
  probe_grip은 로그만 남긴다. 단독 실행 진입점은 유지.
- 검증: `./scripts/verify.sh coffee_pipeline` → **VERIFY: PASS** (빌드+테스트).
  실기 미검증(로봇 미연결 상태에서 작업).

### 다음 세션에서 먼저 할 것
- `~/cobot1_ws/install/coffee_pipeline` 은 **옛날 복사본**이다(상위 ws에 소스 없음).
  이게 먼저 잡히면 고친 코드가 안 돈다 → 지우거나, 이 ws의 install을 나중에 source.
- 공정 4~6단계 정의 → `process_state.STEPS`에 스텝 추가 + `CoffeeSteps` 메서드 추가.
  최종 6단계 사양·이름 예약표는 `docs/plans/2026-07-27-full-6-stage-flow.md`.
  5단계가 probe_grip 복귀 자리다 — 오늘 분리한 건 폐기가 아니라 보류다.
