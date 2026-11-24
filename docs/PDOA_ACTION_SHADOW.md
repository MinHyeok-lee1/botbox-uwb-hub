# HUB PDoA Action Chunk 연구 빌드

기준 태그는 `hub-v1.0.0-dev.1` (`4141d405d8efc11feb46ef6ad110e2d22092fd46`)이다. 기존 190 ms 거리 처리와 CAN2 `0x244`는 각각 기존 경로와 V3 결과를 사용한다. 아래 옵션은 기본값 OFF이며 실차 HUB 플래시는 별도 승인 후 진행한다.

```sh
cmake --preset Release -B build/shadow -DUWB_HUB_PDOA_SHADOW=ON
cmake --build build/shadow
sh tests/host/run_pdoa_shadow_tests.sh build/shadow/generated
```

HUB가 `output_mode` 1(BOTH) 또는 2(PDOA_ONLY)일 때 FDCAN1 → UWB 태스크 → IF-0 디코더 → V3 경로에서 Shadow가 실행된다. 설정 기본값 0(LEGACY_ONLY)은 IF-0을 소비하고 V3와 Shadow는 실행하지 않는다. 실제 설치 이미지와 저장된 모드는 장착 장비에서 따로 확인한다.

V3 관측이 채택되면 기존 HIL과 같은 `--wrap=uwb_v1_step`에서 `coherent_change`를 가져온다. 같은 V3의 방향·모드와 같은 관측의 원시 방향, STS/ADC 유효성, 확장 순번, 관측 시각 및 센터 상태를 A/B에 전달한다. 센터와 LR_SIGN 변환은 기존 Pipeline/Core에서만 처리한다. `action_research.c`, `action_research.h`, `g474_timing.h`는 `uwb-visualization-e1` 커밋 `f4f2cca70e149a2d02ad4d8f7cf82bd2283e96a3`에서 가져온 원본이다. 순번 공백과 시간 역행, 250 ms 초과 관측 공백, 보정 전환 및 재시작은 기존 Shadow 획득 정책을 따른다. 새 관측이 없는 동안에는 V3의 기존 LOST 발행만 진행한다.

## 계측

- ELF의 `pdoa_shadow_stats`에서 DWT V3 계산, A/B 함수, Shadow 경로, UWB 태스크의 사이클을 조회한다. 태스크 값은 주기 대기를 제외한 경과 사이클로, 선점과 기존 주기 로깅도 포함할 수 있다. 실제 `SystemCoreClock`으로 환산한다.
- `publish_late_max_ms`는 예정 발행 틱부터 성공한 슬롯 등록 직후까지의 경과다. `tx_slot_to_irq_max_ms`는 슬롯 등록부터 해당 `0x244`의 하드웨어 TX 완료 IRQ까지의 경과다. 두 최댓값은 독립 표본이므로 더해서 단일 프레임 지연으로 해석하지 않는다. 실차 버스의 실제 발행 간격은 외부 CAN 캡처와 대조한다.
- 기존 health 주기에서 FDCAN1 큐 최대 적체, 큐 드롭, FIFO 손실과 UWB 태스크의 최소 여유 스택(32비트 워드)을 복사한다. 초기 `UINT32_MAX`는 스택 미측정을 뜻한다. 스택 최고 사용량은 `4096 - 4 × stack_free_words_min` B로 계산한다. IF-0 순번 누락은 기존 Pipeline 통계에서 별도로 확인한다. CAN2 슬롯의 replaced/expired/aborted는 기존 드라이버 통계를 사용한다.
- `pdoa_shadow_records`는 32행이다. 단일 디버거 소비자가 `tail` 이상 `head` 미만을 읽고, 슬롯 번호에는 32 나머지를 적용한 후 `pdoa_shadow_tail`을 읽은 행만큼 올린다. 디버거 중단은 타이밍에 영향을 주므로 성능 측정 중 코어를 멈추지 않는다. 버퍼를 비우지 않으면 이후 레코드만 폐기하며 `records_dropped`로 집계한다. A/B 비교 및 통계 갱신은 계속된다. `comparing=false` 행은 방향 효과 집계에서 제외한다.

ON/OFF HIL은 같은 IF-0 시퀀스를 공급하고 동일 `output_mode`에서 CAN2 `0x244` payload 및 발행 시점, 수신 큐, UWB 태스크와 스택을 비교한다. 10 ms 태스크 주기 및 40 ms 발행 목표 아래에서 과부하와 CAN 재전송도 확인한다. 호스트 테스트의 송신은 latest-slot 호출까지이며 실제 CAN 실행 시간은 실보드에서 측정한다.
