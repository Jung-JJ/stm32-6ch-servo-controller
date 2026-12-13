# 6축 서보 로봇팔 제어 보드

24 V 입력에서 6 V 서보 전원을 만들고, STM32F103CBT6로 6개 PWM 출력과 CAN 명령 수신을 구현한 보드입니다.

**설계 동기, 부품 선정 이유와 값의 출처, 회로 수정 과정, 시험 결과는 [설계 보고서](DESIGN_REPORT.md)에 정리했습니다.** 설계 목표인 6 V/15 A의 연속 출력은 아직 부하 시험으로 검증하지 않았습니다. 전체 로봇팔 시험에서는 어깨 관절을 포함한 서보 3개가 고장 났습니다. 이후 동작 가능한 서보 3개를 움직이는 동안 6 V 출력이 유지되는 것을 확인했습니다. 시험 전류와 장시간 동작은 측정하지 않았습니다.

최종 부품값을 반영한 PM·GM 비교와 Bode 차트는 [전원 안정성 계산 보고서](POWER_STABILITY_REPORT.md)에, 실물 보드 사진과 전체 설계 과정은 [설계 보고서](DESIGN_REPORT.md)에 담았습니다. 추가 시험 자료는 [증거 캡처 목록](EVIDENCE_CHECKLIST.md)에 정리했습니다.

![조립된 로봇팔 제어 보드](robot_arm_pcb/pic/KakaoTalk_20261213_144354095_02.jpg)

제작비를 고려해 자동 실장 부품 59개를 모두 PCB 앞면에 배치하고, 관통형 커넥터·헤더는 직접 납땜했습니다. 초기 인덕터의 전류 여유를 재검토해 2.2 µH에서 3.3 µH로 변경한 과정도 설계 보고서에 기록했습니다.

| 자료 | 위치 |
| --- | --- |
| CubeMX 설정 및 펌웨어 | [ROBOT_ARM_PROJ.ioc](ROBOT_ARM_PROJ.ioc), [Core](Core/) |
| KiCad 회로도·PCB | [robot_arm_pcb](robot_arm_pcb/) |
| 제조용 BOM·CPL·Gerber | [BOM](robot_arm_pcb/bom.csv), [CPL](robot_arm_pcb/cpl.csv), [Gerber](robot_arm_pcb/gerber_11_30.zip) |
| PC CAN 시험 GUI | [can_slider_gui.py](can_slider_gui.py) |

설계·계산 검토, 코드 및 문서 작성에 AI 도구의 도움을 받았습니다. 시험 결과와 미검증 항목은 설계 보고서에 구분해 기록했습니다.
