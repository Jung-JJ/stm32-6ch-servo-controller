# MG996R 6채널 서보 제어 보드

24 V 입력에서 6 V 서보 전원을 만들고, STM32F103CBT6로 6개 PWM 출력과 CAN 명령 수신을 구현한 보드입니다. MG996R 서보 6개에 동시에 부하가 걸려도 전원을 공급할 수 있도록 설계했습니다. MG996R 한 개의 정지(스톨) 전류가 6 V에서 2.5 A이므로, 6개를 합한 **15 A**를 전원부의 설계 목표로 잡았습니다.

**설계 사양, 부품 선정 이유와 값의 출처, 회로 수정 과정, 시험 결과는 설계 보고서([Word](docs/Design_Report.docx), [PDF](docs/Design_Report.pdf))에 정리했습니다.** 서보 6개를 연결해 0–180° 왕복 명령을 6분 52초 동안 보냈고, 그동안 MCU는 초기화되지 않았습니다. 전류 검출용 션트로 읽은 보드 전체 전류는 무부하 구동에서 최대 약 0.72 A, 서보 6개에 손으로 부하를 걸었을 때 최대 약 1.2 A였습니다. 설계 목표인 6 V/15 A 연속 출력은 아직 시험하지 않았습니다.

측정 방법과 결과는 전류 측정 시험 보고서([Word](docs/Current_Test_Report.docx), [PDF](docs/Current_Test_Report.pdf))에 있습니다.

최종 부품값을 반영한 PM·GM 비교와 Bode 차트는 전원 안정성 계산 보고서([Word](docs/Power_Stability_Report.docx), [PDF](docs/Power_Stability_Report.pdf))에, 실물 보드 사진과 전체 설계 과정은 설계 보고서([Word](docs/Design_Report.docx), [PDF](docs/Design_Report.pdf))에 담았습니다.

![조립된 서보 제어 보드](hardware/pic/board_assembled.jpg)

CAN 명령으로 서보 6개를 함께 움직이는 모습입니다.

[![서보 6개 동시 구동](docs/servo_demo.gif)](https://youtu.be/ve276U03RPI)

[유튜브에서 보기](https://youtu.be/ve276U03RPI)

제작비를 고려해 자동 실장 부품 59개를 모두 PCB 앞면에 배치하고, 관통형 커넥터·헤더는 직접 납땜했습니다. 초기 인덕터의 전류 여유를 재검토해 2.2 µH에서 3.3 µH로 변경한 과정도 설계 보고서에 기록했습니다.

| 자료 | 위치 |
| --- | --- |
| CubeMX 설정 및 펌웨어 | [SERVO_CONTROLLER.ioc](SERVO_CONTROLLER.ioc), [Core](Core/) |
| KiCad 회로도·PCB | [hardware](hardware/) |
| 제조용 BOM·CPL·Gerber | [BOM](hardware/bom.csv), [CPL](hardware/cpl.csv), [Gerber](hardware/gerber.zip) |
| PC CAN 시험 GUI | [can_slider_gui.py](can_slider_gui.py) |
| 서보 구동 전류 측정 시험 | [Word](docs/Current_Test_Report.docx), [PDF](docs/Current_Test_Report.pdf) |
| 연속 왕복 구동·통신 진단 도구 | [can_load_test.py](can_load_test.py) |
