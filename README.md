# 케이블 납 디핑기 컨트롤러

Arduino Uno로 원판 기어(17HS4401 + TB6600)와 파레트 기어(28BYJ-48 + ULN2003)를 움직여, 전선을 물린 파레트를 세워 한쪽 끝을 납조에 담그고, 뒤집어 반대쪽 끝을 담근 뒤 배출하는 디핑기 시제품의 펌웨어다.

[작동 영상](https://youtube.com/shorts/8UFNpeQ1iEM) · [제작기](docs/blog-post.md) · [결선·동작 카드](docs/card.html) (HTML 파일을 내려받아 브라우저에서 실행)

| 상태 | D11 작동 | D12 영점 | D10 SET |
| --- | --- | --- | --- |
| 부팅 직후 | 영점 실행 | 영점 실행 | — |
| READY | 작업 시작 | 영점 다시 | SETTING 진입 |
| 영점 · 작업 중 | — | 일시정지 | — |
| 일시정지 | 재개 | 작업을 버리고 영점 | — |
| SETTING (LED 켜짐) | — | — | 딥 각도 저장, 0°면 취소 |

## 스케치

| 경로 | 내용 |
| --- | --- |
| [v3/v3.ino](v3/v3.ino) | 현재 펌웨어. TB6600 8분할, 원판 토크 유지, SET · UP · DOWN으로 딥 각도 조정 후 EEPROM 저장 |
| [v2/v2.ino](v2/v2.ino) | 영점과 작업 시퀀스, 일시정지까지 들어간 버전 |
| [v1.ino](v1.ino) | A4988 시절의 수동 구동. 버튼을 누르는 동안 두 모터를 정 · 역방향으로 돌리고 홀센서를 읽는다 |
| [tb6600_test/](tb6600_test/tb6600_test.ino) | TB6600 단독 시험. 시리얼 `a` 정방향, `b` 역방향, `s` 정지 |
| [motor_serial_test/](motor_serial_test/motor_serial_test.ino) | 센서 없이 두 모터를 50°씩 움직여 보는 시험 |

## 배선

| Uno 핀 | 연결 |
| --- | --- |
| D2 · D3 · D8 | TB6600 PUL+ · DIR+ · ENA+. PUL− · DIR− · ENA−는 GND |
| D4 – D7 | ULN2003 IN1 – IN4 |
| D10 · D11 · D12 | SET · 작동 · 영점 버튼 ↔ GND (내부 풀업) |
| A0 | 홀센서 아날로그 출력 (800 이상 감지, 740 이하 해제) |
| A1 | 원판 엔드스톱 ↔ GND (내부 풀업) |
| A2 · A3 | DOWN · UP 버튼 ↔ GND |
| A4 | SETTING 표시 LED |

TB6600 DIP는 **SW1 OFF · SW2 ON · SW3 OFF**(8분할), **SW4 ON · SW5 ON · SW6 OFF**(1.5 A)다. 분할을 바꾸면 `DISK_MICROSTEPS`와 `A_HALF_PERIOD_US`도 같이 바꾼다. 드라이버에는 별도 DC 전원(시제품은 12 V 2.5 A)을 넣는다.

## 업로드

```bash
arduino-cli compile --fqbn arduino:avr:uno --output-dir v3/build v3
arduino-cli upload -p COM13 --fqbn arduino:avr:uno v3
```

보드가 다른 PC에 꽂혀 있으면 `v3/build/v3.ino.hex`를 보내 그쪽의 avrdude로 올린다. 순서는 [제작기](docs/blog-post.md#작업대-노트북에-원격으로-올리기)에 적었다.

시리얼 모니터는 115200 baud다. 1초마다 `Hall analog: … Endstop A1: …`가 찍힌다. 드라이버 전원을 넣기 전에 엔드스톱을 손으로 눌러 `PRESSED (LOW)`가 나오는지 먼저 확인한다.
