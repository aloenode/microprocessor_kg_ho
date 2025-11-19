# -*- coding: utf-8 -*-

import serial
import time
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
import collections

# --- 환경 설정 ---
# ⚠️ 중요: 사용자의 실제 COM 포트 이름으로 반드시 수정하세요! (예: 'COM5' 또는 '/dev/ttyACM0')
PORT_NAME = 'COM6'
BAUDRATE = 9600     # ATmega128과 동일하게 9600 bps 설정
DATA_LENGTH = 3     # PPG 데이터 페이로드 길이 (MSB, Mid, LSB)
PACKET_SIZE = 5     # 패킷 전체 길이: 0xFA (시작) + 3 bytes (데이터) + 0xFB (종료)
MAX_POINTS = 500    # 그래프에 표시할 최대 데이터 포인트 수

# --- 시리얼 포트 초기화 ---
try:
    # timeout을 0 대신 0.1로 설정하여 비동기적인 데이터 읽기를 시도합니다.
    ser = serial.Serial(PORT_NAME, BAUDRATE, timeout=0.1)
    print(f"Serial port {PORT_NAME} opened successfully at {BAUDRATE} bps.")
    ser.flushInput()  # 입력 버퍼 비우기
except serial.SerialException as e:
    print(f"❌ Error opening serial port: {e}. Check port name and ensure it's not in use.")
    ser = None

# --- 데이터 파싱 및 변환 함수 ---
def parse_ppg_data(ser_bytes):
    """
    3바이트를 18비트 값 (uint32)으로 변환합니다.
    데이터 순서: [MSB, Mid, LSB]
    """
    if len(ser_bytes) != DATA_LENGTH:
        return None

    msb = ser_bytes[0]
    mid = ser_bytes[1]
    lsb = ser_bytes[2]

    # 18비트 값으로 변환 (0x03FFFF = 2^18 - 1)
    ppg_value = (msb << 16) | (mid << 8) | lsb
    return ppg_value & 0x03FFFF

# --- 실시간 그래프 업데이트 함수 ---
# collections.deque를 사용하여 효율적인 데이터 관리를 합니다.
data_stream = collections.deque([0] * MAX_POINTS, maxlen=MAX_POINTS)
current_time = 0

def animate(i, data_deque, line, ax):
    global current_time

    if ser is None or not ser.is_open:
        return line,

    try:
        # 버퍼에서 PACKET_SIZE(5)만큼 읽기 시도
        raw_packet = ser.read(PACKET_SIZE)

        if len(raw_packet) == PACKET_SIZE:
            start_flag = raw_packet[0]
            end_flag = raw_packet[PACKET_SIZE - 1]

            # 패킷 유효성 검사 (시작: 0xFA, 종료: 0xFB)
            if start_flag == 0xFA and end_flag == 0xFB:
                ppg_raw_bytes = raw_packet[1:PACKET_SIZE - 1]  # 데이터 3바이트 추출
                ppg_value = parse_ppg_data(ppg_raw_bytes)

                if ppg_value is not None:
                    # 데이터 업데이트 및 그래프 갱신
                    data_deque.append(ppg_value)
                    current_time += 1

                    line.set_ydata(data_deque)
                    # x축은 0부터 MAX_POINTS-1까지 유지
                    line.set_xdata(range(MAX_POINTS))

                    # y축 자동 스케일 조정 (데이터가 있을 때만)
                    valid_data = [d for d in data_deque if d != 0]
                    if valid_data:
                        current_min = min(valid_data)
                        current_max = max(valid_data)
                        # 약간의 여유 공간 추가
                        ax.set_ylim(current_min - 100, current_max + 100)
            else:
                # 유효하지 않은 패킷: 동기화 실패. 버퍼 비우기 시도
                ser.flushInput()
        else:
            # 읽을 데이터가 부족
            pass
    except serial.SerialTimeoutException:
        pass
    except Exception as e:
        print(f"❌ An error occurred: {e}")
        if ser and ser.is_open:
            ser.close()
        raise e # 오류 발생 시 프로그램 종료

    return line,

# --- Matplotlib 설정 ---
fig, ax = plt.subplots(figsize=(10, 6))
line, = ax.plot(data_stream, color='red', label='PPG Signal (Red LED)')

ax.set_title("🔬 Real-time PPG Waveform from ATmega128", fontsize=16)
ax.set_xlabel("Time (Samples)", fontsize=12)
ax.set_ylabel("ADC Value (18-bit)", fontsize=12)
ax.grid(True, linestyle='--', alpha=0.6)

# x축 범위는 고정
ax.set_xlim(0, MAX_POINTS)
# y축 초기 범위 설정
ax.set_ylim(0, 450000)
ax.legend(loc='upper right')

# --- 애니메이션 시작 ---
# interval=10ms는 100Hz로 업데이트 시도
ani = animation.FuncAnimation(
    fig,
    animate,
    fargs=(data_stream, line, ax),
    interval=10,         # 10ms마다 animate 함수 호출 시도
    blit=True,         # 성능 최적화
    cache_frame_data=False
)

try:
    plt.show()
except KeyboardInterrupt:
    print("\nGraph display interrupted.")
finally:
    # 프로그램 종료 시 시리얼 포트 닫기
    if ser and ser.is_open:
        ser.close()
        print("Serial connection closed.")