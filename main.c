#include <stdint.h>      // 타입 정의
#include <mega128.h>     // 메가128 전용 헤더
#include <delay.h>       // 딜레이 함수

// =======================================================
// 1. 매크로 및 상수 정의
// =======================================================
#define MAX30102_WRITE_ADDR 0xAE    // (0x57<<1)|0
#define MAX30102_READ_ADDR  0xAF    // (0x57<<1)|1

#define F_CPU 16000000UL
#define BAUD_RATE 9600
#define UBRR_VALUE ((F_CPU / (16UL * BAUD_RATE)) - 1)

// =======================================================
// 2. 함수 선언 (프로토타입)
// =======================================================
void TWI_Master_Init(void);
void USART0_Init(void);
void USART0_Transmit(uint8_t data);
void MAX30102_write(uint8_t reg_addr, uint8_t data);
uint8_t MAX30102_read(uint8_t reg_addr);
void MAX30102_Initialize(void);
uint8_t is_PPG_Data_Ready(void);
uint32_t MAX30102_read_fifo(void);
void send_PPG_Data_to_PC(uint32_t ppg_value);
uint32_t calculate_ac_ppg(uint32_t raw_data); 

// =======================================================
// 3. TWI (I2C) 및 USART 함수 구현
// =======================================================
void TWI_Master_Init(void) {
    DDRD &= ~((1 << 0) | (1 << 1));
    PORTD |= ((1 << 0) | (1 << 1));
    TWBR = 0x48;
    TWCR = (1 << TWEN);
}

void MAX30102_write(uint8_t reg_addr, uint8_t data) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    TWDR = MAX30102_WRITE_ADDR; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    TWDR = reg_addr; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    TWDR = data; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

uint8_t MAX30102_read(uint8_t reg_addr) {
    uint8_t data;
    // 1. START 조건 전송
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    // 2. 주소 쓰기 (MAX30102_WRITE_ADDR)
    TWDR = MAX30102_WRITE_ADDR; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    // 3. 레지스터 주소 전송
    TWDR = reg_addr; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    // 4. STOP 후 새로운 START 조건으로 변경 (Repeated Start 제거)
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN); while(TWCR & (1 << TWSTO));
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    // 5. 주소 읽기 (MAX30102_READ_ADDR)
    TWDR = MAX30102_READ_ADDR; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    // 6. 데이터 수신 (NACK)
    TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    data = TWDR;
    // 7. STOP 조건 전송
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    return data;
}

void USART0_Init(void) {
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8); UBRR0L = (uint8_t)UBRR_VALUE;
    UCSR0B = (1 << TXEN0); DDRE |= (1 << 1);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void USART0_Transmit(uint8_t data) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = data;
}

// =======================================================
// 4. MAX30102 제어 및 데이터 처리 로직
// =======================================================
void MAX30102_Initialize(void) {
    // 1. Soft Reset
    MAX30102_write(0x09, 0x40);    
    delay_ms(100);                 

    // 2. Power-down mode -> Active mode Cycle
    MAX30102_write(0x09, 0x01);    
    delay_ms(100);
    MAX30102_write(0x09, 0x00);
    delay_ms(100);

    // 3. Configuration 
    MAX30102_write(0x04, 0x00);    // FIFO_WR_PTR
    MAX30102_write(0x05, 0x00);    // OVF_COUNTER
    MAX30102_write(0x06, 0x00);    // FIFO_RD_PTR
    MAX30102_write(0x02, 0x40);    // INT Enable: PPG_RDY_EN
    MAX30102_write(0x08, 0x4F);    // FIFO 설정: 8 sample average
    MAX30102_write(0x0A, 0x77);    // SpO2 config: ADC_RGE(Max), SR(100Hz), PW(1.6ms)

    MAX30102_write(0x0C, 0x40);    // Red LED pulse amplitude (0x40)
    MAX30102_write(0x0D, 0x40);    // IR LED pulse amplitude (0x40)

    // 4. Final Mode Setting (SpO2 Mode 시작)
    MAX30102_write(0x09, 0x03);    // Mode setting: SpO2 mode 
}

uint8_t is_PPG_Data_Ready(void) {
    uint8_t status = MAX30102_read(0x00);
    if (status & (1 << 6)) {
        return 1;
    } else {
        return 0;
    }
}

// ⭐⭐ 수정: SpO2 모드(0x03)에 맞춰 6바이트를 읽고 Red LED 데이터만 반환합니다. ⭐⭐
uint32_t MAX30102_read_fifo(void) {
    uint8_t rx_buf_red[3];
    uint8_t rx_buf_ir[3]; // IR 데이터는 버릴 것이지만, FIFO 포인터 이동을 위해 읽습니다.
    uint32_t ppg_data = 0;

    // 1. START + WRITE 주소 전송
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    TWDR = MAX30102_WRITE_ADDR; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    
    // 2. FIFO DATA reg addr (0x07) 전송
    TWDR = 0x07; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    
    // 3. STOP 후 새로운 START 조건
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN); while(TWCR & (1 << TWSTO)); 
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    
    // 4. READ 주소 전송
    TWDR = MAX30102_READ_ADDR; TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT)));
    
    // 5. 데이터 6바이트 수신 (ACK, ACK, ACK, ACK, ACK, NACK)
    
    // --- Red LED Data (3 bytes - ACK) ---
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA); while (!(TWCR & (1 << TWINT))); rx_buf_red[0] = TWDR;
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA); while (!(TWCR & (1 << TWINT))); rx_buf_red[1] = TWDR;
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA); while (!(TWCR & (1 << TWINT))); rx_buf_red[2] = TWDR;
    
    // --- IR LED Data (3 bytes - ACK, NACK) ---
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA); while (!(TWCR & (1 << TWINT))); rx_buf_ir[0] = TWDR; // Byte 4 (ACK)
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA); while (!(TWCR & (1 << TWINT))); rx_buf_ir[1] = TWDR; // Byte 5 (ACK)
    TWCR = (1 << TWINT) | (1 << TWEN); while (!(TWCR & (1 << TWINT))); rx_buf_ir[2] = TWDR; // Byte 6 (NACK)

    // 6. STOP 조건 전송
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);

    // 7. Red LED 데이터만 PPG 값으로 구성하여 반환
    ppg_data = ((uint32_t)rx_buf_red[0] << 16) | ((uint32_t)rx_buf_red[1] << 8) | (uint32_t)rx_buf_red[2];
    ppg_data &= 0x03FFFF;
    return ppg_data;
}

void send_PPG_Data_to_PC(uint32_t ppg_value) {
    uint8_t msb, mid, lsb;
    msb = (uint8_t)((ppg_value >> 16) & 0xFF);
    mid = (uint8_t)((ppg_value >> 8) & 0xFF);
    lsb = (uint8_t)(ppg_value & 0xFF);
    USART0_Transmit(0xFA);
    USART0_Transmit(msb);
    USART0_Transmit(mid);
    USART0_Transmit(lsb);
    USART0_Transmit(0xFB);
}

// IIR 필터 함수 (Raw Data 전송을 위해 main에서는 사용 안 함)
#define ALPHA 0.98 
static uint32_t dc_offset_avg = 0;
static uint8_t filter_initialized = 0; 

uint32_t calculate_ac_ppg(uint32_t raw_data) {
    if (filter_initialized == 0) {
        dc_offset_avg = raw_data;
        filter_initialized = 1;
    } else {
        dc_offset_avg = (uint32_t)(((dc_offset_avg * 250UL) + (raw_data * 6UL)) / 256UL);
    }
    
    if (raw_data > dc_offset_avg) {
        return raw_data - dc_offset_avg;
    } else {
        return 0;
    }
}


// =======================================================
// 5. 메인 함수 (Main Loop)
// =======================================================
void main(void) {
    uint32_t raw_ppg_data;

    TWI_Master_Init();
    USART0_Init();
    MAX30102_Initialize();
    delay_ms(100); 

    while (1) {
        if (is_PPG_Data_Ready()) {
            raw_ppg_data = MAX30102_read_fifo();
            send_PPG_Data_to_PC(raw_ppg_data); 
        }
        delay_ms(1);
    }
}