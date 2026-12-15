#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "stm32f1xx.h"

#define APP_ADDR          0x08004000UL
#define META_ADDR         0x0801F400UL /* Page 125 (1KB before APP_PAGE=126) */
#define MAX_APP_SIZE      (META_ADDR - APP_ADDR) /* 109 KB */
#define META_MAGIC        0x43534558UL /* "XESC" little-endian */
#define BKP_BOOT_MAGIC    0xB007U

/* VESC Protocol IDs */
#define COMM_FW_VERSION         0
#define COMM_JUMP_TO_BOOTLOADER 1
#define COMM_ERASE_NEW_APP      30
#define COMM_WRITE_NEW_APP_DATA 31
#define COMM_OTA_FINISH         32
#define COMM_REBOOT             29
#define CAMILO_TO_DASH          201

typedef struct {
    uint32_t magic;
    uint32_t app_size;
    uint32_t app_crc32;
    uint32_t reserved;
} app_meta_t;

extern uint32_t _estack, _sbss, _ebss;
int main(void);

void Reset_Handler(void) {
    /* Stay on 8 MHz HSI */
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CFGR = 0;

    for (uint32_t *p = &_sbss; p < &_ebss; p++) *p = 0;
    main();
    for (;;) {}
}

void Default_Handler(void) {
    for (;;) {}
}

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, /* NMI */
    (uint32_t)Default_Handler, /* HardFault */
    (uint32_t)Default_Handler, /* MemManage */
    (uint32_t)Default_Handler, /* BusFault */
    (uint32_t)Default_Handler, /* UsageFault */
    0, 0, 0, 0,
    (uint32_t)Default_Handler, /* SVCall */
    (uint32_t)Default_Handler, /* DebugMon */
    0,
    (uint32_t)Default_Handler, /* PendSV */
    (uint32_t)Default_Handler, /* SysTick */
};

static uint32_t crc32_calc(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

static uint16_t vesc_crc16(const uint8_t *buf, uint16_t len) {
    uint16_t c = 0;
    for (uint16_t i = 0; i < len; i++) {
        c ^= (uint16_t)buf[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
        }
    }
    return c;
}

static bool app_is_valid(void) {
    const app_meta_t *meta = (const app_meta_t *)META_ADDR;
    if (meta->magic != META_MAGIC) return false;
    if (meta->app_size < 1024U || meta->app_size > MAX_APP_SIZE) return false;
    uint32_t sp = *(const volatile uint32_t *)APP_ADDR;
    if ((sp & 0x2FFE0000UL) != 0x20000000UL) return false;
    return crc32_calc((const uint8_t *)APP_ADDR, meta->app_size) == meta->app_crc32;
}

static void jump_to_app(void) {
    uint32_t sp = *(const volatile uint32_t *)APP_ADDR;
    uint32_t reset_vec = *(const volatile uint32_t *)(APP_ADDR + 4U);
    __disable_irq();
    USART1->CR1 = 0;
    SCB->VTOR = APP_ADDR;
    __enable_irq();
    __ASM volatile (
        "msr msp, %0 \n"
        "bx  %1      \n"
        : : "r" (sp), "r" (reset_vec)
    );
    for (;;) {}
}

/* ---------------- Flash Helpers ---------------- */
static void flash_unlock(void) {
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123UL;
        FLASH->KEYR = 0xCDEF89ABUL;
    }
}

static void flash_lock(void) {
    FLASH->CR |= FLASH_CR_LOCK;
}

static void flash_wait(void) {
    while (FLASH->SR & FLASH_SR_BSY) {}
}

static bool flash_erase_page(uint32_t addr) {
    flash_wait();
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = addr;
    FLASH->CR |= FLASH_CR_STRT;
    flash_wait();
    FLASH->CR &= ~FLASH_CR_PER;
    return !(FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR));
}

static bool flash_write_bytes(uint32_t addr, const uint8_t *data, uint16_t len) {
    flash_wait();
    FLASH->CR |= FLASH_CR_PG;
    for (uint16_t i = 0; i < len; i += 2) {
        uint16_t hw = data[i];
        if (i + 1 < len) hw |= (uint16_t)data[i + 1] << 8;
        else hw |= 0xFF00U;
        *(volatile uint16_t *)(addr + i) = hw;
        flash_wait();
        if (*(volatile uint16_t *)(addr + i) != hw) {
            FLASH->CR &= ~FLASH_CR_PG;
            return false;
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    return true;
}

/* ---------------- Half-Duplex USART1 on PB6 (115200 @ 8MHz HSI) ---------------- */
static void uart_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN |
                    RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;
    /* Remap USART1 to PB6 */
    AFIO->MAPR |= AFIO_MAPR_USART1_REMAP;
    /* PB6 = AF Open-Drain 50MHz (CNF=11, MODE=11 -> 0xF) */
    GPIOB->CRL = (GPIOB->CRL & ~(0xFUL << 24)) | (0xFUL << 24);

    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = USART_CR3_HDSEL;
    USART1->BRR = 69U; /* 8000000 / 115200 = 69.44 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE;
}

static void uart_send_packet(const uint8_t *pl, uint16_t len) {
    /* Wait ~350us for half-duplex master (nRF51) to release 1-wire bus into RX mode */
    for (volatile uint32_t d = 0; d < 400U; d++) {}
    uint8_t hdr[3];
    uint16_t hlen = 0;
    if (len <= 255) {
        hdr[0] = 0x02;
        hdr[1] = (uint8_t)len;
        hlen = 2;
    } else {
        hdr[0] = 0x03;
        hdr[1] = (uint8_t)(len >> 8);
        hdr[2] = (uint8_t)(len & 0xFF);
        hlen = 3;
    }
    uint16_t crc = vesc_crc16(pl, len);
    uint8_t tail[3] = { (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF), 0x03 };

    USART1->CR1 &= ~USART_CR1_RE;
    USART1->CR1 |= USART_CR1_TE;
    for (uint16_t i = 0; i < hlen; i++) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = hdr[i];
    }
    for (uint16_t i = 0; i < len; i++) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = pl[i];
    }
    for (uint16_t i = 0; i < 3; i++) {
        while (!(USART1->SR & USART_SR_TXE)) {}
        USART1->DR = tail[i];
    }
    while (!(USART1->SR & USART_SR_TC)) {}
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR1 &= ~USART_CR1_TE;
    USART1->CR1 |= USART_CR1_RE;
}

static void handle_packet(const uint8_t *pl, uint16_t len) {
    if (len == 0) return;
    switch (pl[0]) {
        case COMM_FW_VERSION: {
            uint8_t resp[32];
            uint16_t idx = 0;
            resp[idx++] = COMM_FW_VERSION;
            resp[idx++] = 5;
            resp[idx++] = 2;
            const char *hw = "XESC-BOOT";
            while (*hw) resp[idx++] = (uint8_t)*hw++;
            resp[idx++] = 0;
            for (int i = 0; i < 12; i++) resp[idx++] = (uint8_t)(i + 1);
            resp[idx++] = 0;
            resp[idx++] = 0;
            resp[idx++] = 0;
            resp[idx++] = 0;
            uart_send_packet(resp, idx);
        } break;

        case CAMILO_TO_DASH: {
            uint8_t resp[8] = { CAMILO_TO_DASH, 0x04, 100, 0, 0, 0, 0, 0 };
            uart_send_packet(resp, sizeof(resp));
        } break;

        case COMM_ERASE_NEW_APP: {
            uint32_t erase_sz = MAX_APP_SIZE;
            if (len >= 5) {
                erase_sz = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                           ((uint32_t)pl[3] << 8) | pl[4];
                if (erase_sz == 0 || erase_sz > MAX_APP_SIZE) erase_sz = MAX_APP_SIZE;
            }
            flash_unlock();
            bool ok = flash_erase_page(META_ADDR);
            for (uint32_t off = 0; ok && off < erase_sz; off += 1024U) {
                ok = flash_erase_page(APP_ADDR + off);
            }
            flash_lock();
            uint8_t resp[2] = { COMM_ERASE_NEW_APP, ok ? 1 : 0 };
            uart_send_packet(resp, 2);
        } break;

        case COMM_WRITE_NEW_APP_DATA: {
            bool ok = false;
            if (len >= 6) {
                uint32_t off = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                               ((uint32_t)pl[3] << 8) | pl[4];
                uint16_t dlen = len - 5;
                if (off + dlen <= MAX_APP_SIZE) {
                    flash_unlock();
                    ok = flash_write_bytes(APP_ADDR + off, &pl[5], dlen);
                    flash_lock();
                }
            }
            uint8_t resp[2] = { COMM_WRITE_NEW_APP_DATA, ok ? 1 : 0 };
            uart_send_packet(resp, 2);
        } break;

        case COMM_OTA_FINISH: {
            bool ok = false;
            if (len >= 9) {
                uint32_t sz = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                              ((uint32_t)pl[3] << 8) | pl[4];
                uint32_t expected_crc = ((uint32_t)pl[5] << 24) | ((uint32_t)pl[6] << 16) |
                                        ((uint32_t)pl[7] << 8) | pl[8];
                if (sz >= 1024U && sz <= MAX_APP_SIZE &&
                    crc32_calc((const uint8_t *)APP_ADDR, sz) == expected_crc) {
                    app_meta_t meta = { META_MAGIC, sz, expected_crc, 0 };
                    flash_unlock();
                    ok = flash_erase_page(META_ADDR) &&
                         flash_write_bytes(META_ADDR, (const uint8_t *)&meta, sizeof(meta));
                    flash_lock();
                }
            }
            uint8_t resp[2] = { COMM_OTA_FINISH, ok ? 1 : 0 };
            uart_send_packet(resp, 2);
            if (ok) {
                for (volatile uint32_t d = 0; d < 100000; d++) {}
                NVIC_SystemReset();
            }
        } break;

        case COMM_REBOOT:
            NVIC_SystemReset();
            break;

        default:
            break;
    }
}

int main(void) {
    /* Enable PWR + BKP clocks and keep TPS_ENA (PC15) HIGH */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    PWR->CR |= PWR_CR_DBP;

    /* PC15 = Output Push-Pull 2MHz (CRH bits 28..31 = 0x2) */
    GPIOC->CRH = (GPIOC->CRH & ~(0xFUL << 28)) | (0x2UL << 28);
    GPIOC->BSRR = (1UL << 15);
    /* PC14 = Input floating/pull-down (PWR_BTN) */
    GPIOC->CRH = (GPIOC->CRH & ~(0xFUL << 24)) | (0x4UL << 24);

    bool force_boot = (BKP->DR1 == BKP_BOOT_MAGIC);
    BKP->DR1 = 0;

    if (!force_boot && app_is_valid()) {
        jump_to_app();
    }

    uart_init();

    enum { ST_START, ST_LEN8, ST_LEN16H, ST_LEN16L, ST_PAY, ST_CRC0, ST_CRC1, ST_END };
    uint8_t st = ST_START;
    uint8_t pkt[300];
    uint16_t pay_len = 0, idx = 0, rx_crc = 0;
    uint32_t btn_hold = 0;

    for (;;) {
        if (USART1->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
            (void)USART1->DR;
            st = ST_START;
        }
        if (USART1->SR & USART_SR_RXNE) {
            uint8_t b = (uint8_t)USART1->DR;
            switch (st) {
                case ST_START:
                    if (b == 0x02) st = ST_LEN8;
                    else if (b == 0x03) st = ST_LEN16H;
                    break;
                case ST_LEN8:
                    if (b >= 1 && b <= 255) { pay_len = b; idx = 0; st = ST_PAY; }
                    else st = ST_START;
                    break;
                case ST_LEN16H:
                    pay_len = (uint16_t)b << 8; st = ST_LEN16L;
                    break;
                case ST_LEN16L:
                    pay_len |= b; idx = 0;
                    if (pay_len >= 1 && pay_len <= sizeof(pkt)) st = ST_PAY;
                    else st = ST_START;
                    break;
                case ST_PAY:
                    pkt[idx++] = b;
                    if (idx >= pay_len) st = ST_CRC0;
                    break;
                case ST_CRC0:
                    rx_crc = (uint16_t)b << 8; st = ST_CRC1;
                    break;
                case ST_CRC1:
                    rx_crc |= b; st = ST_END;
                    break;
                case ST_END:
                    st = ST_START;
                    if (b == 0x03 && vesc_crc16(pkt, pay_len) == rx_crc) {
                        handle_packet(pkt, pay_len);
                    }
                    break;
            }
        }
        /* Safety power-off if power button held ~3s in bootloader */
        if (GPIOC->IDR & (1UL << 14)) {
            if (++btn_hold > 2500000UL) {
                GPIOC->BRR = (1UL << 15);
                while (1) {}
            }
        } else {
            btn_hold = 0;
        }
    }
}
