#include "uart.h"   
# test 1111
/** USART1 硬體接收錯誤狀態旗標遮罩 */
#define UART_SR_ERR_MASK (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)

/** STM32F10x 16 倍過採樣下 BRR 暫存器合法上下界 */
#define UART_BRR_MIN 0x0010U
#define UART_BRR_MAX 0xFFFFU

static uart_get_tick_ms_fn s_get_tick_ms = NULL;
static bool s_initialized = false;

/**
 * @brief 判斷是否已超過指定毫秒數（利用無號減法處理 uint32_t 計時器溢位）
 */
static bool uart_is_timed_out(uint32_t start_ms, uint32_t timeout_ms)
{
    if (timeout_ms == UART_TIMEOUT_INFINITE) {
        return false;
    }
    return ((uint32_t)(s_get_tick_ms() - start_ms)) >= timeout_ms;
}

/**
 * @brief 計算多位元組操作中剩餘可用的逾時毫秒數
 */
static uint32_t uart_remaining_ms(uint32_t start_ms, uint32_t timeout_ms)
{
    if (timeout_ms == UART_TIMEOUT_INFINITE) {
        return UART_TIMEOUT_INFINITE;
    }
    uint32_t elapsed = (uint32_t)(s_get_tick_ms() - start_ms);
    return (elapsed >= timeout_ms) ? 0U : (timeout_ms - elapsed);
}

/**
 * @brief 阻塞等待 USART1->SR 指定狀態旗標置位
 */
static uart_status_t uart_wait_flag_set(uint32_t flag_mask, uint32_t timeout_ms)
{
    uint32_t start_ms = s_get_tick_ms();

    while ((USART1->SR & flag_mask) == 0U) {
        if (uart_is_timed_out(start_ms, timeout_ms)) {
            return UART_ERR_TIMEOUT;
        }
    }
    return UART_OK;
}

/**
 * @brief 驗證並計算 USART1->BRR 分頻暫存器值
 */
static bool uart_calc_brr(uint32_t pclk2_hz, uint32_t baudrate, uint32_t *out_brr)
{
    if ((pclk2_hz == 0U) || (baudrate == 0U)) {
        return false;
    }

    /* 使用 64 位元運算避免 (pclk2_hz + baudrate / 2) 在高頻下溢位 */
    uint64_t div = ((uint64_t)pclk2_hz + ((uint64_t)baudrate / 2ULL)) / (uint64_t)baudrate;
    if ((div < UART_BRR_MIN) || (div > UART_BRR_MAX)) {
        return false;
    }

    *out_brr = (uint32_t)div;
    return true;
}

uart_status_t uart_init(const uart_config_t *config)
{
    if ((config == NULL) || (config->get_tick_ms == NULL)) {
        return UART_ERR_PARAM;
    }

    if ((config->parity > UART_PARITY_ODD) || (config->stop_bits > UART_STOP_BITS_2)) {
        return UART_ERR_PARAM;
    }

    uint32_t pclk2_hz = (config->pclk2_hz != 0U) ? config->pclk2_hz : SystemCoreClock;
    uint32_t brr = 0U;
    if (!uart_calc_brr(pclk2_hz, config->baudrate, &brr)) {
        return UART_ERR_PARAM;
    }

    /* 1. 開啟 GPIOA 與 USART1 的 APB2 時鐘 */
    RCC->APB2ENR |= (RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN);

    /* 2. 設定 PA9 (TX: 復用推挽輸出 50MHz) 與 PA10 (RX: 上拉輸入) */
    uint32_t crh = GPIOA->CRH;
    crh &= ~(GPIO_CRH_MODE9 | GPIO_CRH_CNF9 | GPIO_CRH_MODE10 | GPIO_CRH_CNF10);
    crh |= (GPIO_CRH_MODE9 | GPIO_CRH_CNF9_1); /* PA9: MODE=11 (50MHz), CNF=10 (AF PP) */
    crh |= GPIO_CRH_CNF10_1;                   /* PA10: MODE=00 (Input), CNF=10 (Pull-up/down) */
    GPIOA->CRH = crh;
    GPIOA->BSRR = GPIO_BSRR_BS10;              /* 設 ODR10=1 啟用 PA10 內部上拉電阻 */

    /* 3. 配置 USART1 前先關閉 UE 並清除舊設定 */
    USART1->CR1 = 0U;
    USART1->CR2 = (config->stop_bits == UART_STOP_BITS_2) ? USART_CR2_STOP_1 : 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (uint16_t)brr;

    /* 4. 設定資料框格式：啟用同位檢查時，M 位元設為 1 (8 位資料 + 1 位同位 = 9 位框) */
    uint32_t cr1 = (USART_CR1_TE | USART_CR1_RE);
    if (config->parity != UART_PARITY_NONE) {
        cr1 |= (USART_CR1_M | USART_CR1_PCE);
        if (config->parity == UART_PARITY_ODD) {
            cr1 |= USART_CR1_PS;
        }
    }

    /* 5. 寫入 CR1 並啟用 USART1 */
    USART1->CR1 = cr1 | USART_CR1_UE;

    /* 清除可能殘留的接收旗標或錯誤旗標 */
    (void)USART1->SR;
    (void)USART1->DR;

    s_get_tick_ms = config->get_tick_ms;
    s_initialized = true;
    return UART_OK;
}

void uart_deinit(void)
{
    s_initialized = false;
    s_get_tick_ms = NULL;

    /* 停用 USART1 並透過 APB2RSTR 復位外設暫存器 */
    USART1->CR1 = 0U;
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
    RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;

    /* 將 PA9 / PA10 恢復為重設預設的浮空輸入，並清除上拉狀態 */
    uint32_t crh = GPIOA->CRH;
    crh &= ~(GPIO_CRH_MODE9 | GPIO_CRH_CNF9 | GPIO_CRH_MODE10 | GPIO_CRH_CNF10);
    crh |= (GPIO_CRH_CNF9_0 | GPIO_CRH_CNF10_0);
    GPIOA->CRH = crh;
    GPIOA->BSRR = GPIO_BSRR_BR10;
}

uart_status_t uart_send_byte(uint8_t byte, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }

    uart_status_t status = uart_wait_flag_set(USART_SR_TXE, timeout_ms);
    if (status != UART_OK) {
        return status;
    }

    USART1->DR = byte;
    return UART_OK;
}

uart_status_t uart_send(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }
    if (data == NULL) {
        return UART_ERR_PARAM;
    }
    if (len == 0U) {
        return UART_OK;
    }

    uint32_t start_ms = s_get_tick_ms();
    for (size_t i = 0U; i < len; ++i) {
        uint32_t rem_ms = uart_remaining_ms(start_ms, timeout_ms);
        uart_status_t status = uart_send_byte(data[i], rem_ms);
        if (status != UART_OK) {
            return status;
        }
    }
    return UART_OK;
}

uart_status_t uart_send_string(const char *str, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }
    if (str == NULL) {
        return UART_ERR_PARAM;
    }

    uint32_t start_ms = s_get_tick_ms();
    for (size_t i = 0U; str[i] != '\0'; ++i) {
        uint32_t rem_ms = uart_remaining_ms(start_ms, timeout_ms);
        uart_status_t status = uart_send_byte((uint8_t)str[i], rem_ms);
        if (status != UART_OK) {
            return status;
        }
    }
    return UART_OK;
}

uart_status_t uart_receive_byte(uint8_t *byte, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }
    if (byte == NULL) {
        return UART_ERR_PARAM;
    }

    uint32_t start_ms = s_get_tick_ms();
    for (;;) {
        uint32_t sr = USART1->SR;
        if ((sr & UART_SR_ERR_MASK) != 0U) {
            /* STM32F10x 清除 ORE/NE/FE/PE 序列：讀 SR 後緊接著讀 DR */
            (void)USART1->DR;
            return UART_ERR_HW;
        }
        if ((sr & USART_SR_RXNE) != 0U) {
            *byte = (uint8_t)(USART1->DR & 0xFFU);
            return UART_OK;
        }
        if (uart_is_timed_out(start_ms, timeout_ms)) {
            return UART_ERR_TIMEOUT;
        }
    }
}

uart_status_t uart_receive(uint8_t *buf, size_t len, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }
    if (buf == NULL) {
        return UART_ERR_PARAM;
    }
    if (len == 0U) {
        return UART_OK;
    }

    uint32_t start_ms = s_get_tick_ms();
    for (size_t i = 0U; i < len; ++i) {
        uint32_t rem_ms = uart_remaining_ms(start_ms, timeout_ms);
        uart_status_t status = uart_receive_byte(&buf[i], rem_ms);
        if (status != UART_OK) {
            return status;
        }
    }
    return UART_OK;
}

bool uart_is_rx_ready(void)
{
    if (!s_initialized) {
        return false;
    }
    return (USART1->SR & USART_SR_RXNE) != 0U;
}

uart_status_t uart_flush_tx(uint32_t timeout_ms)
{
    if (!s_initialized) {
        return UART_ERR_NOT_INIT;
    }
    return uart_wait_flag_set(USART_SR_TC, timeout_ms);
}
