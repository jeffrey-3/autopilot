#include "common/chip/lora.h"

#include "platform/clock.h"
#include "platform/registers.h"

namespace {

// Sub-GHz radio commands (RM0461 section 4.8)
constexpr uint8_t CMD_SET_STANDBY = 0x80;
constexpr uint8_t CMD_SET_RX = 0x82;
constexpr uint8_t CMD_SET_TX = 0x83;
constexpr uint8_t CMD_SET_PACKETTYPE = 0x8A;
constexpr uint8_t CMD_SET_RFFREQUENCY = 0x86;
constexpr uint8_t CMD_SET_TXPARAMS = 0x8E;
constexpr uint8_t CMD_SET_PACONFIG = 0x95;
constexpr uint8_t CMD_SET_BUFFERBASEADDRESS = 0x8F;
constexpr uint8_t CMD_SET_MODULATIONPARAMS = 0x8B;
constexpr uint8_t CMD_SET_PACKETPARAMS = 0x8C;
constexpr uint8_t CMD_SET_TCXOMODE = 0x97;
constexpr uint8_t CMD_CALIBRATE = 0x89;
constexpr uint8_t CMD_CFG_DIOIRQ = 0x08;
constexpr uint8_t CMD_CLR_IRQSTATUS = 0x02;
constexpr uint8_t CMD_GET_IRQSTATUS = 0x12;
constexpr uint8_t CMD_GET_RXBUFFERSTATUS = 0x13;
constexpr uint8_t CMD_GET_PACKETSTATUS = 0x14;
constexpr uint8_t CMD_WRITE_REGISTER = 0x0D;
constexpr uint8_t CMD_WRITE_BUFFER = 0x0E;
constexpr uint8_t CMD_READ_BUFFER = 0x1E;

// IRQ bits (RM0461 Table 29)
constexpr uint16_t IRQ_TX_DONE = 0x0001;
constexpr uint16_t IRQ_RX_DONE = 0x0002;
constexpr uint16_t IRQ_HEADER_VALID = 0x0010;
constexpr uint16_t IRQ_HEADER_ERR = 0x0020;
constexpr uint16_t IRQ_CRC_ERR = 0x0040;
constexpr uint16_t IRQ_TIMEOUT = 0x0200;

// Bring-up radio settings.
constexpr uint32_t LORA_FREQ_HZ = 915000000UL; // 900 MHz ISM band
constexpr uint32_t PLL_STEP_NUM = 33554432UL;  // 2^25
constexpr uint32_t PLL_STEP_DEN = 32000000UL;  // HSE32
constexpr uint32_t RF_FREQ_WORD =
    static_cast<uint32_t>((static_cast<uint64_t>(LORA_FREQ_HZ) * PLL_STEP_NUM) /
                          PLL_STEP_DEN);

constexpr uint8_t LORA_SF = 0x07; // SF7
constexpr uint8_t LORA_BW = 0x04; // 125 kHz
constexpr uint8_t LORA_CR = 0x01; // 4/5
constexpr uint8_t LORA_LDRO = 0x00;
constexpr uint8_t LORA_PREAMBLE = 8U;
constexpr uint8_t LORA_CRC_ON = 0x01;
constexpr uint8_t LORA_IQ_NORMAL = 0x00;

// RFO_HP (high-power PA), up to +14 dBm config, then minimum -9 dBm (0xF7).
constexpr uint8_t PA_CONFIG_DUTY = 0x02;
constexpr uint8_t PA_CONFIG_HPMax = 0x02;
constexpr uint8_t PA_CONFIG_SEL_HP = 0x00;
constexpr uint8_t PA_CONFIG_LUT = 0x01;
constexpr uint8_t TX_POWER_MIN = 0xF7; // -9 dBm on HP PA
constexpr uint8_t TX_RAMP_200US = 0x04;

constexpr uint8_t TCXO_TRIM_1V7 = 0x01;
constexpr uint32_t TCXO_TIMEOUT_10MS = 640UL; // x 15.625 us = 10 ms

constexpr uint32_t TX_TIMEOUT_MS = 2000UL;
constexpr uint32_t BUSY_TIMEOUT_US = 100000UL;
constexpr uint32_t SPI_TIMEOUT_LOOPS = 100000UL;

uint8_t hi8(uint16_t value) {
    return static_cast<uint8_t>(value >> 8);
}

uint8_t lo8(uint16_t value) {
    return static_cast<uint8_t>(value & 0xFFU);
}

} // namespace

void Lora::set_tx_switch(bool tx) const {
    if (tx == tx_high_) {
        tr_switch_.set();
    } else {
        tr_switch_.clear();
    }
}

bool Lora::wait_busy() const {
    for (uint32_t waited = 0U; waited < BUSY_TIMEOUT_US; waited += 10U) {
        if ((PWR_SR2 & PWR_SR2_RFBUSYS) == 0U) {
            return true;
        }
        clock_delay_us(10U);
    }
    return (PWR_SR2 & PWR_SR2_RFBUSYS) == 0U;
}

bool Lora::spi_transfer(uint8_t tx, uint8_t& rx) const {
    uint32_t timeout = SPI_TIMEOUT_LOOPS;
    while ((SUBGHZSPI_SR & SUBGHZSPI_SR_TXE) == 0U) {
        if (--timeout == 0U) {
            return false;
        }
    }
    *reinterpret_cast<volatile uint8_t*>(SUBGHZSPI_DR_ADDR) = tx;

    timeout = SPI_TIMEOUT_LOOPS;
    while ((SUBGHZSPI_SR & SUBGHZSPI_SR_RXNE) == 0U) {
        if (--timeout == 0U) {
            return false;
        }
    }
    rx = static_cast<uint8_t>(SUBGHZSPI_DR & 0xFFUL);
    return true;
}

bool Lora::write_command(uint8_t opcode, const uint8_t* params,
                         uint32_t len) const {
    if (!wait_busy()) {
        return false;
    }
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    uint8_t rx = 0;
    bool ok = spi_transfer(opcode, rx);
    for (uint32_t i = 0U; ok && i < len; ++i) {
        ok = spi_transfer(params[i], rx);
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U); // allow tSW before RFBUSYS is valid
    if (!wait_busy()) {
        ok = false;
    }
    return ok;
}

bool Lora::read_command(uint8_t opcode, uint8_t* data, uint32_t len) const {
    if (!wait_busy()) {
        return false;
    }
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    uint8_t rx = 0;
    bool ok = spi_transfer(opcode, rx);
    if (ok) {
        ok = spi_transfer(0x00, rx); // discard status byte
    }
    for (uint32_t i = 0U; ok && i < len; ++i) {
        ok = spi_transfer(0xFF, rx);
        if (ok) {
            data[i] = rx;
        }
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);
    if (!wait_busy()) {
        ok = false;
    }
    return ok;
}

bool Lora::write_buffer(uint8_t offset, const uint8_t* data,
                        uint32_t len) const {
    if (!wait_busy()) {
        return false;
    }
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    uint8_t rx = 0;
    bool ok = spi_transfer(CMD_WRITE_BUFFER, rx);
    if (ok) {
        ok = spi_transfer(offset, rx);
    }
    for (uint32_t i = 0U; ok && i < len; ++i) {
        ok = spi_transfer(data[i], rx);
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);
    if (!wait_busy()) {
        ok = false;
    }
    return ok;
}

bool Lora::read_buffer(uint8_t offset, uint8_t* data, uint32_t len) const {
    if (!wait_busy()) {
        return false;
    }
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    uint8_t rx = 0;
    bool ok = spi_transfer(CMD_READ_BUFFER, rx);
    if (ok) {
        ok = spi_transfer(offset, rx);
    }
    if (ok) {
        ok = spi_transfer(0x00, rx); // status byte
    }
    for (uint32_t i = 0U; ok && i < len; ++i) {
        ok = spi_transfer(0xFF, rx);
        if (ok) {
            data[i] = rx;
        }
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);
    if (!wait_busy()) {
        ok = false;
    }
    return ok;
}

bool Lora::write_register(uint16_t addr, uint8_t value) const {
    if (!wait_busy()) {
        return false;
    }
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    uint8_t rx = 0;
    bool ok = spi_transfer(CMD_WRITE_REGISTER, rx);
    if (ok) {
        ok = spi_transfer(hi8(addr), rx);
    }
    if (ok) {
        ok = spi_transfer(lo8(addr), rx);
    }
    if (ok) {
        ok = spi_transfer(value, rx);
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);
    if (!wait_busy()) {
        ok = false;
    }
    return ok;
}

bool Lora::set_standby() const {
    const uint8_t standby_cfg[1] = {0x00}; // standby with RC13M
    return write_command(CMD_SET_STANDBY, standby_cfg, sizeof(standby_cfg));
}

bool Lora::clear_irq() const {
    const uint8_t irq_mask[2] = {0xFF, 0xFF};
    return write_command(CMD_CLR_IRQSTATUS, irq_mask, sizeof(irq_mask));
}

bool Lora::get_irq(uint16_t& irq) const {
    uint8_t status[2] = {0, 0};
    if (!read_command(CMD_GET_IRQSTATUS, status, sizeof(status))) {
        return false;
    }
    irq = static_cast<uint16_t>((static_cast<uint16_t>(status[0]) << 8) |
                                static_cast<uint16_t>(status[1]));
    return true;
}

bool Lora::init() const {
    set_tx_switch(false);

    // Enable the SUBGHZSPI clock and release the radio from reset.
    RCC_APB3ENR |= RCC_APB3ENR_SUBGHZSPIEN;
    (void)RCC_APB3ENR;
    RCC_CSR &= ~RCC_CSR_RFRST;
    uint32_t reset_timeout = 1000000UL;
    while ((RCC_CSR & RCC_CSR_RFRSTF) != 0U) {
        if (--reset_timeout == 0U) {
            return false;
        }
    }

    // Software NSS (idle high), clear radio busy wake flag.
    PWR_CR1 &= ~PWR_CR1_SUBGHZSPINSSSEL;
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    PWR_SCR = PWR_SCR_CWRFBUSYF;

    // SUBGHZSPI: master, mode 0, 8-bit, MSB first, software NSS, 4 MHz.
    SUBGHZSPI_CR1 = 0U;
    SUBGHZSPI_CR2 = SUBGHZSPI_CR2_FRXTH | SUBGHZSPI_CR2_DS_8BIT;
    SUBGHZSPI_CR1 = SUBGHZSPI_CR1_MSTR | SUBGHZSPI_CR1_SSI |
                    SUBGHZSPI_CR1_SSM | SUBGHZSPI_CR1_BR_DIV8 |
                    SUBGHZSPI_CR1_SPE;

    // Wake the radio from sleep: hold NSS low until RFBUSY goes low.
    PWR_SUBGHZSPICR &= ~PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);
    if (!wait_busy()) {
        PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
        return false;
    }
    PWR_SUBGHZSPICR |= PWR_SUBGHZSPICR_NSS;
    clock_delay_us(2U);

    if (!set_standby()) {
        return false;
    }

    // LoRa packet type must be the first configuration command.
    const uint8_t packet_type[1] = {0x01}; // LoRa
    if (!write_command(CMD_SET_PACKETTYPE, packet_type,
                       sizeof(packet_type))) {
        return false;
    }

    // TCXO is powered externally; tell the radio to use HSE32 with a 10 ms
    // ready timeout.
    const uint8_t tcxo[4] = {
        TCXO_TRIM_1V7,
        static_cast<uint8_t>((TCXO_TIMEOUT_10MS >> 16) & 0xFFU),
        static_cast<uint8_t>((TCXO_TIMEOUT_10MS >> 8) & 0xFFU),
        static_cast<uint8_t>(TCXO_TIMEOUT_10MS & 0xFFU),
    };
    if (!write_command(CMD_SET_TCXOMODE, tcxo, sizeof(tcxo))) {
        return false;
    }

    // Run full radio calibration (RC64K, RC13M, PLL, ADC, image) now that
    // HSE32 is running.
    const uint8_t cal[1] = {0x7F};
    if (!write_command(CMD_CALIBRATE, cal, sizeof(cal))) {
        return false;
    }

    // Modulation: SF7, BW 125 kHz, CR 4/5, LDRO off.
    const uint8_t mod[4] = {LORA_SF, LORA_BW, LORA_CR, LORA_LDRO};
    if (!write_command(CMD_SET_MODULATIONPARAMS, mod, sizeof(mod))) {
        return false;
    }

    // Packet params: preamble 8, explicit header, max length for RX, CRC on,
    // normal IQ.
    const uint8_t pkt[6] = {
        0x00, LORA_PREAMBLE, 0x00, 0xFF, LORA_CRC_ON, LORA_IQ_NORMAL};
    if (!write_command(CMD_SET_PACKETPARAMS, pkt, sizeof(pkt))) {
        return false;
    }

    // RF frequency: 915 MHz.
    const uint8_t freq[4] = {
        static_cast<uint8_t>((RF_FREQ_WORD >> 24) & 0xFFU),
        static_cast<uint8_t>((RF_FREQ_WORD >> 16) & 0xFFU),
        static_cast<uint8_t>((RF_FREQ_WORD >> 8) & 0xFFU),
        static_cast<uint8_t>(RF_FREQ_WORD & 0xFFU),
    };
    if (!write_command(CMD_SET_RFFREQUENCY, freq, sizeof(freq))) {
        return false;
    }

    // High-power PA (RFO_HP) and minimum TX power -9 dBm.
    const uint8_t pa[4] = {PA_CONFIG_DUTY, PA_CONFIG_HPMax, PA_CONFIG_SEL_HP,
                           PA_CONFIG_LUT};
    if (!write_command(CMD_SET_PACONFIG, pa, sizeof(pa))) {
        return false;
    }
    const uint8_t tx_params[2] = {TX_POWER_MIN, TX_RAMP_200US};
    if (!write_command(CMD_SET_TXPARAMS, tx_params, sizeof(tx_params))) {
        return false;
    }
    // Better TX resistance to antenna mismatch for the HP PA.
    if (!write_register(0x08D8, 0x1E)) {
        return false;
    }
    if (!write_register(0x08E7, 0x38)) { // OCP for HP PA (140 mA max)
        return false;
    }

    // LoRa private network sync word 0x1424.
    if (!write_register(0x0740, 0x14)) {
        return false;
    }
    if (!write_register(0x0741, 0x24)) {
        return false;
    }

    // TX buffer at 0x80, RX buffer at 0x00.
    const uint8_t base_addr[2] = {0x80, 0x00};
    if (!write_command(CMD_SET_BUFFERBASEADDRESS, base_addr,
                       sizeof(base_addr))) {
        return false;
    }

    // Enable TX/RX done, header valid/error, CRC error, timeout IRQs.
    const uint16_t irq_mask = IRQ_TX_DONE | IRQ_RX_DONE | IRQ_HEADER_VALID |
                              IRQ_HEADER_ERR | IRQ_CRC_ERR | IRQ_TIMEOUT;
    const uint8_t dio_irq[8] = {
        hi8(irq_mask), lo8(irq_mask), hi8(irq_mask), lo8(irq_mask),
        0x00,          0x00,          0x00,          0x00,
    };
    if (!write_command(CMD_CFG_DIOIRQ, dio_irq, sizeof(dio_irq))) {
        return false;
    }

    return clear_irq();
}

bool Lora::send(const uint8_t* data, uint8_t len) const {
    if ((data == nullptr) || (len == 0U)) {
        return false;
    }

    set_tx_switch(false);
    if (!set_standby()) {
        return false;
    }

    const uint8_t pkt[6] = {
        0x00, LORA_PREAMBLE, 0x00, len, LORA_CRC_ON, LORA_IQ_NORMAL};
    if (!write_command(CMD_SET_PACKETPARAMS, pkt, sizeof(pkt))) {
        return false;
    }
    if (!clear_irq()) {
        return false;
    }
    if (!write_buffer(0x80, data, len)) {
        return false;
    }

    set_tx_switch(true);
    const uint8_t tx_timeout[3] = {0x00, 0x00, 0x00}; // timeout disabled
    if (!write_command(CMD_SET_TX, tx_timeout, sizeof(tx_timeout))) {
        set_tx_switch(false);
        return false;
    }

    uint16_t irq = 0;
    bool tx_done = false;
    for (uint32_t waited_ms = 0U; waited_ms < TX_TIMEOUT_MS; ++waited_ms) {
        if (!get_irq(irq)) {
            break;
        }
        if ((irq & (IRQ_TX_DONE | IRQ_TIMEOUT | IRQ_CRC_ERR |
                    IRQ_HEADER_ERR)) != 0U) {
            tx_done = ((irq & IRQ_TX_DONE) != 0U) &&
                      ((irq & IRQ_TIMEOUT) == 0U);
            break;
        }
        clock_delay_us(1000U);
    }

    set_tx_switch(false);
    (void)clear_irq();
    return tx_done;
}

bool Lora::start_receive() const {
    set_tx_switch(false);
    if (!set_standby()) {
        return false;
    }

    const uint8_t pkt[6] = {
        0x00, LORA_PREAMBLE, 0x00, 0xFF, LORA_CRC_ON, LORA_IQ_NORMAL};
    if (!write_command(CMD_SET_PACKETPARAMS, pkt, sizeof(pkt))) {
        return false;
    }
    if (!clear_irq()) {
        return false;
    }

    const uint8_t rx_timeout[3] = {0xFF, 0xFF, 0xFF}; // continuous RX
    return write_command(CMD_SET_RX, rx_timeout, sizeof(rx_timeout));
}

bool Lora::poll_receive(uint8_t* data, uint8_t& len, uint8_t max_len,
                        int16_t& rssi_dbm, bool& crc_ok) const {
    uint16_t irq = 0;
    if (!get_irq(irq)) {
        return false;
    }

    if ((irq & IRQ_RX_DONE) == 0U) {
        if ((irq & (IRQ_HEADER_ERR | IRQ_TIMEOUT)) != 0U) {
            (void)clear_irq();
        }
        return false;
    }

    crc_ok = (irq & (IRQ_CRC_ERR | IRQ_HEADER_ERR)) == 0U;

    uint8_t rx_status[2] = {0, 0};
    if (!read_command(CMD_GET_RXBUFFERSTATUS, rx_status,
                      sizeof(rx_status))) {
        (void)clear_irq();
        return false;
    }
    const uint8_t payload_len = rx_status[0];
    const uint8_t offset = rx_status[1];
    const uint8_t copy_len = (payload_len < max_len) ? payload_len : max_len;
    if ((copy_len > 0U) && (data != nullptr)) {
        if (!read_buffer(offset, data, copy_len)) {
            (void)clear_irq();
            return false;
        }
    }
    len = copy_len;

    uint8_t packet_status[3] = {0, 0, 0};
    if (read_command(CMD_GET_PACKETSTATUS, packet_status,
                     sizeof(packet_status))) {
        rssi_dbm = -static_cast<int16_t>(packet_status[0]) / 2;
    } else {
        rssi_dbm = 0;
    }

    (void)clear_irq();
    return true;
}
