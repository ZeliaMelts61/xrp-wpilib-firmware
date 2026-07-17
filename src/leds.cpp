#include "leds.h"
#include "ws2812.pio.h"
#include <PIOProgram.h>
#include <SerialUSB.h>

namespace xrp {


static PIOProgram ws2812Program(&ws2812_program);



bool Leds::init() {
    if (!ws2812Program.prepare(&PioInstance, &StateMachineIdx, &offset)) {
        return false;
    }

    ws2812_program_init(
        PioInstance,
        StateMachineIdx,
        offset,
        m_pin,
        800000,
        false
    );
    m_initialized=true;
    if(m_powerPin){
        pinMode(m_powerPin, PinMode::OUTPUT);
    }
    return true;
}

bool Leds::initialized()
{
    return m_initialized;
}
// static PIOProgram ledProgram();

void Leds::setLedBuffer(const std::vector<Color> &buffer)
{
    m_ledBuffer=buffer;
}

void Leds::update(){
    put_buffer(PioInstance, StateMachineIdx, m_ledBuffer);
}

void Leds::turnOn(){
    if(m_powerPin){
        digitalWrite(m_powerPin, HIGH);
    }
}

void Leds::turnOff(){
    if(m_powerPin){
        digitalWrite(m_powerPin, LOW);
    }
}

uint Leds::getPowerPin(){
    return m_powerPin;
}

uint Leds::getLedPin(){
    return m_pin;
}

/*! \brief Write a word of data to a state machine's TX FIFO, blocking if the FIFO is full
 *  \ingroup hardware_pio
 *
 * \param pio The PIO instance; e.g. \ref pio0 or \ref pio1
 * \param sm State machine index (0..3)
 * \param pixel_grb the 24 bit data value
 */
void Leds::put_pixel(PIO pio, uint sm, uint32_t pixel_grb) {
    pio_sm_put_blocking(pio, sm, pixel_grb << 8u);
}

void Leds::put_buffer(PIO pio, uint sm, const std::vector<Color>& buffer){
    for (const auto& pixel : buffer) {
        put_pixel(pio, sm, pixel.ToGRB());
    }
}

}
