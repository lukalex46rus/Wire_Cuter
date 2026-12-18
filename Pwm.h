// Pwm.h ////////////////////////////////////////////////////////////////////////
//// Аппаратурный PWM на Timer1 (ATmega328P): канал OC1A=D9 или OC1B=D10. //////
////                                                                           //
//// ЧИСТОЕ ЖЕЛЕЗО. Не знает про серву, углы, механику и проект целиком —      //
//// Config.h не включается. Копируется в любой проект как есть.               //
////                                                                           //
//// Fast PWM mode 14 (WGM13:0=1110), TOP=ICR1, предделитель 8.                //
//// При 16 МГц тик = 0.5 мкс, значит OCR = мкс * 2.                           //
//// Период 20000 мкс -> ICR1 = 39999 -> 40000 тиков = 50 Гц.                  //
////                                                                           //
//// Ноль прерываний, ноль CPU на удержание. Timer0 (micros/millis) не тронут, //
//// джиттера шаговику нет — в отличие от библиотеки Servo.                    //
////                                                                           //
//// ДВА канала делят таймер. Период у них ОБЩИЙ: begin() настраивает Timer1   //
//// один раз, повторный вызов не сбрасывает TCNT1 и не трогает COM соседа.    //
//// Попытка задать второй канал с ДРУГИМ периодом отклоняется (BadMode) —     //
//// иначе первый канал молча поехал бы не с той частотой.                     //
////                                                                           //
//// РАСКЛАДКА CUTER: нож на D10 (OC1B). D9 (OC1A) свободен после переноса     //
//// строки клавиатуры на D6 — второй канал создавать можно. Строки сейчас     //
//// {6, 13, 11, 12}, столбцы {17, 16, 15, 14}: D9 не задействован.            //
////                                                                           //
//// Таймер продолжает считать, даже когда все каналы detached. Останавливать  //
//// его ради экономии не стал бы: рестарт дёрнул бы фазу у живого канала.     //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "fastGPIO.h"

namespace pwm {
namespace detail {

// Период настроенного Timer1. 0 = таймер ещё не поднят.
// inline-функция с local static -> одна копия на всю программу (C++11).
inline uint16_t& timerPeriod() noexcept { static uint16_t p = 0; return p; }

} // namespace detail

template<uint8_t PIN, uint16_t PERIOD_US>
class Channel {
    static_assert(PIN == 9 || PIN == 10,
                  "pwm::Channel: Timer1 — только D9 (OC1A) или D10 (OC1B)");
    static_assert(PERIOD_US >= 100 && PERIOD_US <= 32000,
                  "pwm::Channel: период 100..32000 мкс (тик 0.5 мкс, TOP в uint16)");

    using Out = gpio::Static<PIN>;
    static constexpr bool useB() noexcept { return PIN == 10; }

    static void writeReg(uint16_t us) noexcept {
        const uint16_t ticks = static_cast<uint16_t>(us * 2UL);
        if (useB()) OCR1B = ticks; else OCR1A = ticks;
    }

public:
    static constexpr uint16_t periodUs() noexcept { return PERIOD_US; }

    static gpio::Err begin() noexcept {
        const gpio::Err e = Out::begin(gpio::Mode::Output);
        if (e != gpio::Err::Ok) return e;

        const uint16_t cur = detail::timerPeriod();
        if (cur == 0) {
            TCCR1A = _BV(WGM11);                                           // mode 14, каналы пока отключены
            TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);                  // TOP=ICR1, /8
            TCNT1  = 0;
            ICR1   = static_cast<uint16_t>(PERIOD_US * 2UL - 1UL);
            detail::timerPeriod() = PERIOD_US;
        } else if (cur != PERIOD_US) {
            return gpio::Err::BadMode;                                     // конфликт периодов между каналами
        }
        return gpio::Err::Ok;
    }

    void attach() noexcept {
        Out::begin(gpio::Mode::Output);
        writeReg(us_);                                                     // уровень ДО включения PWM
        TCCR1A |= useB() ? _BV(COM1B1) : _BV(COM1A1);
        attached_ = true;
    }

    // Пин не оставляем висеть: держим LOW как обычный GPIO.
    void detach() noexcept {
        TCCR1A &= static_cast<uint8_t>(~(useB() ? _BV(COM1B1) : _BV(COM1A1)));
        Out::write(false);
        attached_ = false;
    }

    void writeUs(uint16_t us) noexcept {
        if (us > PERIOD_US) us = PERIOD_US;                                // OCR выше TOP дал бы 100% заполнения
        us_ = us;
        writeReg(us_);
    }

    bool     isAttached() const noexcept { return attached_; }
    uint16_t currentUs()  const noexcept { return us_; }

private:
    uint16_t us_       = 0;
    bool     attached_ = false;
};

} // namespace pwm //