/**
 * @file
 * Implements CAN protocol for STM32F1 series
 * 
 * @author Alexey Zhelonkin
 * @author Stanislav Poleshuk
 * @date 2025
 * @license FreeBSD
 */

#ifndef ZHELE_CAN_H
#define ZHELE_CAN_H

#include "../common/can.h"

#include "iopins.h"
#include "remap.h"

namespace Zhele
{
    namespace Private
    {
        CAN_TEMPLATE_ARGS
        void CAN_TEMPLATE_QUALIFIER::SelectPins(uint8_t txPinNumber, uint8_t rxPinNumber)
        {
            if(txPinNumber != rxPinNumber)
            {
                return;
            }

            using Type = typename TxPins::DataType;

            _TxPins::Enable();
            Type maskTx(1 << txPinNumber);
            TxPins::SetConfiguration(TxPins::AltFunc, maskTx);

            _RxPins::Enable();
            Type maskRx(1 << rxPinNumber);
            RxPins::SetConfiguration(RxPins::In, maskRx);

            if (txPinNumber == 1)
            {
                Clock::AfioClock::Enable();
                Zhele::IO::Private::PeriphRemap<_ClockCtrl>::Set(2);
            }
            else if (txPinNumber == 2)
            {
                Clock::AfioClock::Enable();
                Zhele::IO::Private::PeriphRemap<_ClockCtrl>::Set(3);
            }
        }

        CAN_TEMPLATE_ARGS
        template<unsigned txPinNumber, unsigned rxPinNumber>
        void CAN_TEMPLATE_QUALIFIER::SelectPins()
        {
            using TxPin = typename _TxPins::template Pin<txPinNumber>;
            TxPin::Port::Enable();
            TxPin::template SetConfiguration<TxPin::Configuration::AltFunc>();

            using RxPin = typename _RxPins::template Pin<rxPinNumber>;
            if constexpr (!std::is_same_v<typename RxPin::Port, typename TxPin::Port>)
            {
                RxPin::Port::Enable();
            }
            RxPin::template SetConfiguration<RxPin::Configuration::In>();

            if constexpr (txPinNumber == 1)
            {
                Clock::AfioClock::Enable();
                Zhele::IO::Private::PeriphRemap<_ClockCtrl>::Set(2);
            }
            else if constexpr (txPinNumber == 2)
            {
                Clock::AfioClock::Enable();
                Zhele::IO::Private::PeriphRemap<_ClockCtrl>::Set(3);
            }
        }

        CAN_TEMPLATE_ARGS
        template<typename TxPin, typename RxPin>
        void CAN_TEMPLATE_QUALIFIER::SelectPins()
        {
            const unsigned txPinIndex = _TxPins::template IndexOf<TxPin>;
            const unsigned rxPinIndex = _RxPins::template IndexOf<RxPin>;

            static_assert(txPinIndex >= 0);
            static_assert(rxPinIndex >= 0);

            SelectPins<txPinIndex, rxPinIndex>();
        }

        using CAN1TxPins = IO::PinList<IO::Pa12, IO::Pb9, IO::Pd1>;
        using CAN1RxPins = IO::PinList<IO::Pa11, IO::Pb8, IO::Pd0>;
        IO_STRUCT_WRAPPER(CAN1, CAN1Regs, CAN_TypeDef);

    #if defined(CAN2)
        using CAN2TxPins = IO::PinList<IO::Pb10>;
        using CAN2RxPins = IO::PinList<IO::Pb11>;
        IO_STRUCT_WRAPPER(CAN2, CAN2Regs, CAN_TypeDef);
    #endif
    }

    using Can1 = Private::Can<Private::CAN1Regs, CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_RX1_IRQn, CAN1_SCE_IRQn, Clock::Can1Clock, Private::CAN1TxPins, Private::CAN1RxPins>;
#if defined(CAN2)
    using Can2 = Private::Can<Private::CAN2Regs, CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_RX1_IRQn, CAN2_SCE_IRQn, Clock::Can2Clock, Private::CAN2TxPins, Private::CAN2RxPins>;
#endif
}

#endif //! ZHELE_I2C_H