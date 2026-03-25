/**
 * @file
 * Implements CAN
 *
 * @author Aleksei Zhelonkin
 * @author Stanislav Poleshuk
 * @date 2025
 * @license FreeBSD
 */

#ifndef ZHELE_CAN_COMMON_H
#define ZHELE_CAN_COMMON_H

#include "macro_utils/enum.h"
#include "template_utils/type_list.h"

#include <zhele/clock.h>
#include <zhele/iopins.h>
#include <zhele/pinlist.h>

#include <functional>

#if defined(CAN1)
    #define CAN_TYPE_1
#elif defined(FDCAN1)
    #define CAN_TYPE_2
    #error FDCAN currently not supported.
#endif

namespace Zhele
{
    class CanBase
    {
    public:
    #if defined(CAN_TYPE_1)
        struct Modes
        {
            enum _MCR : uint32_t
            {
                TransmitFifoPriority = CAN_MCR_TXFP,
                ReceiveFifoLocked = CAN_MCR_RFLM,
                NoAutoRetransmission = CAN_MCR_NART,
                AutoWakeUp = CAN_MCR_AWUM,
                AutoBusOffMgmt = CAN_MCR_ABOM,
                TimeTriggeredComm = CAN_MCR_TTCM,
            } MCR;

            enum _BTR : uint32_t
            {
                Loopback = CAN_BTR_LBKM,
                Silent = CAN_BTR_SILM,
                Selftest = CAN_BTR_LBKM | CAN_BTR_SILM,
            } BTR;

            constexpr Modes() : MCR(static_cast<_MCR>(0)), BTR(static_cast<_BTR>(0)) {}
            constexpr Modes(Modes::_MCR mcr) : MCR(mcr) {}
            constexpr Modes(Modes::_BTR btr) : BTR(btr) {}
            constexpr Modes(Modes::_MCR mcr, Modes::_BTR btr) : MCR(mcr), BTR(btr) {}

            constexpr Modes operator| (Modes::_MCR flag)
            {
                return Modes{static_cast<Modes::_MCR>(MCR | flag), BTR};
            }

            constexpr Modes operator| (Modes::_BTR flag)
            {
                return Modes{MCR, static_cast<Modes::_BTR>(BTR | flag)};
            }
        };

        enum class Opts : uint32_t
        {
            None = 0,				///< No options (default)
            Rtr = CAN_TI0R_RTR,		///< Request Transmission
            ExtId = CAN_TI0R_IDE,	///< Extended ID,
            All = Rtr | ExtId,
        };
        DECLARE_ENUM_OPERATIONS_IN_CLASS(Opts)

        enum class RtrOpts : uint32_t
        {
            WithRtr,
            WithoutRtr,
            IgnoreRtr,
        };

        enum class Status : uint8_t
        {
            Success,				///< Success (no error)
            StuffError,				///< Bit stuffing error
            FormError,				///< Message formation error
            AcknowledgmentError,	///< Acknowledge error
            BitRecessiveError,		///< Bit recessive error
            BitDominantError,		///< Bit dominant error
            CrcError,				///< Checksum error
            MailboxFull,			///< All mailboxes are full
        };

        struct Message
        {
            Status Status;
            bool ExtId;
            bool Rtr;
            uint8_t FilterBank;
            uint32_t Id;
            uint8_t Data[8];
            uint8_t Size;
        };

        enum Baudrate : uint32_t
        {
            Baud10_000 = 10000,
            Baud20_000 = 20000,
            Baud50_000 = 50000,
            Baud83_333 = 83333,
            Baud100_000 = 100000,
            Baud125_000 = 125000,
            Baud250_000 = 250000,
            Baud500_000 = 500000,
            Baud1_000_000 = 1000000,
        };
    #endif

        using Callback = std::add_pointer_t<void(Message)>;
    };

    namespace Private
    {
    #if defined(CAN_TYPE_1)
        /**
         * @brief Implements CAN protocol.
         *
         * @tparam _Regs Register.
         * @tparam _TxIrqNumber Transmit FIFO IRQ number.
         * @tparam _Rx0IrqNumber Receive FIFO 0 IRQ number.
         * @tparam _Rx0IrqNumber Receive FIFO 1 IRQ number.
         * @tparam _SceIrqNumber Status Change Event IRQ number.
         * @tparam _ClockCtrl Clock.
         * @tparam _TxPins Tx pins.
         * @tparam _RxPins Rx pins.
         */
        template<
            typename _Regs,
            IRQn_Type _TxIrqNumber,
            IRQn_Type _Rx0IrqNumber,
            IRQn_Type _Rx1IrqNumber,
            IRQn_Type _SceIrqNumber,
            typename _ClockCtrl,
            typename _TxPins,
            typename _RxPins>
        class Can : public CanBase
        {
            union DataBuffer {
                uint8_t data8[4];
                uint32_t data32;
            };

        public:
            using TxPins = _TxPins;
            using RxPins = _RxPins;

            /**
             * @brief Initialize CAN
             *
             * @param [in] prescaler Prescaler.
             * @param [in] ts1 Segment 1 time quanta.
             * @param [in] ts2 Segment 2 time quanta.
             * @param [in] sjw Resynchronization time width.
             * @param [in] modes Bus modes.
             *
             * @returns Nothing.
             */
            static void Init(uint16_t prescaler, uint8_t ts1, uint8_t ts2, uint8_t sjw, Modes modes = Modes{});

            /**
             * @brief Initialize CAN at 87.5% sample point (CiA recommended value)
             *
             * @param [in] baudrate Baudrate.
             * @param [in] modes Bus modes.
             *
             * @returns Nothing.
             */
            static void Init(uint32_t baudrate, Modes modes = Modes{});

            /**
             * @brief Write data to bus asynchronously.
             *
             * @param [in] id Message ID.
             * @param [in] data Data buffer.
             * @param [in] size Data size.
             * @param [in] opts Options.
             *
             * @returns Write status.
             */
            static Status WriteAsync(uint32_t id, const uint8_t* data, uint8_t size, Opts opts = Opts::None);

            /**
             * @brief Write data to bus.
             *
             * @param [in] id Message ID.
             * @param [in] data Data buffer.
             * @param [in] size Data size.
             * @param [in] opts Options.
             *
             * @returns Write status.
             */
            static Status Write(uint32_t id, const uint8_t* data, uint8_t size, Opts opts = Opts::None);

            template<unsigned _Fifo>
            class Fifo
            {
                static_assert(_Fifo <= 1);

                static inline Callback _callback;

            public:
                /**
                 * @brief Read some bytes from bus.
                 *
                 * @returns Message result.
                 */
                static Message Read();

                /**
                 * @brief Setup bus filter.
                 *
                 * @param [in] bank Filter bank.
                 * @param [in] extId Use Extended ID.
                 * @param [in] list Enable ID list mode.
                 * @param [in] reg1 Register 1.
                 * @param [in] reg1 Register 2.
                 *
                 * @returns Nothing.
                 */
                static void SetupFilter(uint8_t bank, bool extId, bool list, uint32_t reg1, uint32_t reg2);

                /**
                 * @brief Setup bus filter with standard ID and mask mode.
                 *
                 * @param [in] bank Filter bank.
                 * @param [in] mask1 ID 1 mask.
                 * @param [in] id1 ID 1 identifier.
                 * @param [in] mask2 ID 2 mask.
                 * @param [in] id2 ID 2 identifier.
                 *
                 * @returns Nothing.
                 */
                static void SetupFilterStdMask(uint8_t bank, uint16_t mask1, uint16_t id1, uint16_t mask2, uint16_t id2);

                /**
                 * @brief Setup bus filter with standard ID and mask mode.
                 *
                 * @param [in] bank Filter bank.
                 * @param [in] id1 ID 1 identifier.
                 * @param [in] id2 ID 2 identifier.
                 * @param [in] id3 ID 3 identifier.
                 * @param [in] id4 ID 4 identifier.
                 *
                 * @returns Nothing.
                 */
                static void SetupFilterStdList(uint8_t bank, uint16_t id1, uint16_t id2, uint16_t id3, uint16_t id4);

                /**
                 * @brief Setup bus filter with extended ID and mask mode.
                 *
                 * @param [in] bank Filter bank.
                 * @param [in] mask ID mask.
                 * @param [in] id ID identifier.
                 *
                 * @returns Nothing.
                 */
                static void SetupFilterExtMask(uint8_t bank, uint32_t mask, uint32_t id);

                /**
                 * @brief Setup bus filter with extended ID and mask mode.
                 *
                 * @param [in] bank Filter bank.
                 * @param [in] id1 ID 1 identifier.
                 * @param [in] id2 ID 2 identifier.
                 *
                 * @returns Nothing.
                 */
                static void SetupFilterExtList(uint8_t bank, uint32_t id1, uint32_t id2);

                static void EnableFilter(uint8_t bank);

                static void DisableFilter(uint8_t bank);

                static void IrqHandler();

                /**
                 * @brief Enable interrupt.
                 *
                 * @param [in] callback Incoming message callback.
                 *
                 * @returns Nothing
                 */
                static void EnableInterrupt(Callback callback);

                /**
                 * @brief Disable interrupt.
                 *
                 * @returns Nothing
                 */
                static void DisableInterrupt();

                /**
                 * @brief Release FIFO.
                 *
                 * @returns Nothing
                 */
                static void Release();
            };

            /**
             * @brief Event IRQ handler
             *
             * @par Returns
             *  Nothing
             */
            static void EventIrqHandler();

            /**
             * @brief Error IRQ handler
             *
             * @par Returns
             *  Nothing
             */
            static void ErrorIrqHandler();

            /**
             * @brief Returns error from event.
             *
             * @returns Status from event.
             */
            static Status GetErorFromEvent(uint32_t lastevent);

            /**
             * @brief Select pins
             *
             * @tparam txPinNumber Tx pin number
             * @tparam rxPinNumber Rx pin number
             *
             * @par Returns
             *  Nothing
             */
            template<unsigned txPinNumber, unsigned rxPinNumber>
            static void SelectPins();

            /**
             * @brief Select pins.
             *
             * @param [in] txPinNumber Tx pin number
             * @param [in] rxPinNumber Rx pin number
             *
             * @par Returns
             *  Nothing
             */
            static void SelectPins(uint8_t txPinNumber, uint8_t rxPinNumber);

            /**
             * @brief Select pins
             *
             * @tparam SclPin SCL pin
             * @tparam SdaPin SDA pin
             *
             * @par Returns
             *  Nothing
             */
            template<typename TxPin, typename RxPin>
            static void SelectPins();

        private:
            /**
             * @brief Calculate value for TIxR and FiRx registers
             *
             * @tparam SclPin SCL pin
             * @tparam SdaPin SDA pin
             *
             * @par Returns
             *  Nothing
             */
            static uint32_t GetRegisterForId(uint32_t id, Opts opts = Opts::None);
        };
    #endif
    }
}

#include "impl/can.h"

#endif //! ZHELE_CAN_COMMON_H