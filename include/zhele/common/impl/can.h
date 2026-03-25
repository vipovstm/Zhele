/**
 * @file
 * CAN methods implementation
 * 
 * @author Aleksei Zhelonkin
 * @author Stanislav Poleshuk
 * @date 2025
 * @license FreeBSD
 */

#ifndef ZHELE_CAN_IMPL_COMMON_H
#define ZHELE_CAN_IMPL_COMMON_H

namespace Zhele
{
    constexpr CanBase::Modes::_MCR operator| (CanBase::Modes::_MCR first, CanBase::Modes::_MCR second)
    {
        return static_cast<CanBase::Modes::_MCR>(static_cast<uint32_t>(first) | static_cast<uint32_t>(second));
    }

    constexpr CanBase::Modes::_BTR operator| (CanBase::Modes::_BTR first, CanBase::Modes::_BTR second)
    {
        return static_cast<CanBase::Modes::_BTR>(static_cast<uint32_t>(first) | static_cast<uint32_t>(second));
    }

    constexpr CanBase::Modes operator| (CanBase::Modes::_MCR mcr, CanBase::Modes::_BTR btr)
    {
        return CanBase::Modes{mcr, btr};
    }

    constexpr CanBase::Modes operator| (CanBase::Modes::_BTR btr, CanBase::Modes::_MCR mcr)
    {
        return mcr | btr;
    }

    namespace Private
    {
        #define CAN_TEMPLATE_ARGS template< \
            typename _Regs, \
            IRQn_Type _TxIrqNumber, \
            IRQn_Type _Rx0IrqNumber, \
            IRQn_Type _Rx1IrqNumber, \
            IRQn_Type _SceIrqNumber, \
            typename _ClockCtrl, \
            typename _TxPins, \
            typename _RxPins>

        #define CAN_TEMPLATE_QUALIFIER Can< \
            _Regs, \
            _TxIrqNumber, \
            _Rx0IrqNumber, \
            _Rx1IrqNumber, \
            _SceIrqNumber, \
            _ClockCtrl, \
            _TxPins, \
            _RxPins>

        CAN_TEMPLATE_ARGS
        void CAN_TEMPLATE_QUALIFIER::Init(uint16_t prescaler, uint8_t ts1, uint8_t ts2, uint8_t sjw, Modes modes)
        {
            _ClockCtrl::Enable();

            // Reset CAN
            _Regs()->MCR |= CAN_MCR_RESET;

            // Enter initialization
            _Regs()->MCR = CAN_MCR_INRQ;

            // Wait for acknowledge
            while ((_Regs()->MSR & CAN_MSR_INAK) == 0);

            // Set bit timings
            _Regs()->BTR = (((ts1 - 1U) << CAN_BTR_TS1_Pos) & CAN_BTR_TS1_Msk) |
                           (((ts2 - 1U) << CAN_BTR_TS2_Pos) & CAN_BTR_TS2_Msk) |
                           (((sjw - 1U) << CAN_BTR_SJW_Pos) & CAN_BTR_SJW_Msk) |
                           (((prescaler - 1U) << CAN_BTR_BRP_Pos) & CAN_BTR_BRP_Msk);

            // Set selected modes
            _Regs()->MCR |= modes.MCR;
            _Regs()->BTR |= modes.BTR;

            // Exit initialization
            _Regs()->MCR &= ~CAN_MCR_INRQ;

            // Wait for acknowledge
            while ((_Regs()->MSR & CAN_MSR_INAK) > 0);

            // Enable interrupts
            NVIC_EnableIRQ(_Rx0IrqNumber);
            NVIC_EnableIRQ(_Rx1IrqNumber);
        }

        CAN_TEMPLATE_ARGS
        void CAN_TEMPLATE_QUALIFIER::Init(uint32_t baudrate, Modes modes)
        {
            uint16_t prescaler = _ClockCtrl::ClockFreq() / baudrate / 16;
            Init(prescaler, 13, 2, 1, modes);
        }

        CAN_TEMPLATE_ARGS
        CanBase::Status CAN_TEMPLATE_QUALIFIER::WriteAsync(uint32_t id, const uint8_t* data, uint8_t size, CanBase::Opts opts)
        {
            DataBuffer lowReg, highReg {};
            uint8_t mailbox = 0;

            // Check which transmit mailbox is empty if any
            if (_Regs()->TSR & CAN_TSR_TME0) {
                    mailbox = 0;
            } else if (_Regs()->TSR & CAN_TSR_TME1) {
                    mailbox = 1;
            } else if (_Regs()->TSR & CAN_TSR_TME2) {
                    mailbox = 2;
            } else {
                return Status::MailboxFull;
            }

            // Set ID and DLC
            _Regs()->sTxMailBox[mailbox].TIR = GetRegisterForId(id, opts);
            _Regs()->sTxMailBox[mailbox].TDTR = (size << CAN_TDT0R_DLC_Pos) & CAN_TDT0R_DLC_Msk;

            // Set data
            switch (size) {
                case 8:
                    highReg.data8[3] = data[7];
                case 7:
                    highReg.data8[2] = data[6];
                case 6:
                    highReg.data8[1] = data[5];
                case 5:
                    highReg.data8[0] = data[4];
                case 4:
                    lowReg.data8[3] = data[3];
                case 3:
                    lowReg.data8[2] = data[2];
                case 2:
                    lowReg.data8[1] = data[1];
                case 1:
                    lowReg.data8[0] = data[0];
            }
            _Regs()->sTxMailBox[mailbox].TDLR = lowReg.data32;
            _Regs()->sTxMailBox[mailbox].TDHR = highReg.data32;

            // Request transmission
            _Regs()->sTxMailBox[mailbox].TIR |= CAN_TI0R_TXRQ;

            return Status::Success;
        }

        CAN_TEMPLATE_ARGS
        CanBase::Status CAN_TEMPLATE_QUALIFIER::Write(uint32_t id, const uint8_t* data, uint8_t size, CanBase::Opts opts)
        {
            Status status;
            while ((status = WriteAsync(id, data, size, opts)) == Status::MailboxFull) {}
            return status;
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        CanBase::Message CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::Read()
        {
            DataBuffer lowReg, highReg {};
            Message msg {};

            // Get ID
            if (_Regs()->sFIFOMailBox[_Fifo].RIR & CAN_RI0R_IDE) {
                msg.ExtId = true;
                msg.Id = (_Regs()->sFIFOMailBox[_Fifo].RIR & (CAN_TI0R_EXID_Msk | CAN_TI0R_STID_Msk)) >> CAN_RI0R_EXID_Pos;
            } else {
                msg.ExtId = false;
                msg.Id = (_Regs()->sFIFOMailBox[_Fifo].RIR & CAN_RI0R_STID_Msk) >> CAN_RI0R_STID_Pos;
            }

            // Get RTR flag, DLC and Filter bank
            msg.Rtr = (_Regs()->sFIFOMailBox[_Fifo].RIR & CAN_RI0R_RTR) ? true : false;
            msg.Size = (_Regs()->sFIFOMailBox[_Fifo].RDTR & CAN_RDT0R_DLC_Msk) >> CAN_RDT0R_DLC_Pos;
            msg.FilterBank = (_Regs()->sFIFOMailBox[_Fifo].RDTR & CAN_RDT0R_FMI_Msk) >> CAN_RDT0R_FMI_Pos;

            // Get data
            lowReg.data32 = _Regs()->sFIFOMailBox[_Fifo].RDLR;
            highReg.data32 = _Regs()->sFIFOMailBox[_Fifo].RDHR;
            msg.Data[0] = lowReg.data8[0];
            msg.Data[1] = lowReg.data8[1];
            msg.Data[2] = lowReg.data8[2];
            msg.Data[3] = lowReg.data8[3];
            msg.Data[4] = highReg.data8[0];
            msg.Data[5] = highReg.data8[1];
            msg.Data[6] = highReg.data8[2];
            msg.Data[7] = highReg.data8[3];

            // Release FIFO
            Release();

            return msg;
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::SetupFilter(uint8_t bank, bool extId, bool list, uint32_t reg1, uint32_t reg2)
        {
            uint32_t filter = 1 << bank;

            // Enter initialization
            _Regs()->FMR |= CAN_FMR_FINIT;

            // Set scale
            if (extId) {
                _Regs()->FS1R |= filter;
            } else {
                _Regs()->FS1R &= ~filter;
            }

            // Set ID mode
            if (list) {
                _Regs()->FM1R |= filter;
            } else {
                _Regs()->FM1R &= ~filter;
            }

            // Select FIFO
            if constexpr (_Fifo > 0) {
                _Regs()->FFA1R |= filter;   // FIFO1
            } else {
                _Regs()->FFA1R &= ~filter;  // FIFO0
            }

            // Set registers
            _Regs()->sFilterRegister[bank].FR1 = reg1;
            _Regs()->sFilterRegister[bank].FR2 = reg2;

            // Activate filter
            _Regs()->FA1R |= filter;

            // Exit initialization
            _Regs()->FMR &= ~CAN_FMR_FINIT;
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::SetupFilterStdMask(uint8_t bank, uint16_t mask1, uint16_t id1, uint16_t mask2, uint16_t id2)
        {
            SetupFilter(bank, false, false,
                        (GetRegisterForId(mask1, Opts::ExtId) << 16) | GetRegisterForId(id1),
                        (GetRegisterForId(mask2, Opts::ExtId) << 16) | GetRegisterForId(id2));
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::SetupFilterStdList(uint8_t bank, uint16_t id1, uint16_t id2, uint16_t id3, uint16_t id4)
        {
            SetupFilter(bank, false, true,
                        (GetRegisterForId(id1) << 16) | GetRegisterForId(id2),
                        (GetRegisterForId(id3) << 16) | GetRegisterForId(id4));
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::SetupFilterExtMask(uint8_t bank, uint32_t mask, uint32_t id)
        {
            SetupFilter(bank, true, false,
                        GetRegisterForId(id, Opts::ExtId),
                        GetRegisterForId(mask, Opts::ExtId));
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::SetupFilterExtList(uint8_t bank, uint32_t id1, uint32_t id2)
        {
            SetupFilter(bank, true, true,
                        GetRegisterForId(id1, Opts::ExtId),
                        GetRegisterForId(id2, Opts::ExtId));
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::EnableFilter(uint8_t bank)
        {
            _Regs()->FA1R |= (1 << bank);
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::DisableFilter(uint8_t bank)
        {
            _Regs()->FA1R &= ~(1 << bank);
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::EnableInterrupt(Callback callback)
        {
            _callback = callback;

            if constexpr (_Fifo > 0) {
                _Regs()->IER |= CAN_IER_FMPIE1;
            } else {
                _Regs()->IER |= CAN_IER_FMPIE0;
            }
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::DisableInterrupt()
        {
            if constexpr (_Fifo > 0) {
                _Regs()->IER &= ~CAN_IER_FMPIE1;
            } else {
                _Regs()->IER &= ~CAN_IER_FMPIE0;
            }
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::Release()
        {
            if constexpr (_Fifo > 0) {
                _Regs()->RF1R |= CAN_RF1R_RFOM1;
            } else {
                _Regs()->RF0R |= CAN_RF0R_RFOM0;
            }
        }

        CAN_TEMPLATE_ARGS
        template<unsigned _Fifo>
        void CAN_TEMPLATE_QUALIFIER::Fifo<_Fifo>::IrqHandler()
        {
            bool pending = false;

            if constexpr (_Fifo > 0) {
                pending = (_Regs()->RF1R & CAN_RF1R_FMP1_Msk) > 0;
            } else {
                pending = (_Regs()->RF0R & CAN_RF0R_FMP0_Msk) > 0;
            }

            if (pending) {
                Message msg = Read();
                _callback(msg);
            }
        }

        CAN_TEMPLATE_ARGS
        uint32_t CAN_TEMPLATE_QUALIFIER::GetRegisterForId(uint32_t id, Opts opts)
        {
            if (HasAnyFlag(opts, Opts::ExtId)) {
                return ((id << CAN_TI0R_EXID_Pos) & (CAN_TI0R_EXID_Msk | CAN_TI0R_STID_Msk)) | static_cast<uint32_t>(opts);
            } else {
                return ((id << CAN_TI0R_STID_Pos) & CAN_TI0R_STID_Msk) | static_cast<uint32_t>(opts);
            }
        }
    }
}

#endif //! ZHELE_CAN_IMPL_COMMON_H