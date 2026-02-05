/**
 * @file
 * United header for CAN
 * 
 * @author Alexey Zhelonkin
 * @author Stanislav Poleshuk
 * @date 2025
 * @license FreeBSD
 */

#if defined(STM32F0)
    #include "f0/can.h"
#endif
#if defined(STM32F1)
    #include "f1/can.h"
#endif
#if defined(STM32F4)
    #include "f4/can.h"
#endif
#if defined(STM32L4)
    #include "l4/can.h"
#endif
#if defined(STM32G0)
    #include "g0/can.h"
#endif