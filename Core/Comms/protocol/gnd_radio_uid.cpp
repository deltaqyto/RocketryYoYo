/**
 * @file gnd_radio_uid.cpp
 * @brief Board id source for the radio transport
 */
#include "gnd_radio_detail.h"

#include "stm32f4xx_hal.h"

namespace gnd {
    namespace radio_detail {

        void readBoardUid(uint32_t (&words)[3]) {
            const uint32_t* uid = reinterpret_cast<const uint32_t*>(UID_BASE);
            words[0] = uid[0];
            words[1] = uid[1];
            words[2] = uid[2];
        }

    } // namespace radio_detail
} // namespace gnd
