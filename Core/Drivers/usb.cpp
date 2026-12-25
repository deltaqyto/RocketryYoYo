/**
 * @file usb.cpp
 * @brief USB serial console and mass storage on OTG FS
 */
#include "usb.h"

#include <string.h>

#include "main.h"
#include "usbd_core.h"
#include "usbd_ctlreq.h"
#include "usbd_def.h"
#include "usbd_ioreq.h"

/*
 * Implemented by claude
 * One class carries both functions, since the ST library in this tree ships neither a mass storage class nor the composite builder.
 * The console is a CDC ACM pair of interfaces grouped by an interface association, and the drive is SCSI over bulk only transport.
 * The console runs entirely from the interrupt. The drive only moves packets there and every command is carried out in update(), since a volume is free to take its time and to share buses with the main loop.
 */

extern "C" USBD_HandleTypeDef hUsbDeviceFS;
extern "C" PCD_HandleTypeDef hpcd_USB_OTG_FS;

namespace {

    // pid.codes test pair, for private use only
    constexpr uint16_t kVendorId = 0x1209;
    constexpr uint16_t kProductId = 0x0001;

    constexpr const char* kManufacturer = "Yoyo";
    constexpr const char* kProduct = "Yoyo mk2";

    constexpr uint8_t kCdcControlInterface = 0;
    constexpr uint8_t kCdcDataInterface = 1;
    constexpr uint8_t kMscInterface = 2;
    constexpr uint8_t kInterfaceCount = 3;

    // The core refuses requests addressed to any interface past this
    static_assert(USBD_MAX_NUM_INTERFACES >= kInterfaceCount, "Raise USBD_MAX_NUM_INTERFACES to 3 in CubeMX");

    constexpr uint8_t kCdcInEp = 0x81;
    constexpr uint8_t kCdcOutEp = 0x01;
    constexpr uint8_t kCdcNotifyEp = 0x82;
    constexpr uint8_t kMscInEp = 0x83;
    constexpr uint8_t kMscOutEp = 0x03;

    constexpr uint16_t kPacketBytes = 64;
    constexpr uint16_t kNotifyBytes = 8;

    // FIFO RAM is 1.25 KB, shared by the receive FIFO and one transmit FIFO per IN endpoint
    constexpr uint32_t kFifoWords = 320;
    constexpr uint16_t kRxFifoWords = 128;

    // Indexed by IN endpoint number
    constexpr uint16_t kTxFifoWords[] = {16, 64, 16, 64};
    constexpr uint8_t kTxFifoCount = sizeof(kTxFifoWords) / sizeof(kTxFifoWords[0]);

    constexpr uint32_t fifoTotal() {
        uint32_t total = kRxFifoWords;
        for (uint8_t i = 0; i < kTxFifoCount; i++) {
            total += kTxFifoWords[i];
        }
        return total;
    }

    static_assert(fifoTotal() <= kFifoWords, "FIFOs overrun the FIFO RAM");

    // Only the LED sits lower. The host retries whatever the device NAKs, so nothing here is urgent
    constexpr uint32_t kIrqPriority = (1U << __NVIC_PRIO_BITS) - 2U;

    constexpr uint8_t kSetLineCoding = 0x20;
    constexpr uint8_t kGetLineCoding = 0x21;
    constexpr uint8_t kSetControlLineState = 0x22;
    constexpr uint8_t kSendBreak = 0x23;
    constexpr uint16_t kLineStateDtr = 0x0001;
    constexpr uint8_t kNoRequest = 0xFF;

    // Powers of two, so a free running index masks straight into the ring
    constexpr uint32_t kTxBytes = 2048;
    constexpr uint32_t kRxBytes = 512;
    static_assert((kTxBytes & (kTxBytes - 1)) == 0 && (kRxBytes & (kRxBytes - 1)) == 0, "Rings must be a power of two");

    constexpr uint8_t kGetMaxLun = 0xFE;
    constexpr uint8_t kBotReset = 0xFF;

    constexpr uint32_t kCbwSignature = 0x43425355;
    constexpr uint32_t kCswSignature = 0x53425355;
    constexpr uint32_t kCbwBytes = 31;
    constexpr uint32_t kCswBytes = 13;
    constexpr uint8_t kCbwToHost = 0x80;
    constexpr uint8_t kMaxCdbBytes = 16;

    constexpr uint8_t kCswPassed = 0;
    constexpr uint8_t kCswFailed = 1;
    constexpr uint8_t kCswPhaseError = 2;

    constexpr uint8_t kTestUnitReady = 0x00;
    constexpr uint8_t kRequestSense = 0x03;
    constexpr uint8_t kInquiry = 0x12;
    constexpr uint8_t kModeSense6 = 0x1A;
    constexpr uint8_t kStartStopUnit = 0x1B;
    constexpr uint8_t kPreventAllowRemoval = 0x1E;
    constexpr uint8_t kReadFormatCapacities = 0x23;
    constexpr uint8_t kReadCapacity10 = 0x25;
    constexpr uint8_t kRead10 = 0x28;
    constexpr uint8_t kWrite10 = 0x2A;
    constexpr uint8_t kVerify10 = 0x2F;
    constexpr uint8_t kSynchronizeCache10 = 0x35;
    constexpr uint8_t kModeSense10 = 0x5A;

    struct Sense {
        uint8_t key;
        uint8_t asc;
        uint8_t ascq;
    };

    constexpr Sense kNoSense{0x00, 0x00, 0x00};
    constexpr Sense kMediumAbsent{0x02, 0x3A, 0x00};
    constexpr Sense kReadFault{0x03, 0x11, 0x00};
    constexpr Sense kWriteFault{0x03, 0x0C, 0x00};
    constexpr Sense kBadOpcode{0x05, 0x20, 0x00};
    constexpr Sense kBadAddress{0x05, 0x21, 0x00};
    constexpr Sense kBadField{0x05, 0x24, 0x00};
    constexpr Sense kMediumChanged{0x06, 0x28, 0x00};
    constexpr Sense kWriteProtected{0x07, 0x27, 0x00};

    constexpr uint32_t kSenseBytes = 18;
    constexpr uint32_t kInquiryBytes = 36;

    // Space padded to the widths INQUIRY gives them
    constexpr char kInquiryVendor[] = "Yoyo    ";
    constexpr char kInquiryProduct[] = "Yoyo mk2 drive  ";
    constexpr char kInquiryRevision[] = "1.00";
    static_assert(sizeof(kInquiryVendor) == 9 && sizeof(kInquiryProduct) == 17 && sizeof(kInquiryRevision) == 5, "INQUIRY fields are fixed width");

    constexpr uint32_t kBufferBytes = usb::kMaxTransferBlocks * usb::kBlockBytes;

    // Bulk only transport. The interrupt moves the transport out of any state that waits on the bus, and update() out of any that waits on work.
    // A bus reset, a reconfiguration or a BOT reset can still move it while update() is working, so update() reads the generation first and only commits a transition if it has not changed.
    enum class Bot : uint8_t {
        kIdle, // CBW receive armed
        kCommand, // CBW received
        kSendPending, // next data due to go to the host, or the CSW once none is left
        kDataIn, // data in flight to the host
        kDataOut, // data in flight from the host
        kWritePending, // blocks received and due to be written
        kHalted, // data IN stalled, CSW waiting for the host to clear it
        kStatus, // CSW in flight
        kError, // invalid CBW, left only by a BOT reset
    };

    struct Command {
        uint32_t tag;
        uint32_t host_bytes;
        uint32_t moved_bytes;
        bool to_host;
        uint8_t cdb[kMaxCdbBytes];
        uint32_t block;
        uint32_t blocks_left;
        uint32_t chunk_blocks;
        usb::Volume* volume; // held for the whole command, so setVolume() only reaches the next one
    };

    constexpr uint16_t kConfigBytes = 98;

    alignas(4) uint8_t g_device_desc[USB_LEN_DEV_DESC] = {
        USB_LEN_DEV_DESC,
        USB_DESC_TYPE_DEVICE,
        0x00, 0x02, // USB 2.0
        0xEF, 0x02, 0x01, // Miscellaneous class with interface associations
        USB_MAX_EP0_SIZE,
        LOBYTE(kVendorId), HIBYTE(kVendorId),
        LOBYTE(kProductId), HIBYTE(kProductId),
        0x00, 0x01, // Release 1.00
        USBD_IDX_MFC_STR,
        USBD_IDX_PRODUCT_STR,
        USBD_IDX_SERIAL_STR,
        USBD_MAX_NUM_CONFIGURATION,
    };

    // The core writes the descriptor type back into byte 1, so this cannot live in flash
    alignas(4) uint8_t g_config_desc[] = {
        // Self powered, 100 mA
        9, USB_DESC_TYPE_CONFIGURATION, LOBYTE(kConfigBytes), HIBYTE(kConfigBytes), kInterfaceCount, 1, 0, 0xC0, 50,

        // Console: CDC ACM, the control and data interfaces tied together
        8, USB_DESC_TYPE_IAD, kCdcControlInterface, 2, 0x02, 0x02, 0x01, 0,

        9, USB_DESC_TYPE_INTERFACE, kCdcControlInterface, 0, 1, 0x02, 0x02, 0x01, 0,
        5, 0x24, 0x00, 0x10, 0x01, // Header, CDC 1.10
        5, 0x24, 0x01, 0x00, kCdcDataInterface, // Call management, none
        4, 0x24, 0x02, 0x02, // ACM, line coding and line state
        5, 0x24, 0x06, kCdcControlInterface, kCdcDataInterface, // Union
        7, USB_DESC_TYPE_ENDPOINT, kCdcNotifyEp, USBD_EP_TYPE_INTR, LOBYTE(kNotifyBytes), HIBYTE(kNotifyBytes), 16,

        9, USB_DESC_TYPE_INTERFACE, kCdcDataInterface, 0, 2, 0x0A, 0x00, 0x00, 0,
        7, USB_DESC_TYPE_ENDPOINT, kCdcOutEp, USBD_EP_TYPE_BULK, LOBYTE(kPacketBytes), HIBYTE(kPacketBytes), 0,
        7, USB_DESC_TYPE_ENDPOINT, kCdcInEp, USBD_EP_TYPE_BULK, LOBYTE(kPacketBytes), HIBYTE(kPacketBytes), 0,

        // Drive: SCSI transparent command set over bulk only transport
        9, USB_DESC_TYPE_INTERFACE, kMscInterface, 0, 2, 0x08, 0x06, 0x50, 0,
        7, USB_DESC_TYPE_ENDPOINT, kMscInEp, USBD_EP_TYPE_BULK, LOBYTE(kPacketBytes), HIBYTE(kPacketBytes), 0,
        7, USB_DESC_TYPE_ENDPOINT, kMscOutEp, USBD_EP_TYPE_BULK, LOBYTE(kPacketBytes), HIBYTE(kPacketBytes), 0,
    };

    static_assert(sizeof(g_config_desc) == kConfigBytes, "Configuration length is out of step with its contents");

    // US English
    alignas(4) uint8_t g_language_desc[] = {4, USB_DESC_TYPE_STRING, 0x09, 0x04};

    alignas(4) uint8_t g_string_desc[64];

    bool g_attached = false;
    usb::Volume* g_volume = nullptr;
    bool g_ejected = false;
    bool g_changed = false;

    volatile bool g_configured = false;
    volatile bool g_dtr = false;

    uint8_t g_tx_ring[kTxBytes];
    volatile uint32_t g_tx_head = 0;
    volatile uint32_t g_tx_tail = 0;
    volatile uint32_t g_tx_length = 0;
    volatile bool g_tx_busy = false;
    volatile bool g_tx_zlp = false;

    alignas(4) uint8_t g_rx_packet[kPacketBytes];
    uint8_t g_rx_ring[kRxBytes];
    volatile uint32_t g_rx_head = 0;
    volatile uint32_t g_rx_tail = 0;
    volatile bool g_rx_paused = false;

    // Stored only for the host to read back. The port has no baud rate. 115200 8N1 until the host sets one
    alignas(4) uint8_t g_line_coding[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};

    alignas(4) uint8_t g_ep0_buffer[USB_MAX_EP0_SIZE];
    uint8_t g_ep0_request = kNoRequest;
    uint16_t g_ep0_length = 0;

    alignas(4) uint8_t g_zero[2] = {0, 0};

    // One logical unit
    alignas(4) uint8_t g_max_lun = 0;

    volatile Bot g_bot = Bot::kIdle;
    volatile uint32_t g_generation = 0;
    volatile uint32_t g_cbw_length = 0;
    volatile uint32_t g_received = 0;
    // Armed for a CBW, but sized for a whole packet since the HAL copies out whatever arrives
    alignas(4) uint8_t g_cbw[kPacketBytes];
    alignas(4) uint8_t g_csw[kCswBytes];
    alignas(4) uint8_t g_buffer[kBufferBytes];
    Command g_command{};
    Sense g_sense = kNoSense;

    // HAL endpoint calls read-modify-write registers the interrupt also writes, so main loop calls into them run with it masked. Never nest one
    class Masked {
    public:
        Masked() {
            NVIC_DisableIRQ(OTG_FS_IRQn);
        }

        ~Masked() {
            NVIC_EnableIRQ(OTG_FS_IRQn);
        }
    };

    uint32_t smaller(uint32_t a, uint32_t b) {
        return (a < b) ? a : b;
    }

    uint32_t readLe32(const uint8_t* p) {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }

    void writeLe32(uint8_t* p, uint32_t value) {
        p[0] = (uint8_t)value;
        p[1] = (uint8_t)(value >> 8);
        p[2] = (uint8_t)(value >> 16);
        p[3] = (uint8_t)(value >> 24);
    }

    uint32_t readBe32(const uint8_t* p) {
        return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
    }

    uint16_t readBe16(const uint8_t* p) {
        return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    }

    void writeBe32(uint8_t* p, uint32_t value) {
        p[0] = (uint8_t)(value >> 24);
        p[1] = (uint8_t)(value >> 16);
        p[2] = (uint8_t)(value >> 8);
        p[3] = (uint8_t)value;
    }

    uint8_t* stringDescriptor(const char* text, uint16_t* length) {
        USBD_GetString(reinterpret_cast<uint8_t*>(const_cast<char*>(text)), g_string_desc, length);
        return g_string_desc;
    }

    uint8_t* deviceDescriptor(USBD_SpeedTypeDef, uint16_t* length) {
        *length = sizeof(g_device_desc);
        return g_device_desc;
    }

    uint8_t* languageDescriptor(USBD_SpeedTypeDef, uint16_t* length) {
        *length = sizeof(g_language_desc);
        return g_language_desc;
    }

    uint8_t* manufacturerDescriptor(USBD_SpeedTypeDef, uint16_t* length) {
        return stringDescriptor(kManufacturer, length);
    }

    uint8_t* productDescriptor(USBD_SpeedTypeDef, uint16_t* length) {
        return stringDescriptor(kProduct, length);
    }

    // The 96 bit unique ID in hex
    uint8_t* serialDescriptor(USBD_SpeedTypeDef, uint16_t* length) {
        constexpr char kHex[] = "0123456789ABCDEF";
        const uint32_t* uid = reinterpret_cast<const uint32_t*>(UID_BASE);

        char text[25];
        for (uint32_t word = 0; word < 3; word++) {
            for (uint32_t nibble = 0; nibble < 8; nibble++) {
                text[word * 8 + nibble] = kHex[(uid[word] >> (28 - nibble * 4)) & 0x0FU];
            }
        }
        text[24] = '\0';

        return stringDescriptor(text, length);
    }

    uint8_t* configDescriptor(uint16_t* length) {
        *length = sizeof(g_config_desc);
        return g_config_desc;
    }

    // Placed behind one another in FIFO RAM, so they have to be set in order
    void resizeFifos() {
        PCD_HandleTypeDef* pcd = static_cast<PCD_HandleTypeDef*>(hUsbDeviceFS.pData);

        HAL_PCDEx_SetRxFiFo(pcd, kRxFifoWords);
        for (uint8_t i = 0; i < kTxFifoCount; i++) {
            HAL_PCDEx_SetTxFiFo(pcd, i, kTxFifoWords[i]);
        }
    }

    USBD_EndpointTypeDef& endpoint(USBD_HandleTypeDef* pdev, uint8_t ep) {
        return ((ep & 0x80U) != 0) ? pdev->ep_in[ep & 0x0FU] : pdev->ep_out[ep & 0x0FU];
    }

    void openEp(USBD_HandleTypeDef* pdev, uint8_t ep, uint8_t type, uint16_t bytes) {
        USBD_LL_OpenEP(pdev, ep, type, bytes);
        endpoint(pdev, ep).is_used = 1U;
        endpoint(pdev, ep).maxpacket = bytes;
    }

    void closeEp(USBD_HandleTypeDef* pdev, uint8_t ep) {
        USBD_LL_CloseEP(pdev, ep);
        endpoint(pdev, ep).is_used = 0U;
    }

    uint8_t refuse(USBD_HandleTypeDef* pdev, USBD_SetupReqTypedef* req) {
        USBD_CtlError(pdev, req);
        return USBD_FAIL;
    }

    // Everything from here to the class table runs in the interrupt, or from the main loop while it is masked

    void kickTx() {
        if (g_tx_busy || !g_configured) {
            return;
        }

        const uint32_t tail = g_tx_tail;
        const uint32_t queued = g_tx_head - tail;
        if (queued == 0 && !g_tx_zlp) {
            return;
        }

        const uint32_t offset = tail & (kTxBytes - 1);
        g_tx_length = smaller(queued, kTxBytes - offset);
        g_tx_zlp = false;
        g_tx_busy = true;
        USBD_LL_Transmit(&hUsbDeviceFS, kCdcInEp, &g_tx_ring[offset], g_tx_length);
    }

    void cdcSent() {
        g_tx_tail += g_tx_length;

        // A transfer that ends on a full packet is only complete to the host once a short one follows
        g_tx_zlp = g_tx_length != 0 && (g_tx_length % kPacketBytes) == 0;

        g_tx_busy = false;
        kickTx();
    }

    // Left unarmed without room for a whole packet, which NAKs the host until read() makes some
    void resumeRx() {
        if (!g_configured) {
            return;
        }

        if (kRxBytes - (g_rx_head - g_rx_tail) < kPacketBytes) {
            g_rx_paused = true;
            return;
        }

        g_rx_paused = false;
        USBD_LL_PrepareReceive(&hUsbDeviceFS, kCdcOutEp, g_rx_packet, kPacketBytes);
    }

    void cdcReceived() {
        const uint32_t count = USBD_LL_GetRxDataSize(&hUsbDeviceFS, kCdcOutEp);
        const uint32_t head = g_rx_head;

        for (uint32_t i = 0; i < count; i++) {
            g_rx_ring[(head + i) & (kRxBytes - 1)] = g_rx_packet[i];
        }

        g_rx_head = head + count;
        resumeRx();
    }

    uint8_t cdcRequest(USBD_HandleTypeDef* pdev, USBD_SetupReqTypedef* req) {
        switch (req->bRequest) {
            case kSetLineCoding:
                if (req->wLength == 0 || req->wLength > sizeof(g_ep0_buffer)) {
                    return refuse(pdev, req);
                }

                g_ep0_request = kSetLineCoding;
                g_ep0_length = req->wLength;
                USBD_CtlPrepareRx(pdev, g_ep0_buffer, req->wLength);
                return USBD_OK;

            case kGetLineCoding:
                USBD_CtlSendData(pdev, g_line_coding, smaller(req->wLength, sizeof(g_line_coding)));
                return USBD_OK;

            case kSetControlLineState:
                g_dtr = (req->wValue & kLineStateDtr) != 0;
                return USBD_OK;

            case kSendBreak:
                return USBD_OK;

            default:
                return refuse(pdev, req);
        }
    }

    void armCbw() {
        g_bot = Bot::kIdle;
        USBD_LL_PrepareReceive(&hUsbDeviceFS, kMscOutEp, g_cbw, kCbwBytes);
    }

    void sendCsw() {
        g_bot = Bot::kStatus;
        USBD_LL_Transmit(&hUsbDeviceFS, kMscInEp, g_csw, kCswBytes);
    }

    // Stalls are left for the host to clear, which it does as part of reset recovery
    void mscReset() {
        g_generation++;
        armCbw();
    }

    void mscSent() {
        if (g_bot == Bot::kDataIn) {
            g_bot = Bot::kSendPending;
        } else if (g_bot == Bot::kStatus) {
            armCbw();
        }
    }

    void mscReceived() {
        const uint32_t count = USBD_LL_GetRxDataSize(&hUsbDeviceFS, kMscOutEp);

        if (g_bot == Bot::kIdle) {
            g_cbw_length = count;
            g_bot = Bot::kCommand;
        } else if (g_bot == Bot::kDataOut) {
            g_received = count;
            g_bot = Bot::kWritePending;
        }
    }

    void mscHaltCleared(uint8_t ep) {
        if (ep != kMscInEp && ep != kMscOutEp) {
            return;
        }

        // An invalid CBW holds both endpoints stalled until a BOT reset
        if (g_bot == Bot::kError) {
            USBD_LL_StallEP(&hUsbDeviceFS, ep);
            return;
        }

        if (ep == kMscInEp && g_bot == Bot::kHalted) {
            sendCsw();
        }
    }

    uint8_t mscRequest(USBD_HandleTypeDef* pdev, USBD_SetupReqTypedef* req) {
        switch (req->bRequest) {
            case kGetMaxLun:
                if (req->wValue != 0 || req->wLength != 1 || (req->bmRequest & 0x80U) == 0) {
                    return refuse(pdev, req);
                }

                USBD_CtlSendData(pdev, &g_max_lun, 1);
                return USBD_OK;

            case kBotReset:
                if (req->wValue != 0 || req->wLength != 0) {
                    return refuse(pdev, req);
                }

                mscReset();
                return USBD_OK;

            default:
                return refuse(pdev, req);
        }
    }

    uint8_t standardRequest(USBD_HandleTypeDef* pdev, USBD_SetupReqTypedef* req) {
        switch (req->bRequest) {
            case USB_REQ_GET_STATUS:
                USBD_CtlSendData(pdev, g_zero, smaller(req->wLength, sizeof(g_zero)));
                return USBD_OK;

            case USB_REQ_GET_INTERFACE:
                USBD_CtlSendData(pdev, g_zero, 1);
                return USBD_OK;

            // Every interface has the one alternate setting
            case USB_REQ_SET_INTERFACE:
                if (req->wValue != 0) {
                    return refuse(pdev, req);
                }

                return USBD_OK;

            case USB_REQ_CLEAR_FEATURE:
                return USBD_OK;

            default:
                return refuse(pdev, req);
        }
    }

    uint8_t classInit(USBD_HandleTypeDef* pdev, uint8_t) {
        openEp(pdev, kCdcNotifyEp, USBD_EP_TYPE_INTR, kNotifyBytes);
        openEp(pdev, kCdcInEp, USBD_EP_TYPE_BULK, kPacketBytes);
        openEp(pdev, kCdcOutEp, USBD_EP_TYPE_BULK, kPacketBytes);
        openEp(pdev, kMscInEp, USBD_EP_TYPE_BULK, kPacketBytes);
        openEp(pdev, kMscOutEp, USBD_EP_TYPE_BULK, kPacketBytes);

        g_configured = true;

        // A transfer cut off by the reset is sent again from the start, since the tail only moves on completion
        g_tx_busy = false;
        g_tx_zlp = false;

        resumeRx();
        mscReset();
        kickTx();

        return USBD_OK;
    }

    uint8_t classDeinit(USBD_HandleTypeDef* pdev, uint8_t) {
        g_configured = false;
        g_dtr = false;

        closeEp(pdev, kCdcNotifyEp);
        closeEp(pdev, kCdcInEp);
        closeEp(pdev, kCdcOutEp);
        closeEp(pdev, kMscInEp);
        closeEp(pdev, kMscOutEp);

        // The next configuration arms the transport again
        g_generation++;
        g_bot = Bot::kIdle;

        return USBD_OK;
    }

    uint8_t classSetup(USBD_HandleTypeDef* pdev, USBD_SetupReqTypedef* req) {
        const uint8_t type = req->bmRequest & USB_REQ_TYPE_MASK;

        if ((req->bmRequest & USB_REQ_RECIPIENT_MASK) == USB_REQ_RECIPIENT_ENDPOINT) {
            if (type != USB_REQ_TYPE_STANDARD) {
                return refuse(pdev, req);
            }

            // Only a clear feature reaches here, after the core has cleared the halt and answered the host
            if (req->bRequest == USB_REQ_CLEAR_FEATURE && req->wValue == USB_FEATURE_EP_HALT) {
                mscHaltCleared(LOBYTE(req->wIndex));
            }

            return USBD_OK;
        }

        if (type == USB_REQ_TYPE_STANDARD) {
            return standardRequest(pdev, req);
        }

        if (type == USB_REQ_TYPE_CLASS) {
            const uint8_t interface = LOBYTE(req->wIndex);

            if (interface == kCdcControlInterface) {
                return cdcRequest(pdev, req);
            }

            if (interface == kMscInterface) {
                return mscRequest(pdev, req);
            }
        }

        return refuse(pdev, req);
    }

    uint8_t classEp0RxReady(USBD_HandleTypeDef*) {
        if (g_ep0_request == kSetLineCoding) {
            memcpy(g_line_coding, g_ep0_buffer, smaller(g_ep0_length, sizeof(g_line_coding)));
        }

        g_ep0_request = kNoRequest;

        return USBD_OK;
    }

    uint8_t classDataIn(USBD_HandleTypeDef*, uint8_t epnum) {
        if (epnum == (kCdcInEp & 0x7FU)) {
            cdcSent();
        } else if (epnum == (kMscInEp & 0x7FU)) {
            mscSent();
        }

        return USBD_OK;
    }

    uint8_t classDataOut(USBD_HandleTypeDef*, uint8_t epnum) {
        if (epnum == kCdcOutEp) {
            cdcReceived();
        } else if (epnum == kMscOutEp) {
            mscReceived();
        }

        return USBD_OK;
    }

    USBD_DescriptorsTypeDef g_descriptors = {
        deviceDescriptor,
        languageDescriptor,
        manufacturerDescriptor,
        productDescriptor,
        serialDescriptor,
        nullptr,
        nullptr,
    };

    USBD_ClassTypeDef g_class = {
        classInit,
        classDeinit,
        classSetup,
        nullptr,
        classEp0RxReady,
        classDataIn,
        classDataOut,
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        configDescriptor,
        nullptr,
        nullptr,
    };

    // Everything below runs from update()

    bool present() {
        return g_command.volume != nullptr && g_command.volume->blockCount() != 0;
    }

    bool writable() {
        return present() && g_command.volume->writable();
    }

    // Call masked. False once a reset or a reconfiguration has moved the transport on
    bool current(uint32_t generation) {
        return g_generation == generation;
    }

    void enter(uint32_t generation, Bot next) {
        Masked masked;
        if (current(generation)) {
            g_bot = next;
        }
    }

    void finish(uint32_t generation, uint8_t status) {
        const uint32_t residue = g_command.host_bytes - g_command.moved_bytes;

        Masked masked;
        if (!current(generation)) {
            return;
        }

        writeLe32(&g_csw[0], kCswSignature);
        writeLe32(&g_csw[4], g_command.tag);
        writeLe32(&g_csw[8], residue);
        g_csw[12] = status;

        // The host is still waiting on data, and a stall is what ends that phase for it
        if (residue != 0 && g_command.to_host) {
            USBD_LL_StallEP(&hUsbDeviceFS, kMscInEp);
            g_bot = Bot::kHalted;
            return;
        }

        if (residue != 0) {
            USBD_LL_StallEP(&hUsbDeviceFS, kMscOutEp);
        }

        sendCsw();
    }

    void fail(uint32_t generation, const Sense& sense) {
        g_sense = sense;
        finish(generation, kCswFailed);
    }

    void sendData(uint32_t generation, uint32_t length) {
        Masked masked;
        if (!current(generation)) {
            return;
        }

        g_command.moved_bytes += length;
        g_bot = Bot::kDataIn;
        USBD_LL_Transmit(&hUsbDeviceFS, kMscInEp, g_buffer, length);
    }

    void receiveData(uint32_t generation, uint32_t length) {
        Masked masked;
        if (!current(generation)) {
            return;
        }

        g_bot = Bot::kDataOut;
        USBD_LL_PrepareReceive(&hUsbDeviceFS, kMscOutEp, g_buffer, length);
    }

    // Sends a response built in g_buffer, cut to what the host asked for
    void respond(uint32_t generation, uint32_t length) {
        if (g_command.host_bytes != 0 && !g_command.to_host) {
            finish(generation, kCswPhaseError);
            return;
        }

        const uint32_t count = smaller(length, g_command.host_bytes);
        if (count == 0) {
            finish(generation, kCswPassed);
            return;
        }

        sendData(generation, count);
    }

    void readBlocks(uint32_t generation) {
        const uint32_t blocks = smaller(g_command.blocks_left, usb::kMaxTransferBlocks);
        const usb::Access access = g_command.volume->read(g_command.block, g_buffer, static_cast<uint16_t>(blocks));

        // Leaves the transport where it is, so the next update() asks again
        if (access == usb::Access::kPending) {
            return;
        }

        if (access != usb::Access::kDone) {
            fail(generation, kReadFault);
            return;
        }

        g_command.block += blocks;
        g_command.blocks_left -= blocks;
        sendData(generation, blocks * usb::kBlockBytes);
    }

    void receiveBlocks(uint32_t generation) {
        g_command.chunk_blocks = smaller(g_command.blocks_left, usb::kMaxTransferBlocks);
        receiveData(generation, g_command.chunk_blocks * usb::kBlockBytes);
    }

    void writeBlocks(uint32_t generation) {
        const uint32_t blocks = g_command.chunk_blocks;
        const uint32_t bytes = blocks * usb::kBlockBytes;

        if (g_received != bytes) {
            finish(generation, kCswPhaseError);
            return;
        }

        const usb::Access access = g_command.volume->write(g_command.block, g_buffer, static_cast<uint16_t>(blocks));

        // Leaves the transport where it is, so the next update() asks again
        if (access == usb::Access::kPending) {
            return;
        }

        if (access != usb::Access::kDone) {
            fail(generation, kWriteFault);
            return;
        }

        g_command.moved_bytes += bytes;
        g_command.block += blocks;
        g_command.blocks_left -= blocks;

        if (g_command.blocks_left == 0) {
            finish(generation, kCswPassed);
            return;
        }

        receiveBlocks(generation);
    }

    void sendPending(uint32_t generation) {
        if (g_command.blocks_left == 0) {
            finish(generation, kCswPassed);
            return;
        }

        readBlocks(generation);
    }

    // Takes the block range of a READ(10) or WRITE(10). False once the command has been answered
    bool takeRange(uint32_t generation, bool to_host) {
        const uint32_t block = readBe32(&g_command.cdb[2]);
        const uint32_t count = readBe16(&g_command.cdb[7]);

        if (!present()) {
            fail(generation, kMediumAbsent);
            return false;
        }

        const uint32_t capacity = g_command.volume->blockCount();
        if (block >= capacity || count > capacity - block) {
            fail(generation, kBadAddress);
            return false;
        }

        if (g_command.host_bytes != count * usb::kBlockBytes || (count != 0 && g_command.to_host != to_host)) {
            finish(generation, kCswPhaseError);
            return false;
        }

        g_command.block = block;
        g_command.blocks_left = count;

        return true;
    }

    void startRead(uint32_t generation) {
        if (takeRange(generation, true)) {
            enter(generation, Bot::kSendPending);
        }
    }

    void startWrite(uint32_t generation) {
        if (!takeRange(generation, false)) {
            return;
        }

        if (!writable()) {
            fail(generation, kWriteProtected);
            return;
        }

        if (g_command.blocks_left == 0) {
            finish(generation, kCswPassed);
            return;
        }

        receiveBlocks(generation);
    }

    void requestSense(uint32_t generation) {
        memset(g_buffer, 0, kSenseBytes);
        g_buffer[0] = 0x70; // Current error, fixed format
        g_buffer[2] = g_sense.key;
        g_buffer[7] = kSenseBytes - 8; // Additional length
        g_buffer[12] = g_sense.asc;
        g_buffer[13] = g_sense.ascq;

        g_sense = kNoSense;
        respond(generation, smaller(g_command.cdb[4], kSenseBytes));
    }

    void inquiry(uint32_t generation) {
        const uint8_t* cdb = g_command.cdb;
        const uint32_t allocation = readBe16(&cdb[3]);

        // Vital product data. Only the list of supported pages is offered, which names itself alone
        if ((cdb[1] & 0x01U) != 0) {
            if (cdb[2] != 0x00) {
                fail(generation, kBadField);
                return;
            }

            memset(g_buffer, 0, 5);
            g_buffer[3] = 1;
            respond(generation, smaller(allocation, 5));
            return;
        }

        // Byte 0 left clear, a direct access block device
        memset(g_buffer, 0, kInquiryBytes);
        g_buffer[1] = 0x80; // Removable
        g_buffer[2] = 0x04; // SPC-2
        g_buffer[3] = 0x02; // Response data format
        g_buffer[4] = kInquiryBytes - 5; // Additional length
        memcpy(&g_buffer[8], kInquiryVendor, 8);
        memcpy(&g_buffer[16], kInquiryProduct, 16);
        memcpy(&g_buffer[32], kInquiryRevision, 4);

        respond(generation, smaller(allocation, kInquiryBytes));
    }

    void readFormatCapacities(uint32_t generation) {
        if (!present()) {
            fail(generation, kMediumAbsent);
            return;
        }

        memset(g_buffer, 0, 12);
        g_buffer[3] = 8; // Capacity list length
        writeBe32(&g_buffer[4], g_command.volume->blockCount());
        g_buffer[8] = 0x02; // Formatted media
        g_buffer[9] = (uint8_t)(usb::kBlockBytes >> 16);
        g_buffer[10] = (uint8_t)(usb::kBlockBytes >> 8);
        g_buffer[11] = (uint8_t)usb::kBlockBytes;

        respond(generation, smaller(readBe16(&g_command.cdb[7]), 12));
    }

    void readCapacity(uint32_t generation) {
        if (!present()) {
            fail(generation, kMediumAbsent);
            return;
        }

        writeBe32(&g_buffer[0], g_command.volume->blockCount() - 1); // Last block
        writeBe32(&g_buffer[4], usb::kBlockBytes);

        respond(generation, 8);
    }

    void execute(uint32_t generation) {
        const uint8_t* cdb = g_command.cdb;

        switch (cdb[0]) {
            case kTestUnitReady:
            case kVerify10:
                if (present()) {
                    finish(generation, kCswPassed);
                } else {
                    fail(generation, kMediumAbsent);
                }
                break;

            case kRequestSense:
                requestSense(generation);
                break;

            case kInquiry:
                inquiry(generation);
                break;

            // Header only, with no pages and no block descriptors
            case kModeSense6:
                memset(g_buffer, 0, 4);
                g_buffer[0] = 3; // Mode data length, not counting itself
                g_buffer[2] = writable() ? 0x00 : 0x80; // Write protect
                respond(generation, smaller(cdb[4], 4));
                break;

            case kModeSense10:
                memset(g_buffer, 0, 8);
                g_buffer[1] = 6; // Mode data length, not counting itself
                g_buffer[3] = writable() ? 0x00 : 0x80; // Write protect
                respond(generation, smaller(readBe16(&cdb[7]), 8));
                break;

            // Byte 4 carries load/eject in bit 1 and start in bit 0
            case kStartStopUnit:
                if ((cdb[4] & 0x02U) != 0) {
                    g_ejected = (cdb[4] & 0x01U) == 0;
                }
                finish(generation, kCswPassed);
                break;

            // The driver caches nothing. A volume that does finishes its own writes
            case kPreventAllowRemoval:
            case kSynchronizeCache10:
                finish(generation, kCswPassed);
                break;

            case kReadFormatCapacities:
                readFormatCapacities(generation);
                break;

            case kReadCapacity10:
                readCapacity(generation);
                break;

            case kRead10:
                startRead(generation);
                break;

            case kWrite10:
                startWrite(generation);
                break;

            default:
                fail(generation, kBadOpcode);
                break;
        }
    }

    void runCommand(uint32_t generation) {
        const uint8_t cdb_bytes = g_cbw[14];
        const bool valid = g_cbw_length == kCbwBytes && readLe32(&g_cbw[0]) == kCbwSignature && g_cbw[13] == 0 && cdb_bytes != 0 && cdb_bytes <= kMaxCdbBytes;

        if (!valid) {
            Masked masked;
            if (current(generation)) {
                USBD_LL_StallEP(&hUsbDeviceFS, kMscInEp);
                USBD_LL_StallEP(&hUsbDeviceFS, kMscOutEp);
                g_bot = Bot::kError;
            }
            return;
        }

        g_command = Command{};
        g_command.tag = readLe32(&g_cbw[4]);
        g_command.host_bytes = readLe32(&g_cbw[8]);
        g_command.to_host = (g_cbw[12] & kCbwToHost) != 0;
        memcpy(g_command.cdb, &g_cbw[15], kMaxCdbBytes);
        g_command.volume = g_ejected ? nullptr : g_volume;

        // Sense describes the last command, so only REQUEST SENSE gets to see the one before
        if (g_command.cdb[0] != kRequestSense) {
            g_sense = kNoSense;
        }

        // A changed volume is reported once, on the first command able to carry a unit attention
        if (g_changed && g_command.cdb[0] != kInquiry && g_command.cdb[0] != kRequestSense) {
            g_changed = false;
            fail(generation, kMediumChanged);
            return;
        }

        execute(generation);
    }

} // namespace

bool usb::attach(Volume* volume) {
    if (g_attached) {
        return false;
    }

    // MX_USB_DEVICE_Init() may already have the peripheral running as a plain CDC device
    if (hpcd_USB_OTG_FS.State != HAL_PCD_STATE_RESET) {
        USBD_DeInit(&hUsbDeviceFS);
    }

    g_volume = volume;
    g_ejected = false;
    g_changed = false;
    g_configured = false;
    g_dtr = false;
    g_tx_head = 0;
    g_tx_tail = 0;
    g_tx_busy = false;
    g_tx_zlp = false;
    g_rx_head = 0;
    g_rx_tail = 0;
    g_rx_paused = false;
    g_ep0_request = kNoRequest;
    g_bot = Bot::kIdle;
    g_sense = kNoSense;

    if (USBD_Init(&hUsbDeviceFS, &g_descriptors, DEVICE_FS) != USBD_OK) {
        return false;
    }

    resizeFifos();

    if (USBD_RegisterClass(&hUsbDeviceFS, &g_class) != USBD_OK) {
        USBD_DeInit(&hUsbDeviceFS);
        return false;
    }

    // HAL_PCD_MspInit() leaves the vector at priority 0
    HAL_NVIC_SetPriority(OTG_FS_IRQn, kIrqPriority, 0);

    g_attached = true;

    if (USBD_Start(&hUsbDeviceFS) != USBD_OK) {
        detach();
        return false;
    }

    return true;
}

void usb::detach() {
    if (!g_attached) {
        return;
    }

    // Disconnects, deconfigures the class, and gives back the pins, the clock and the vector
    USBD_DeInit(&hUsbDeviceFS);

    g_attached = false;
    g_volume = nullptr;
}

void usb::setVolume(Volume* volume) {
    g_volume = volume;
    g_ejected = false;
    g_changed = true;
}

void usb::update() {
    if (!g_attached || !g_configured) {
        return;
    }

    // Read before the state, so a reset between the two still shows as a changed generation
    const uint32_t generation = g_generation;

    switch (g_bot) {
        case Bot::kCommand:
            runCommand(generation);
            break;

        case Bot::kSendPending:
            sendPending(generation);
            break;

        case Bot::kWritePending:
            writeBlocks(generation);
            break;

        default:
            break;
    }
}

bool usb::configured() {
    return g_attached && g_configured;
}

bool usb::connected() {
    return g_attached && g_configured && g_dtr;
}

uint32_t usb::write(const uint8_t* data, uint32_t length) {
    if (!g_attached || data == nullptr) {
        return 0;
    }

    const uint32_t head = g_tx_head;
    const uint32_t count = smaller(length, kTxBytes - (head - g_tx_tail));

    for (uint32_t i = 0; i < count; i++) {
        g_tx_ring[(head + i) & (kTxBytes - 1)] = data[i];
    }

    // The bytes have to be in the ring before the index hands them to the interrupt
    __DMB();
    g_tx_head = head + count;

    Masked masked;
    kickTx();

    return count;
}

uint32_t usb::write(const char* text) {
    if (text == nullptr) {
        return 0;
    }

    return write(reinterpret_cast<const uint8_t*>(text), strlen(text));
}

uint32_t usb::txFree() {
    // The interrupt only moves the tail, so true capacity >= reported
    if (!g_attached) {
        return 0;
    }

    return kTxBytes - (g_tx_head - g_tx_tail);
}

uint32_t usb::available() {
    return g_rx_head - g_rx_tail;
}

uint32_t usb::read(uint8_t* data, uint32_t length) {
    if (!g_attached || data == nullptr) {
        return 0;
    }

    const uint32_t tail = g_rx_tail;
    const uint32_t count = smaller(length, g_rx_head - tail);

    for (uint32_t i = 0; i < count; i++) {
        data[i] = g_rx_ring[(tail + i) & (kRxBytes - 1)];
    }

    // The bytes have to be out of the ring before the index gives the space back
    __DMB();
    g_rx_tail = tail + count;

    Masked masked;
    if (g_rx_paused) {
        resumeRx();
    }

    return count;
}
