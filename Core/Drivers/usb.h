/**
 * @file usb.h
 * @brief USB serial console and mass storage on OTG FS
 */
#pragma once

#include <stdint.h>

/*
 * Enumerates as a composite device: a CDC ACM console and a removable drive.
 * The drive is a plain block device. Its blocks come from a Volume, which decides what they hold.
 * Main loop only.
 */

namespace usb {

    /// Drive block size
    inline constexpr uint32_t kBlockBytes = 512;

    /// Most blocks one Volume call is asked for
    inline constexpr uint16_t kMaxTransferBlocks = 4;

    /// Outcome of a Volume access
    enum class Access : uint8_t {
        kDone,
        kPending, ///< Not ready. Asked again with the same arguments on the next update()
        kFailed,
    };

    /// Backing for the drive. Called from update() only
    class Volume {
    public:
        /// Size in blocks. 0 shows as an empty drive
        virtual uint32_t blockCount() const = 0;

        /// Fill count blocks starting at block
        virtual Access read(uint32_t block, uint8_t* data, uint16_t count) = 0;

        /// False reports the drive write protected
        virtual bool writable() const {
            return false;
        }

        /// Store count blocks starting at block. Only called while writable()
        virtual Access write(uint32_t, const uint8_t*, uint16_t) {
            return Access::kFailed;
        }

    protected:
        ~Volume() = default;
    };

    /// Take OTG FS and connect. False if already attached. Null volume shows as an empty drive
    bool attach(Volume* volume);

    /// Disconnect from the host and release OTG FS
    void detach();

    /// Swap the drive's backing and tell the host its contents changed. Null shows as an empty drive
    void setVolume(Volume* volume);

    /// Run pending drive commands. At most one Volume call per update()
    void update();

    /// True once the host has configured the device
    bool configured();

    /// True while a terminal holds the console open
    bool connected();

    /// Queue console output. Returns bytes taken, short when the buffer is full
    uint32_t write(const uint8_t* data, uint32_t length);

    /// Queue a null terminated string. Returns bytes taken
    uint32_t write(const char* text);

    /// Free bytes in the console TX ring. For use in main loop only
    uint32_t txFree();

    /// Console bytes waiting
    uint32_t available();

    /// Take up to length console bytes. Returns bytes taken
    uint32_t read(uint8_t* data, uint32_t length);

} // namespace usb
