#include "app.hpp"
#include "platform.hpp"

#include "log.h"

#ifdef MODULE_BOOT_GUARD
#include "boot_guard.h"
#endif
#ifdef MODULE_RIOTBOOT_SLOT
#include "riotboot/slot.h"
#endif

int main(void)
{
#ifdef MODULE_BOOT_GUARD
    /* Account this boot and arm the watchdog before any lengthy init, so a
     * firmware that hangs during init is caught and eventually rolled back. */
    boot_guard_init();
#endif

    LOG_INFO("FW version: %s\n", MCU_FIRMWARE_BUILD_VERSION_STRING);
    LOG_INFO("Robot ID: %d\n", ROBOT_ID);
#ifdef MODULE_RIOTBOOT_SLOT
    int slot = riotboot_slot_current();
    if (slot >= 0) {
        LOG_INFO("Running slot: %d (version %lu)\n", slot,
                 (unsigned long)riotboot_slot_get_hdr(slot)->version);
    }
    else {
        LOG_INFO("Running slot: none (flashed without riotboot)\n");
    }
#endif
#ifdef ROBOT_HAS_OTOS
    LOG_INFO("Localization: otos\n");
#else
    LOG_INFO("Localization: encoder\n");
#endif

    pf_init();
    app_init();

    pf_init_tasks();

    return 0;
}
