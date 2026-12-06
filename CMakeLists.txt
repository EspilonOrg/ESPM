# SPDX-License-Identifier: MIT
# ESPM - Espilon Syscall & Payload Manager
# Standalone ESP-IDF component.
#
# Usage as submodule in your project:
#   git submodule add https://github.com/EspilonOrg/ESPM.git components/espm

set(ESPM_SRCS
    "src/espm_loader.c"
    "src/espm_validate.c"
    "src/espm_verify.c"
    "src/espm_watchdog.c"
    "src/espm_syscall.c"
    "src/espm_registry.c"
    "src/espm_hw.c"
    "src/espm_syscall_defaults.c"
)

# Architecture-specific relocation engine
if(CONFIG_IDF_TARGET_ARCH_RISCV)
    list(APPEND ESPM_SRCS "src/espm_reloc_riscv.c")
else()
    list(APPEND ESPM_SRCS "src/espm_reloc_xtensa.c")
endif()

# Always compile panic handler (stub on RISC-V)
list(APPEND ESPM_SRCS "src/espm_panic.c")

# Optional: persistent module storage (NVS)
if(CONFIG_ESPM_PERSIST_ENABLE)
    list(APPEND ESPM_SRCS "src/espm_persist.c")
endif()

# Optional: SPIFFS cert store + offline buffer
if(CONFIG_ESPM_STORE_ENABLE)
    list(APPEND ESPM_SRCS "src/espm_store.c")
    list(APPEND ESPM_SRCS "src/espm_certs.c")
    list(APPEND ESPM_SRCS "src/espm_buffer.c")
endif()

# Core public requirements (always needed)
set(ESPM_REQUIRES
    heap
    esp_timer
    esp_system
    esp_hw_support
    efuse
    esp_rom
    freertos
    log
    mbedtls
    driver
    lwip
    esp_netif
    esp_wifi
)

# Xtensa-specific: exception handler API
if(NOT CONFIG_IDF_TARGET_ARCH_RISCV)
    list(APPEND ESPM_REQUIRES xtensa)
endif()

# nvs_flash always required: espm_syscall.c uses nvs.h for per-module NVS storage
list(APPEND ESPM_REQUIRES nvs_flash)

# SPIFFS only when store is enabled
if(CONFIG_ESPM_STORE_ENABLE)
    list(APPEND ESPM_REQUIRES spiffs)
endif()

# bt is a private dependency: nimble headers only used in espm_syscall.c
set(ESPM_PRIV_REQUIRES esp_adc esp_driver_rmt esp_driver_ledc esp_driver_pcnt esp_driver_dac)
if(CONFIG_BT_NIMBLE_ENABLED)
    list(APPEND ESPM_PRIV_REQUIRES bt)
endif()

idf_component_register(
    SRCS ${ESPM_SRCS}
    INCLUDE_DIRS "include"
    REQUIRES ${ESPM_REQUIRES}
    PRIV_REQUIRES ${ESPM_PRIV_REQUIRES}
)

if(CONFIG_BT_NIMBLE_ENABLED)
    idf_build_get_property(idf_path IDF_PATH)
    set(_nb "${idf_path}/components/bt/host/nimble")
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${_nb}/nimble/porting/nimble/include"
        "${_nb}/nimble/porting/npl/freertos/include"
        "${_nb}/nimble/nimble/include"
        "${_nb}/nimble/nimble/host/include"
        "${_nb}/nimble/nimble/transport/include"
        "${_nb}/port/include"
        "${_nb}/esp-hci/include"
    )
    if(NOT CONFIG_IDF_TARGET_ESP32)
        foreach(_ble_sym IN ITEMS
            ble_gattc_read ble_gattc_write ble_gattc_disc_all_svcs ble_gattc_disc_all_chrs
            ble_gap_connect ble_gap_terminate ble_hs_id_set_rnd ble_hs_mbuf_from_flat
            os_mbuf_free_chain os_mbuf_copydata nimble_port_init nimble_port_run
            nimble_port_stop nimble_port_deinit nimble_port_freertos_init
            nimble_port_freertos_deinit esp_nimble_hci_init esp_nimble_hci_deinit)
            idf_build_set_property(LINK_OPTIONS "-u${_ble_sym}" APPEND)
        endforeach()
    endif()
    if(CONFIG_IDF_TARGET_ESP32S3 OR CONFIG_IDF_TARGET_ESP32S2)
        idf_component_get_property(_bt_lib bt COMPONENT_LIB)
        target_link_libraries(${COMPONENT_LIB} PRIVATE ${_bt_lib})
    endif()
endif()
