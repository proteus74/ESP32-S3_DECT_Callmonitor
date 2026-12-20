# dect_phy: DECT GFSK modem, packet finder, R-CRC and A-field helpers (plain C, also built on the PC: host/).
idf_component_register(SRCS "dect_mac.c" "dect_gfsk.c" "dect_rx.c" "dect_dlc.c" "dect_nwk.c" "dect_nwk_pt.c" "dect_auth.c"
                       INCLUDE_DIRS "include")
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffast-math)
# hot loops in IRAM on the ESP (no flash cache misses); plain functions on the PC
target_compile_definitions(${COMPONENT_LIB} PRIVATE "DECT_HOT=__attribute__((section(\".iram1.dect\")))")
