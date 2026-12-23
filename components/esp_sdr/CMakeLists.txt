# esp_sdr: the S3 radio driver (a port of ESPARGOS esp-sdr).
idf_component_register(SRCS "src/esp_sdr.c" "src/esp_sdr_rx.c" "src/esp_sdr_rx_span.c" "src/esp_sdr_tx.c" "src/esp_sdr_probe.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src" "../../third_party/esp-sdr"
                       REQUIRES sdr_os
                       PRIV_REQUIRES esp_phy esp_hw_support esp_timer heap soc)

# Keep the static image below the dump banks (as upstream esp-sdr's sram_guard.ld).
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/radio_guard.ld")
# Lab only: lets the estimator run the tone generator (esp_sdr_probe_corr).
if(SDR_PROBE_LAB)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SDR_PROBE_LAB=1)
endif()
