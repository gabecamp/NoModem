set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# main.c is the example; at its end the lab's USB console (SIM upload by scripts/load_sim.py, `version`): a product
# loads its SIM with lte_netif_set_sim from its own storage and needs neither it nor sdr_os.
idf_component_register(SRCS "main.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES lte_netif esp_netif esp_event lwip sdr_os esp_timer ui_lcd)

# The build stamp `version` prints (apps/build_stamp.cmake): <build dir>/build_stamp/build_stamp.h.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(main.c PROPERTIES COMPILE_OPTIONS "-include;${stamp_h}"
                                              OBJECT_DEPENDS ${stamp_h})
