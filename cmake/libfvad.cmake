add_subdirectory(
    ${CMAKE_CURRENT_SOURCE_DIR}/../external/libfvad
    ${CMAKE_CURRENT_BINARY_DIR}/libfvad
    EXCLUDE_FROM_ALL
)

target_link_libraries(fvad PRIVATE zephyr_interface)

set_target_properties(fvad PROPERTIES
    POSITION_INDEPENDENT_CODE OFF
)

add_dependencies(fvad zephyr_generated_headers)

target_link_libraries(app PRIVATE fvad)