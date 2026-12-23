idf_component_register(SRCS "main.c" "settings.c" "net.c" "contact.c" "relay_task.c" "web.c" "rig_task.c" "cjtag_task.c"
                            "ows_fetch.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "../../web/index.html"  # the page shared with the ESP8266 build
                       EMBED_FILES "img/pads_contact_v1.jpg" "img/pads_leak_v2.jpg" "img/pads_climate_v2.jpg"
                                   "img/pads_motion_v1.jpg" "img/pads_motion_v2.jpg" "img/pads_contact_v2.jpg"
                                   "img/pads_keypad.jpg"
                       REQUIRES ows_core nvs_flash esp_wifi esp_netif esp_event esp_http_server esp_http_client
                                app_update esp_partition esp_driver_uart esp_driver_gpio esp_timer esp_adc mbedtls)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)  # as the rest of our C

# the OpenWyzeSense gateway image the relay carries for its contact (#76, gateway_image.py),
# embedded as _binary_gateway_contact_v1_app_bin_*; checked on every build
set(gw_bin "${CMAKE_BINARY_DIR}/gateway-contact-v1-app.bin")
add_custom_target(gateway_image
    COMMAND "${PYTHON}" "${CMAKE_CURRENT_LIST_DIR}/../../gateway_image.py" "${gw_bin}"
    BYPRODUCTS "${gw_bin}" VERBATIM)
target_add_binary_data(${COMPONENT_LIB} "${gw_bin}" BINARY DEPENDS gateway_image)

# the relay's version for its status page and for the web page to find in an image ("OWS-RELAY-VERSION:")
execute_process(COMMAND "${PYTHON}" "${CMAKE_CURRENT_LIST_DIR}/../../tools/version.py"
                WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/../.."
                OUTPUT_VARIABLE relay_version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(relay_version STREQUAL "")
    set(relay_version unknown)
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE OWS_RELAY_VERSION="${relay_version}")
if(DEFINED OWS_BOARD AND NOT "${OWS_BOARD}" STREQUAL "")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE OWS_BOARD="${OWS_BOARD}")
endif()
