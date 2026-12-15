target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    motor.c
    OLED.c
    encoder.c
    BlueSerial.c
    key.c
    tracking.c
    PID.c
    app_state.c
    control.c
    display.c
    bt_cmd.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)