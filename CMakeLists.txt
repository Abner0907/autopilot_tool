cmake_minimum_required(VERSION 3.16)
project(autopilot_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets Network SerialPort)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets Network SerialPort)

add_executable(Autopilot_Tools
    app/src/main.cpp
    app/src/mainwindow.cpp
    app/src/mainwindow.h
    app/src/connect_dialog.cpp
    app/src/connect_dialog.h
    app/src/status_panel.cpp
    app/src/status_panel.h
    app/src/param_panel.cpp
    app/src/param_panel.h
    app/src/motor_test_panel.cpp
    app/src/motor_test_panel.h
    app/src/attitude_indicator.cpp
    app/src/attitude_indicator.h
    app/src/status_text_panel.cpp
    app/src/status_text_panel.h
    app/src/console_panel.cpp
    app/src/console_panel.h
    app/src/mavlink_inspector.cpp
    app/src/mavlink_inspector.h
    app/src/plot_widget.cpp
    app/src/plot_widget.h
    app/src/inspector_window.cpp
    app/src/inspector_window.h
    app/src/param_metadata.cpp
    app/src/param_metadata.h
    app/src/parameter_viewer_window.cpp
    app/src/parameter_viewer_window.h
    app/src/log_download_window.cpp
    app/src/log_download_window.h
    app/src/ulog_parser.cpp
    app/src/ulog_parser.h
    app/src/ulog_viewer_window.cpp
    app/src/ulog_viewer_window.h
    app/src/firmware_board_info.cpp
    app/src/firmware_board_info.h
    app/src/firmware_image.cpp
    app/src/firmware_image.h
    app/src/firmware_bootloader.cpp
    app/src/firmware_bootloader.h
    app/src/firmware_upgrade_worker.cpp
    app/src/firmware_upgrade_worker.h
    app/src/firmware_upgrade_window.cpp
    app/src/firmware_upgrade_window.h
    app/src/mavftp_uploader.cpp
    app/src/mavftp_uploader.h
    app/src/esc_file_transfer_panel.cpp
    app/src/esc_file_transfer_panel.h
    app/src/mavlink_link.h
    app/src/serial_link.cpp
    app/src/serial_link.h
    app/src/udp_link.cpp
    app/src/udp_link.h
    app/src/mavlink_receiver.cpp
    app/src/mavlink_receiver.h
    resources/resources.qrc
)

if(WIN32)
    target_sources(Autopilot_Tools PRIVATE resources/win_icon.rc)
endif()

if(APPLE)
    # Without this, add_executable() produces a plain Unix binary on macOS,
    # not a .app bundle - macdeployqt (and codesigning/notarization, which
    # both operate on bundles) need MACOSX_BUNDLE to have anything to work on.
    set_target_properties(Autopilot_Tools PROPERTIES MACOSX_BUNDLE TRUE)
endif()

target_include_directories(Autopilot_Tools PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/mavlink
    ${CMAKE_SOURCE_DIR}/third_party/mavlink/common
    ${CMAKE_SOURCE_DIR}/app/src
)

target_compile_definitions(Autopilot_Tools PRIVATE MAVLINK_USE_MESSAGE_INFO)

target_link_libraries(Autopilot_Tools PRIVATE
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Network
    Qt${QT_VERSION_MAJOR}::SerialPort
)

install(TARGETS Autopilot_Tools DESTINATION bin)
