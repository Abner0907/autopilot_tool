cmake_minimum_required(VERSION 3.16)
# VERSION is not cosmetic: it populates PROJECT_VERSION, which fills
# CFBundleVersion/CFBundleShortVersionString in the macOS bundle's
# Info.plist. Leaving it unset makes those empty strings, which macOS
# treats as a malformed bundle.
project(autopilot_tools VERSION 1.0.0 LANGUAGES CXX)

# Must be set before the first target is defined to take effect. Also
# becomes LSMinimumSystemVersion in the bundle's Info.plist. 11.0 is the
# floor for Apple Silicon.
if(APPLE AND NOT CMAKE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum macOS version" FORCE)
endif()

# The version shown in the window title. Resolved from the git tag so a
# tagged build identifies itself without anyone editing a version string by
# hand. CI passes -DAUTOPILOT_TOOLS_VERSION explicitly (a tag push there is
# the authoritative version); locally we fall back to `git describe`, and to
# PROJECT_VERSION when there is no tag or no git at all (e.g. a source
# tarball).
if(NOT AUTOPILOT_TOOLS_VERSION)
    find_package(Git QUIET)
    if(GIT_FOUND)
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" describe --tags --always
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            OUTPUT_VARIABLE AUTOPILOT_TOOLS_VERSION
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
    endif()
endif()
if(NOT AUTOPILOT_TOOLS_VERSION)
    set(AUTOPILOT_TOOLS_VERSION "v${PROJECT_VERSION}")
endif()
message(STATUS "Autopilot Tools version: ${AUTOPILOT_TOOLS_VERSION}")

# Handed to the code as a generated header rather than a -D definition: a
# quoted string in target_compile_definitions() has to survive the
# generator's escaping, and the Visual Studio generator mangles it (the
# Windows builds showed "v1" instead of the full tag). See version.h.in.
set(AUTOPILOT_TOOLS_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/app/src/autopilot_tools_version.h.in"
    "${AUTOPILOT_TOOLS_GENERATED_DIR}/autopilot_tools_version.h"
    @ONLY
)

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

set(AUTOPILOT_TOOLS_SOURCES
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
    app/src/plot_render.h
    app/src/inspector_window.cpp
    app/src/inspector_window.h
    app/src/param_metadata.cpp
    app/src/param_metadata.h
    app/src/parameter_viewer_window.cpp
    app/src/parameter_viewer_window.h
    app/src/parameter_edit_dialog.cpp
    app/src/parameter_edit_dialog.h
    app/src/log_download_window.cpp
    app/src/log_download_window.h
    app/src/log_source.h
    app/src/ulog_parser.cpp
    app/src/ulog_parser.h
    app/src/dataflash_parser.cpp
    app/src/dataflash_parser.h
    app/src/ulog_viewer_window.cpp
    app/src/ulog_viewer_window.h
    app/src/ulog_curve_data.h
    app/src/ulog_curve_lod.cpp
    app/src/ulog_plot_widget.cpp
    app/src/ulog_plot_widget.h
    app/src/ulog_plot_grid.cpp
    app/src/ulog_plot_grid.h
    app/src/ulog_transform.cpp
    app/src/ulog_transform.h
    app/src/ulog_transform_spec.h
    app/src/ulog_plot_tabs.cpp
    app/src/ulog_plot_tabs.h
    app/src/ulog_map_widget.cpp
    app/src/ulog_map_widget.h
    app/src/ulog_plot3d_widget.cpp
    app/src/ulog_plot3d_widget.h
    app/src/ulog_replay_track.cpp
    app/src/ulog_replay_track.h
    app/src/ulog_replay_overlays.cpp
    app/src/ulog_replay_overlays.h
    app/src/ulog_replay_panel.cpp
    app/src/ulog_replay_panel.h
    app/src/flight_modes.cpp
    app/src/flight_modes.h
    app/src/log_analysis.cpp
    app/src/log_analysis.h
    app/src/log_analyzers.cpp
    app/src/log_analyzers.h
    app/src/log_report.cpp
    app/src/pdf_outline.cpp
    app/src/log_report.h
    app/src/log_report_charts.cpp
    app/src/log_report_charts.h
    app/src/docx_writer.cpp
    app/src/docx_writer.h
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
    app/src/screen_scaling.cpp
    app/src/screen_scaling.h
    app/src/msvc_stdext_compat.h
    app/src/autopilot_tools_version.h.in
    app/src/mavftp_uploader.cpp
    app/src/mavftp_uploader.h
    app/src/esc_file_transfer_panel.cpp
    app/src/esc_file_transfer_panel.h
    app/src/advanced_window.cpp
    app/src/advanced_window.h
    app/src/mavlink_link.h
    app/src/serial_link.cpp
    app/src/serial_link.h
    app/src/udp_link.cpp
    app/src/udp_link.h
    app/src/tcp_link.cpp
    app/src/tcp_link.h
    app/src/tlog_parser.cpp
    app/src/tlog_parser.h
    app/src/mavlink_fields.h
    app/src/mavlink_receiver.cpp
    app/src/mavlink_receiver.h
    resources/resources.qrc
)

# qt_add_executable() creates the Android module library and deployment
# metadata needed to produce an APK. Qt 5 does not provide that helper, so
# retain add_executable() for the existing Qt 5 desktop builds.
if(QT_VERSION_MAJOR GREATER_EQUAL 6)
    qt_add_executable(Autopilot_Tools ${AUTOPILOT_TOOLS_SOURCES})
else()
    add_executable(Autopilot_Tools ${AUTOPILOT_TOOLS_SOURCES})
endif()

if(ANDROID)
    # These properties are supported by Qt 6.6 and are consumed by
    # androiddeployqt when it produces the APK.
    set_target_properties(Autopilot_Tools PROPERTIES
        QT_ANDROID_VERSION_CODE 1
        QT_ANDROID_VERSION_NAME "${PROJECT_VERSION}"
    )
endif()

if(WIN32)
    target_sources(Autopilot_Tools PRIVATE resources/win_icon.rc)

    # Without this the linker builds a /SUBSYSTEM:CONSOLE binary, so double
    # clicking the .exe pops up a console window behind the GUI. WIN32_EXECUTABLE
    # switches it to /SUBSYSTEM:WINDOWS; Qt's CMake config notices the property
    # and links qtmain/Qt::EntryPoint, which supplies the WinMain that then calls
    # our main(). Qt 6's qt_add_executable() already defaults this to TRUE - it is
    # the Qt 5 add_executable() path that needs it, and setting it for both keeps
    # the two builds identical.
    set_target_properties(Autopilot_Tools PROPERTIES WIN32_EXECUTABLE TRUE)
endif()

if(APPLE)
    # The .icns is generated from resources/icon_codev.png at configure time
    # (see below) and must be listed as a source with MACOSX_PACKAGE_LOCATION
    # so CMake copies it into Contents/Resources/ inside the bundle.
    set(MACOSX_ICON_NAME "Autopilot_Tools.icns")
    set(MACOSX_ICON_PATH "${CMAKE_CURRENT_BINARY_DIR}/${MACOSX_ICON_NAME}")

    # sips/iconutil ship with macOS, so this needs no extra dependency.
    # An .iconset directory with the conventional size/scale filenames is
    # what iconutil consumes.
    set(ICONSET_DIR "${CMAKE_CURRENT_BINARY_DIR}/Autopilot_Tools.iconset")
    file(MAKE_DIRECTORY "${ICONSET_DIR}")
    add_custom_command(
        OUTPUT "${MACOSX_ICON_PATH}"
        COMMAND sips -z 16 16   "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_16x16.png"
        COMMAND sips -z 32 32   "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_16x16@2x.png"
        COMMAND sips -z 32 32   "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_32x32.png"
        COMMAND sips -z 64 64   "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_32x32@2x.png"
        COMMAND sips -z 128 128 "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_128x128.png"
        COMMAND sips -z 256 256 "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_128x128@2x.png"
        COMMAND sips -z 256 256 "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_256x256.png"
        COMMAND sips -z 512 512 "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_256x256@2x.png"
        COMMAND sips -z 512 512 "${CMAKE_SOURCE_DIR}/resources/icon_codev.png" --out "${ICONSET_DIR}/icon_512x512.png"
        COMMAND iconutil -c icns "${ICONSET_DIR}" -o "${MACOSX_ICON_PATH}"
        DEPENDS "${CMAKE_SOURCE_DIR}/resources/icon_codev.png"
        COMMENT "Generating ${MACOSX_ICON_NAME} from resources/icon_codev.png"
        VERBATIM
    )
    target_sources(Autopilot_Tools PRIVATE "${MACOSX_ICON_PATH}")
    set_source_files_properties("${MACOSX_ICON_PATH}" PROPERTIES
        MACOSX_PACKAGE_LOCATION "Resources"
        GENERATED TRUE
    )

    # Without MACOSX_BUNDLE, add_executable() produces a plain Unix binary on
    # macOS, not a .app bundle - macdeployqt needs a bundle to work on.
    #
    # The rest of these properties fill in the Info.plist template. CMake's
    # built-in default template leaves CFBundleIdentifier/CFBundleName/
    # CFBundleVersion as *empty strings* when these aren't set, which is what
    # the previously shipped builds contained - an empty CFBundleIdentifier
    # breaks Launch Services registration and codesign validation, and is a
    # known cause of "the application is damaged and can't be opened".
    set_target_properties(Autopilot_Tools PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_SOURCE_DIR}/resources/MacOSXBundleInfo.plist.in"
        MACOSX_BUNDLE_BUNDLE_NAME "Autopilot_Tools"
        MACOSX_BUNDLE_EXECUTABLE_NAME "Autopilot_Tools"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.codev.autopilot_tools"
        MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION}"
        MACOSX_BUNDLE_ICON_FILE "${MACOSX_ICON_NAME}"
        MACOSX_BUNDLE_COPYRIGHT "Copyright © 2026 CoDev. All rights reserved."
    )
endif()

target_include_directories(Autopilot_Tools PRIVATE
    ${CMAKE_SOURCE_DIR}/app/include
    ${CMAKE_SOURCE_DIR}/third_party/mavlink
    ${CMAKE_SOURCE_DIR}/third_party/mavlink/common
    ${CMAKE_SOURCE_DIR}/app/src
    ${AUTOPILOT_TOOLS_GENERATED_DIR}
)

target_compile_definitions(Autopilot_Tools PRIVATE MAVLINK_USE_MESSAGE_INFO)

if(MSVC AND QT_VERSION_MAJOR EQUAL 5)
    # Qt 5.15's container headers call stdext::make_checked_array_iterator,
    # which MSVC 19.38 removed - see app/src/msvc_stdext_compat.h for why the
    # fix has to be a force-include rather than anything the source files can
    # do themselves. Named without a path so the option carries no directory
    # separators or spaces for the Visual Studio generator to mangle;
    # app/src is already on the include path above.
    target_compile_options(Autopilot_Tools PRIVATE /FImsvc_stdext_compat.h)
endif()

target_link_libraries(Autopilot_Tools PRIVATE
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Network
    Qt${QT_VERSION_MAJOR}::SerialPort
)

install(TARGETS Autopilot_Tools DESTINATION bin)
