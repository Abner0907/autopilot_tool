cmake_minimum_required(VERSION 3.16)
# VERSION is not cosmetic: it populates PROJECT_VERSION, which fills
# CFBundleVersion/CFBundleShortVersionString in the macOS bundle's
# Info.plist. Leaving it unset makes those empty strings, which macOS
# treats as a malformed bundle.
# C is enabled for the vendored XZ Embedded decoder (third_party/xz_embedded),
# which is C99 - everything the app itself is written in stays C++.
project(athena VERSION 1.0.0 LANGUAGES CXX C)

# Must be set before the first target is defined to take effect. Also
# becomes LSMinimumSystemVersion in the bundle's Info.plist. 11.0 is the
# floor for Apple Silicon.
if(APPLE AND NOT CMAKE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum macOS version" FORCE)
endif()

# The version shown in the window title. Resolved from the git tag so a
# tagged build identifies itself without anyone editing a version string by
# hand. CI passes -DATHENA_VERSION explicitly (a tag push there is
# the authoritative version); locally we fall back to `git describe`, and to
# PROJECT_VERSION when there is no tag or no git at all (e.g. a source
# tarball).
if(NOT ATHENA_VERSION)
    find_package(Git QUIET)
    if(GIT_FOUND)
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" describe --tags --always
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            OUTPUT_VARIABLE ATHENA_VERSION
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
    endif()
endif()
if(NOT ATHENA_VERSION)
    set(ATHENA_VERSION "v${PROJECT_VERSION}")
endif()
message(STATUS "Athena version: ${ATHENA_VERSION}")

# Handed to the code as a generated header rather than a -D definition: a
# quoted string in target_compile_definitions() has to survive the
# generator's escaping, and the Visual Studio generator mangles it (the
# Windows builds showed "v1" instead of the full tag). See version.h.in.
set(ATHENA_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/app/src/athena_version.h.in"
    "${ATHENA_GENERATED_DIR}/athena_version.h"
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

# Android's dynamic linker only learned to resolve ELF TLS relocations in
# API 29 (Android 10). Qt 6.6 sets minSdkVersion 28, and NDK r23+ Clang
# defaults to *native* TLS, so any `thread_local` (we have one in
# ulog_plot_widget.cpp, and libc++ has its own) emits relocations an
# Android 9 device cannot resolve - the library fails to dlopen at startup
# with "unknown reloc type 17" (R_ARM_TLS_DTPMOD32 on 32-bit ARM; the
# arm64 equivalent fails the same way) and the app dies in QtNative's
# System.load before main() ever runs.
#
# -femulated-tls restores the pre-r23 behaviour: thread_local goes through
# __emutls_get_address (a plain function call, resolved by compiler-rt)
# instead of TLS relocations, which works on every API level. It has to be
# set before the first target is defined so the vendored third_party
# libraries get it too, and passed at link time as well as compile time.
#
# This is the supported fix rather than downgrading the NDK: Qt 6.6's
# prebuilt Android libraries are built with r25b, and pairing them with an
# older NDK risks libc++/ABI mismatches instead.
if(ANDROID)
    add_compile_options(-femulated-tls)
    add_link_options(-femulated-tls)
endif()

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets Network SerialPort)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets Network SerialPort)

set(ATHENA_SOURCES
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
    app/src/xz_decompress.cpp
    app/src/xz_decompress.h
    app/src/mavftp_downloader.cpp
    app/src/mavftp_downloader.h
    app/src/vehicle_param_metadata.cpp
    app/src/vehicle_param_metadata.h
    app/src/parameter_viewer_window.cpp
    app/src/parameter_viewer_window.h
    app/src/parameter_edit_dialog.cpp
    app/src/parameter_edit_dialog.h
    app/src/log_download_window.cpp
    app/src/log_download_window.h
    app/src/log_source.h
    app/src/log_csv_export.cpp
    app/src/log_csv_export.h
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
    app/src/log_flight_review.cpp
    app/src/log_analyzers.h
    app/src/log_batch_report.cpp
    app/src/log_batch_report.h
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
    app/src/app_theme.cpp
    app/src/app_theme.h
    app/src/msvc_stdext_compat.h
    app/src/athena_version.h.in
    app/src/mavftp_uploader.cpp
    app/src/mavftp_uploader.h
    app/src/esc_file_transfer_panel.cpp
    app/src/esc_file_transfer_panel.h
    app/src/advanced_window.cpp
    app/src/advanced_window.h
    app/src/mavlink_send_panel.cpp
    app/src/mavlink_send_panel.h
    app/src/vehicle_ui_window.cpp
    app/src/vehicle_ui_window.h
    app/src/joystick.cpp
    app/src/joystick.h
    app/src/mission_manager.cpp
    app/src/mission_manager.h
    app/src/mission_patterns.cpp
    app/src/mission_patterns.h
    app/src/mission_plan_file.cpp
    app/src/mission_plan_file.h
    app/src/mission_plan_panel.cpp
    app/src/mission_plan_panel.h
    app/src/mavlink_link.h
    app/src/mavlink_forwarder.cpp
    app/src/mavlink_forwarder.h
    app/src/serial_link.cpp
    app/src/serial_link.h
    app/src/udp_link.cpp
    app/src/udp_link.h
    app/src/tcp_link.cpp
    app/src/tcp_link.h
    app/src/mcap_camera_panel.cpp
    app/src/mcap_camera_panel.h
    app/src/vio_health_panel.cpp
    app/src/vio_health_panel.h
    app/src/continuity_panel.cpp
    app/src/continuity_panel.h
    app/src/mcap_loader.cpp
    app/src/mcap_loader.h
    app/src/tlog_parser.cpp
    app/src/tlog_parser.h
    app/src/aes256.cpp
    app/src/aes256.h
    app/src/ulog_decrypt.cpp
    app/src/ulog_decrypt.h
    app/src/mavlink_fields.h
    app/src/mavlink_receiver.cpp
    app/src/mavlink_receiver.h
    resources/resources.qrc
)

# qt_add_executable() creates the Android module library and deployment
# metadata needed to produce an APK. Qt 5 does not provide that helper, so
# retain add_executable() for the existing Qt 5 desktop builds.
if(QT_VERSION_MAJOR GREATER_EQUAL 6)
    qt_add_executable(Athena ${ATHENA_SOURCES})
else()
    add_executable(Athena ${ATHENA_SOURCES})
endif()

if(ANDROID)
    # These properties are supported by Qt 6.6 and are consumed by
    # androiddeployqt when it produces the APK.
    set_target_properties(Athena PROPERTIES
        QT_ANDROID_VERSION_CODE 1
        QT_ANDROID_VERSION_NAME "${PROJECT_VERSION}"
    )
endif()

if(WIN32)
    target_sources(Athena PRIVATE resources/win_icon.rc)

    # Without this the linker builds a /SUBSYSTEM:CONSOLE binary, so double
    # clicking the .exe pops up a console window behind the GUI. WIN32_EXECUTABLE
    # switches it to /SUBSYSTEM:WINDOWS; Qt's CMake config notices the property
    # and links qtmain/Qt::EntryPoint, which supplies the WinMain that then calls
    # our main(). Qt 6's qt_add_executable() already defaults this to TRUE - it is
    # the Qt 5 add_executable() path that needs it, and setting it for both keeps
    # the two builds identical.
    set_target_properties(Athena PROPERTIES WIN32_EXECUTABLE TRUE)
endif()

if(APPLE)
    # The .icns is generated from resources/icon_auto.png at configure time
    # (see below) and must be listed as a source with MACOSX_PACKAGE_LOCATION
    # so CMake copies it into Contents/Resources/ inside the bundle.
    set(MACOSX_ICON_NAME "Athena.icns")
    set(MACOSX_ICON_PATH "${CMAKE_CURRENT_BINARY_DIR}/${MACOSX_ICON_NAME}")

    # sips/iconutil ship with macOS, so this needs no extra dependency.
    # An .iconset directory with the conventional size/scale filenames is
    # what iconutil consumes.
    set(ICONSET_DIR "${CMAKE_CURRENT_BINARY_DIR}/Athena.iconset")
    file(MAKE_DIRECTORY "${ICONSET_DIR}")
    add_custom_command(
        OUTPUT "${MACOSX_ICON_PATH}"
        COMMAND sips -z 16 16   "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_16x16.png"
        COMMAND sips -z 32 32   "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_16x16@2x.png"
        COMMAND sips -z 32 32   "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_32x32.png"
        COMMAND sips -z 64 64   "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_32x32@2x.png"
        COMMAND sips -z 128 128 "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_128x128.png"
        COMMAND sips -z 256 256 "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_128x128@2x.png"
        COMMAND sips -z 256 256 "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_256x256.png"
        COMMAND sips -z 512 512 "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_256x256@2x.png"
        COMMAND sips -z 512 512 "${CMAKE_SOURCE_DIR}/resources/icon_auto.png" --out "${ICONSET_DIR}/icon_512x512.png"
        COMMAND iconutil -c icns "${ICONSET_DIR}" -o "${MACOSX_ICON_PATH}"
        DEPENDS "${CMAKE_SOURCE_DIR}/resources/icon_auto.png"
        COMMENT "Generating ${MACOSX_ICON_NAME} from resources/icon_auto.png"
        VERBATIM
    )
    target_sources(Athena PRIVATE "${MACOSX_ICON_PATH}")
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
    set_target_properties(Athena PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_SOURCE_DIR}/resources/MacOSXBundleInfo.plist.in"
        MACOSX_BUNDLE_BUNDLE_NAME "Athena"
        MACOSX_BUNDLE_EXECUTABLE_NAME "Athena"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.octorpus.athena"
        MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION}"
        MACOSX_BUNDLE_ICON_FILE "${MACOSX_ICON_NAME}"
        MACOSX_BUNDLE_COPYRIGHT "Copyright © 2026 octorpus. All rights reserved."
    )
endif()

# The .xz decoder PX4's onboard parameter metadata is compressed with. Built
# as its own static library so upstream's C sources keep their own compile
# settings and stay untouched - see third_party/xz_embedded/README.
add_library(xz_embedded STATIC
    third_party/xz_embedded/xz_crc32.c
    third_party/xz_embedded/xz_crc64.c
    third_party/xz_embedded/xz_dec_lzma2.c
    third_party/xz_embedded/xz_dec_stream.c
)
target_include_directories(xz_embedded PUBLIC ${CMAKE_SOURCE_DIR}/third_party/xz_embedded)
# PX4 writes parameters.json.xz with a CRC64 integrity check, so the decoder
# has to verify one. PUBLIC because xz.h only declares xz_crc64_init() when
# this is set, and app/src/xz_decompress.cpp calls it.
target_compile_definitions(xz_embedded PUBLIC XZ_USE_CRC64)
set_target_properties(xz_embedded PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)
target_link_libraries(Athena PRIVATE xz_embedded)

# Stream MCAP independently of the widget layer. Keep uncompressed logs
# available on targets without system compression libraries.
add_library(athena_mcap STATIC app/src/mcap_parser.cpp app/src/mcap_parser.h
    app/src/mcap_continuity.cpp app/src/mcap_continuity.h)
target_link_libraries(athena_mcap PUBLIC Qt${QT_VERSION_MAJOR}::Core)
target_include_directories(athena_mcap PUBLIC app/src)
target_link_libraries(Athena PRIVATE athena_mcap)
function(athena_mcap_codec name header lib)
    find_path(ATHENA_${name}_INCLUDE_DIR ${header})
    find_library(ATHENA_${name}_LIBRARY NAMES ${lib} lib${lib})
    if(ATHENA_${name}_INCLUDE_DIR AND ATHENA_${name}_LIBRARY)
        target_include_directories(athena_mcap PRIVATE ${ATHENA_${name}_INCLUDE_DIR})
        target_link_libraries(athena_mcap PRIVATE ${ATHENA_${name}_LIBRARY})
        target_compile_definitions(athena_mcap PRIVATE ATHENA_HAS_${name})
    else()
        message(STATUS "MCAP ${name} decompression unavailable")
    endif()
endfunction()
athena_mcap_codec(ZSTD zstd.h zstd)
athena_mcap_codec(LZ4 lz4frame.h lz4)

if(NOT ANDROID AND NOT IOS)
    target_sources(athena_mcap PRIVATE app/src/vio_replay.cpp app/src/vio_replay.h)
    add_executable(VioReplayTest EXCLUDE_FROM_ALL tools/test_vio_replay.cpp)
    target_link_libraries(VioReplayTest PRIVATE athena_mcap)
    target_sources(Athena PRIVATE app/src/ulog_vio_replay.cpp)
    set(ATHENA_VIO_REPLAY_EXECUTABLE "" CACHE FILEPATH "Default Octopus replay backend for this desktop build")
    set_property(SOURCE app/src/ulog_vio_replay.cpp APPEND PROPERTY COMPILE_DEFINITIONS
        ATHENA_DEFAULT_REPLAY="${ATHENA_VIO_REPLAY_EXECUTABLE}")
endif()

option(ATHENA_ENABLE_VIO_CALIBRATION "Build the independent native VIO calibration tool" ON)
option(ATHENA_REQUIRE_VIO_CALIBRATION "Fail configuration if the calibration UI or worker is unavailable" OFF)
if(ANDROID OR IOS)
    set(ATHENA_ENABLE_VIO_CALIBRATION OFF)
elseif(ATHENA_ENABLE_VIO_CALIBRATION)
    find_package(Eigen3 QUIET)
    find_package(yaml-cpp QUIET)
    find_package(nlohmann_json QUIET)
    include(calibration/opencv.cmake)
    if(NOT (Eigen3_FOUND AND yaml-cpp_FOUND AND nlohmann_json_FOUND AND OpenCV_FOUND))
        message(WARNING "VIO calibration disabled. Install Eigen3, yaml-cpp, nlohmann_json and OpenCV 4 with aruco.")
        set(ATHENA_ENABLE_VIO_CALIBRATION OFF)
    endif()
endif()
if(ATHENA_REQUIRE_VIO_CALIBRATION AND NOT ATHENA_ENABLE_VIO_CALIBRATION)
    message(FATAL_ERROR "VIO Calibration required. Check ATHENA_ENABLE_VIO_CALIBRATION and dependencies: Eigen3=${Eigen3_FOUND}, yaml-cpp=${yaml-cpp_FOUND}, nlohmann_json=${nlohmann_json_FOUND}, OpenCV=${OpenCV_FOUND}")
endif()
message(STATUS "VIO Calibration: ${ATHENA_ENABLE_VIO_CALIBRATION}")
configure_file(app/src/calibration/feature.h.in
               "${ATHENA_GENERATED_DIR}/calibration_feature.h" @ONLY)
if(ATHENA_ENABLE_VIO_CALIBRATION)
    add_subdirectory(calibration)
    target_sources(Athena PRIVATE app/src/calibration/launcher.cpp)
    add_dependencies(Athena AthenaCalibration)
    if(ATHENA_REQUIRE_VIO_CALIBRATION)
        find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Test)
        add_executable(CalibrationLauncherTest EXCLUDE_FROM_ALL
            tools/test_calibration_launcher.cpp app/src/calibration/launcher.cpp)
        target_include_directories(CalibrationLauncherTest PRIVATE app/src "${ATHENA_GENERATED_DIR}")
        target_link_libraries(CalibrationLauncherTest PRIVATE Qt${QT_VERSION_MAJOR}::Widgets Qt${QT_VERSION_MAJOR}::Test)
        set_target_properties(CalibrationLauncherTest PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests")
    endif()
endif()

if(NOT ANDROID)
    add_executable(McapTest EXCLUDE_FROM_ALL tools/test_mcap.cpp)
    target_link_libraries(McapTest PRIVATE athena_mcap)
endif()

target_include_directories(Athena PRIVATE
    ${CMAKE_SOURCE_DIR}/app/include
    ${CMAKE_SOURCE_DIR}/third_party/mavlink
    ${CMAKE_SOURCE_DIR}/third_party/mavlink/common
    ${CMAKE_SOURCE_DIR}/app/src
    ${ATHENA_GENERATED_DIR}
)

target_compile_definitions(Athena PRIVATE MAVLINK_USE_MESSAGE_INFO)

if(MSVC AND QT_VERSION_MAJOR EQUAL 5)
    # Qt 5.15's container headers call stdext::make_checked_array_iterator,
    # which MSVC 19.38 removed - see app/src/msvc_stdext_compat.h for why the
    # fix has to be a force-include rather than anything the source files can
    # do themselves. Named without a path so the option carries no directory
    # separators or spaces for the Visual Studio generator to mangle;
    # app/src is already on the include path above.
    target_compile_options(Athena PRIVATE /FImsvc_stdext_compat.h)
    if(TARGET CalibrationLauncherTest)
        target_compile_options(CalibrationLauncherTest PRIVATE /FImsvc_stdext_compat.h)
    endif()
endif()

target_link_libraries(Athena PRIVATE
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Network
    Qt${QT_VERSION_MAJOR}::SerialPort
)

# The offline exporter has its own entry point and no vehicle connection.
if(NOT ANDROID)
    add_executable(AthenaReport
        app/src/log_report_cli.cpp app/src/log_report.cpp app/src/log_report_charts.cpp
        app/src/log_analysis.cpp app/src/log_analyzers.cpp app/src/log_flight_review.cpp app/src/flight_modes.cpp
        app/src/docx_writer.cpp app/src/pdf_outline.cpp
        app/src/ulog_parser.cpp app/src/ulog_decrypt.cpp app/src/aes256.cpp
        app/src/dataflash_parser.cpp
    )
    target_include_directories(AthenaReport PRIVATE app/src app/include ${ATHENA_GENERATED_DIR})
    target_link_libraries(AthenaReport PRIVATE Qt${QT_VERSION_MAJOR}::Widgets)
    if(MSVC AND QT_VERSION_MAJOR EQUAL 5)
        target_compile_options(AthenaReport PRIVATE /FImsvc_stdext_compat.h)
    endif()
endif()

# Joystick support (vehicle_ui's manual control), through SDL2 as
# QGroundControl does it.
#
# A system SDL2 is used when there is one; otherwise it is fetched and
# built from source, statically, the way QGC pulls SDL in through CPM (see
# its src/Utilities/SDL/CMakeLists.txt). Relying on a system package alone
# is what left the Windows CI build without joystick support: the runners
# have no SDL, find_package quietly failed, and the feature compiled out
# of the released binary while local Linux builds worked.
#
# -DATHENA_FETCH_SDL=OFF for a build that must not reach the
# network; the app still builds and says why the joystick panel is empty.
#
# Android is left out on purpose. SDL's Android backend is not a plain
# library: SDL_android.c is always compiled and reaches into the video
# backend (Android_Window, Android_SendResize) and the platform's sensor
# and looper APIs, so a joystick-only, video-less static build does not
# link at all - which is what broke the Android CI job. Building it whole
# would then need SDL's own Java glue (SDLActivity) inside the APK, an
# activity this app does not have and does not want. A phone running this
# app has no USB joystick plugged into it either, so there is nothing to
# gain from carrying that.
option(ATHENA_FETCH_SDL "Download and build SDL2 when the system has none" ON)

set(ATHENA_SDL_TARGET "")

if(ANDROID)
    message(STATUS "SDL2: skipped on Android (see the note in CMakeLists.txt)")
else()
find_package(SDL2 QUIET)

if(SDL2_FOUND)
    message(STATUS "SDL2: using the system package")
    # SDL2's own config exports either a target or the old-style variables,
    # depending on how the platform packages it.
    if(TARGET SDL2::SDL2)
        set(ATHENA_SDL_TARGET SDL2::SDL2)
    else()
        target_include_directories(Athena PRIVATE ${SDL2_INCLUDE_DIRS})
        target_link_libraries(Athena PRIVATE ${SDL2_LIBRARIES})
        set(ATHENA_SDL_TARGET "system-variables")
    endif()
elseif(ATHENA_FETCH_SDL)
    message(STATUS "SDL2: not installed, building it from source")
    include(FetchContent)
    # Only what a joystick needs is built - no audio, video, or renderer -
    # which keeps this to a fraction of a full SDL build.
    set(SDL_SHARED OFF CACHE BOOL "" FORCE)
    set(SDL_STATIC ON CACHE BOOL "" FORCE)
    set(SDL_STATIC_PIC ON CACHE BOOL "" FORCE)
    set(SDL_TEST OFF CACHE BOOL "" FORCE)
    # SDL's own spelling: without this its install rules join ours and the
    # package ends up carrying SDL headers and a static library.
    set(SDL2_DISABLE_INSTALL ON CACHE BOOL "" FORCE)
    set(SDL2_DISABLE_UNINSTALL ON CACHE BOOL "" FORCE)
    set(SDL_AUDIO OFF CACHE BOOL "" FORCE)
    set(SDL_VIDEO OFF CACHE BOOL "" FORCE)
    set(SDL_RENDER OFF CACHE BOOL "" FORCE)
    set(SDL_JOYSTICK ON CACHE BOOL "" FORCE)
    set(SDL_HAPTIC ON CACHE BOOL "" FORCE)  # joystick support does not build without it
    set(SDL_HIDAPI ON CACHE BOOL "" FORCE)
    FetchContent_Declare(
        SDL2
        GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
        GIT_TAG release-2.30.9
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(SDL2)
    if(TARGET SDL2-static)
        set(ATHENA_SDL_TARGET SDL2-static)
    endif()
endif()
endif()  # NOT ANDROID

if(ATHENA_SDL_TARGET)
    target_compile_definitions(Athena PRIVATE ATHENA_HAS_SDL)
    if(NOT ATHENA_SDL_TARGET STREQUAL "system-variables")
        target_link_libraries(Athena PRIVATE ${ATHENA_SDL_TARGET})
    endif()
    message(STATUS "Joystick support: enabled")
elseif(ANDROID)
    message(STATUS "Joystick support: disabled (Android)")
else()
    message(STATUS "Joystick support: DISABLED - no SDL2 and fetching is off")
endif()

install(TARGETS Athena DESTINATION bin)
