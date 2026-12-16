cmake_minimum_required(VERSION 3.21)
project(z1_studio VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Qt6 6.5 REQUIRED COMPONENTS LinguistTools Core Gui Network Qml Quick QuickControls2 Quick3D)
qt_standard_project_setup(REQUIRES 6.5)
if(QT_KNOWN_POLICY_QTP0004)
    qt_policy(SET QTP0004 NEW)
endif()

qt_add_executable(z1_studio WIN32 MACOSX_BUNDLE
    src/main.cpp src/Language.h
    src/CartesianJog.cpp src/CartesianJog.h
    src/Controller.cpp src/Controller.h
    src/LocalController.cpp src/LocalController.h
    src/Kinematics.cpp src/Kinematics.h
    src/KeyJog.cpp src/KeyJog.h
    src/PadJog.cpp src/PadJog.h
    src/RailLink.cpp src/RailLink.h
    src/TrajFile.cpp src/TrajFile.h
    src/UiSelfTest.cpp src/UiSelfTest.h
    src/Z1Link.cpp src/Z1Link.h
    src/Z1Protocol.h
)

qt_add_qml_module(z1_studio
    URI Z1Studio
    VERSION 1.0
    QML_FILES
        qml/Main.qml
        qml/RobotView.qml
        qml/RobotLinks.qml
        qml/SidePanel.qml
        qml/DofRow.qml
        qml/RelativeSlider.qml
        qml/SaveTakeDialog.qml
    SOURCES
        src/MeshGeometry.cpp src/MeshGeometry.h
)

qt_add_translations(z1_studio
    TS_FILES translations/z1_studio_ka.ts
    RESOURCE_PREFIX "/i18n")

target_include_directories(z1_studio PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_definitions(z1_studio PRIVATE
    Z1_STUDIO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    _USE_MATH_DEFINES)
if(MSVC)
    target_compile_options(z1_studio PRIVATE /W3 /utf-8)
else()
    target_compile_options(z1_studio PRIVATE -Wall -Wextra)
endif()

target_link_libraries(z1_studio PRIVATE
    Qt6::Core Qt6::Gui Qt6::Network Qt6::Qml Qt6::Quick Qt6::QuickControls2 Qt6::Quick3D)
if(WIN32)
    target_link_libraries(z1_studio PRIVATE winmm)   # gamepad (joyGetPosEx)
endif()

# The baked model (assets/) sits next to the binary so deployed builds find it.
add_custom_command(TARGET z1_studio POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/assets $<TARGET_FILE_DIR:z1_studio>/assets)

include(GNUInstallDirs)
install(TARGETS z1_studio
    BUNDLE DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(WIN32)
    install(DIRECTORY assets DESTINATION ${CMAKE_INSTALL_BINDIR})
else()
    install(DIRECTORY assets DESTINATION ${CMAKE_INSTALL_DATADIR}/z1_studio)
endif()

# Bundles the Qt runtime: `cmake --install build --prefix dist` then zip dist/ (Windows),
# or feed dist/ to linuxdeploy for an AppImage.
qt_generate_deploy_qml_app_script(
    TARGET z1_studio
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR)
install(SCRIPT ${deploy_script})

# Headless checks (no GPU): `cmake -DZ1_STUDIO_TESTS=ON`, then
#   ./z1_studio_selftest assets [q1..q6]     model, kinematics, teach-file round trip
#   ./z1_studio_linktest [ip]                live link against sim_ctrl / z1_ctrl in SDK mode
option(Z1_STUDIO_TESTS "Build the headless test programs" OFF)
if(Z1_STUDIO_TESTS)
    qt_add_executable(z1_studio_selftest tests/selftest.cpp src/Kinematics.cpp src/CartesianJog.cpp src/TrajFile.cpp)
    target_compile_definitions(z1_studio_selftest PRIVATE _USE_MATH_DEFINES)
    target_link_libraries(z1_studio_selftest PRIVATE Qt6::Core Qt6::Gui)
    qt_add_executable(z1_studio_linktest tests/linktest.cpp src/Z1Link.cpp src/Z1Link.h)
    target_compile_definitions(z1_studio_linktest PRIVATE _USE_MATH_DEFINES)
    target_link_libraries(z1_studio_linktest PRIVATE Qt6::Core Qt6::Network)
    if(UNIX)
        set(controller_sources src/Controller.cpp src/LocalController.cpp src/CartesianJog.cpp
            src/Kinematics.cpp src/TrajFile.cpp src/Z1Link.cpp src/RailLink.cpp)
        if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
            qt_add_executable(z1_studio_localtest tests/localtest.cpp ${controller_sources})
            target_include_directories(z1_studio_localtest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
            # Relative to the test's temporary directory, isolated from the real controller.
            target_compile_definitions(z1_studio_localtest PRIVATE Z1_STUDIO_SOURCE_DIR="studio")
            target_link_libraries(z1_studio_localtest PRIVATE Qt6::Core Qt6::Gui Qt6::Network)
        endif()
        qt_add_executable(z1_studio_replaytest tests/replaytest.cpp ${controller_sources})
        target_include_directories(z1_studio_replaytest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_definitions(z1_studio_replaytest PRIVATE Z1_STUDIO_SOURCE_DIR="studio")
        target_link_libraries(z1_studio_replaytest PRIVATE Qt6::Core Qt6::Gui Qt6::Network util)
        qt_add_executable(z1_studio_padtest tests/padtest.cpp ${controller_sources} src/PadJog.cpp)
        target_include_directories(z1_studio_padtest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_compile_definitions(z1_studio_padtest PRIVATE _USE_MATH_DEFINES
            Z1_STUDIO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        target_link_libraries(z1_studio_padtest PRIVATE Qt6::Core Qt6::Gui Qt6::Network util)
    endif()
endif()
