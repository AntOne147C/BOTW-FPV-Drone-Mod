cmake_minimum_required(VERSION 3.24)
project(BotwFpv VERSION 0.4.1 LANGUAGES CXX RC)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Static runtime: players don't need any extra redistributable.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

include(FetchContent)
FetchContent_Declare(VulkanHeaders
    URL https://github.com/KhronosGroup/Vulkan-Headers/archive/refs/tags/vulkan-sdk-1.4.350.0.zip
    SOURCE_SUBDIR do-not-add-as-subproject)
FetchContent_MakeAvailable(VulkanHeaders)

set_source_files_properties(resources/models.rc PROPERTIES OBJECT_DEPENDS
    "${CMAKE_SOURCE_DIR}/resources/models/cinewhoop.mesh;${CMAKE_SOURCE_DIR}/resources/models/freestyle.mesh;${CMAKE_SOURCE_DIR}/resources/models/racer.mesh;${CMAKE_SOURCE_DIR}/resources/models/longrange.mesh;${CMAKE_SOURCE_DIR}/resources/models/cameradrone.mesh;${CMAKE_SOURCE_DIR}/resources/models/mada.mesh")

add_library(BotwFpv SHARED
    resources/models.rc
    src/betaflight.cpp
    src/cemu.cpp
    src/controls.cpp
    src/drone.cpp
    src/drone_model.cpp
    src/drone_view.cpp
    src/game_gear.cpp
    src/gear_shape.cpp
    src/hooks.cpp
    src/hud.cpp
    src/key_map.cpp
    src/layer.cpp
    src/log.cpp
    src/menu.cpp
    src/pilot_pose.cpp
    src/overlay.cpp
    src/panel.cpp
    src/radio.cpp
    src/radio_device.cpp
    src/recorder.cpp
    src/settings.cpp
    src/sound.cpp
    src/game_sound.cpp
    src/sound_device.cpp
    src/weather.cpp)
target_include_directories(BotwFpv PRIVATE src)
target_include_directories(BotwFpv SYSTEM PRIVATE ${vulkanheaders_SOURCE_DIR}/include third_party/libfpv)
target_compile_definitions(BotwFpv PRIVATE
    WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE
    BOTWFPV_VERSION="${PROJECT_VERSION}")
target_compile_options(BotwFpv PRIVATE /W4 /utf-8)
option(BOTWFPV_PROFILE "Write in the log where the time goes, see src/profile.h" OFF)
if (BOTWFPV_PROFILE)
    target_compile_definitions(BotwFpv PRIVATE BOTWFPV_PROFILE)
endif()
set(MEDIA_LIBRARIES mfplat mfreadwrite mfuuid mmdevapi ole32 shell32)
target_link_libraries(BotwFpv PRIVATE user32 gdi32 gdiplus hid cfgmgr32 xaudio2 delayimp ${MEDIA_LIBRARIES})
# Some editions of Windows come without them: no videos then, but the rest works.
target_link_options(BotwFpv PRIVATE /DELAYLOAD:mfplat.dll /DELAYLOAD:mfreadwrite.dll)

# Math/collision self-test, runs without Cemu.
add_executable(drone_test tests/drone_test.cpp tests/options_test.cpp tests/model_test.cpp tests/radio_test.cpp tests/betaflight_test.cpp tests/media_test.cpp
    src/betaflight.cpp src/controls.cpp src/drone.cpp src/drone_model.cpp src/drone_view.cpp src/gear_shape.cpp src/hud.cpp src/key_map.cpp src/menu.cpp src/panel.cpp src/pilot_pose.cpp src/radio.cpp src/recorder.cpp src/settings.cpp src/sound.cpp src/game_sound.cpp src/weather.cpp resources/models.rc)
target_include_directories(drone_test PRIVATE src)
target_include_directories(drone_test SYSTEM PRIVATE third_party/libfpv)
target_compile_definitions(drone_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE
    LIBFPV_DIR=L"${CMAKE_SOURCE_DIR}/third_party/libfpv" BETAFLIGHT_TEST_DATA=L"${CMAKE_BINARY_DIR}/betaflight-test")
target_compile_options(drone_test PRIVATE /W4 /utf-8)
target_link_libraries(drone_test PRIVATE user32 gdi32 gdiplus ${MEDIA_LIBRARIES})

# dist/ is exactly what goes in a release ZIP.
set(DIST ${CMAKE_SOURCE_DIR}/dist)
add_custom_target(dist ALL
    COMMAND ${CMAKE_COMMAND} -E make_directory ${DIST}/BotwFpv/layer
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:BotwFpv> ${DIST}/BotwFpv/layer/BotwFpv.dll
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_SOURCE_DIR}/resources/BotwFpv_layer.json ${DIST}/BotwFpv/layer/BotwFpv_layer.json
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/third_party/libfpv ${DIST}/BotwFpv/layer/libfpv
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/resources/graphicPack ${DIST}/BotwFpv/graphicPack
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_SOURCE_DIR}/resources/BOTW-FPV.bat ${DIST}/BOTW-FPV.bat
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_SOURCE_DIR}/LICENSE ${CMAKE_SOURCE_DIR}/THIRD_PARTY.md ${CMAKE_SOURCE_DIR}/README.md ${DIST}/BotwFpv
    DEPENDS BotwFpv)
