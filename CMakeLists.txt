cmake_minimum_required(VERSION 3.20)
project(EQRouter LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_definitions(_USE_MATH_DEFINES)
if(MSVC)
  add_compile_options(/utf-8 /W4 /permissive- $<$<CONFIG:Release>:/O2>)
  # Static runtime: the DLL loads inside Voicemeeter, so avoid depending on its CRT.
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# ---- DSP tests (any platform)
add_executable(eqr_tests tests/test_dsp.cpp)

if(WIN32)
  # Steinberg ASIO SDK (free download): https://www.steinberg.net/developers/
  set(ASIOSDK_DIR "${CMAKE_SOURCE_DIR}/third_party/asiosdk" CACHE PATH "Path to the unpacked ASIO SDK")
  if(NOT EXISTS "${ASIOSDK_DIR}/common/iasiodrv.h")
    message(FATAL_ERROR "ASIO SDK not found. Download it from Steinberg and pass -DASIOSDK_DIR=<path> "
                        "(the folder that contains common/iasiodrv.h).")
  endif()

  add_library(eqrouter_asio SHARED driver/eqrouter_driver.cpp driver/eqrouter_asio.def)
  target_include_directories(eqrouter_asio PRIVATE "${ASIOSDK_DIR}/common")
  target_link_libraries(eqrouter_asio PRIVATE ole32 advapi32 shell32 uuid)

  # Control app: window + tray icon + hotkeys. Output: eqrouter.exe
  add_executable(eqrouter WIN32 app/eqrouter_app.cpp app/eqrouter_app.rc)
  target_link_libraries(eqrouter PRIVATE gdiplus shell32 ole32 user32 advapi32 uuid uxtheme)
endif()
