cmake_minimum_required(VERSION 3.16)
project(ia_swarm CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# devourer source tree (headers + examples/common helpers): the git submodule.
set(DEVOURER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/devourer" CACHE PATH "devourer source tree")
# Optional: a prebuilt libdevourer.a. Empty = build it from DEVOURER_DIR.
set(DEVOURER_LIB "" CACHE FILEPATH "prebuilt libdevourer.a")

find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(libusb REQUIRED IMPORTED_TARGET libusb-1.0)

if(DEVOURER_LIB)
  add_library(devourer STATIC IMPORTED)
  set_target_properties(devourer PROPERTIES IMPORTED_LOCATION "${DEVOURER_LIB}")
  target_include_directories(devourer INTERFACE ${DEVOURER_DIR}/src ${DEVOURER_DIR}/hal)
  target_link_libraries(devourer INTERFACE PkgConfig::libusb Threads::Threads)
  # The .a must be a Jaguar1-only build (RTL8812AU).
  target_compile_definitions(devourer INTERFACE DEVOURER_HAVE_JAGUAR1=1)
else()
  # libdevourer is restricted to Jaguar1 (RTL8812AU / 8811AU / 8821AU):
  # every other chip and transport is forced off, whatever the cache says.
  set(DEVOURER_JAGUAR1 ON CACHE BOOL "" FORCE)
  foreach(opt DEVOURER_8814 DEVOURER_JAGUAR2_8822B DEVOURER_JAGUAR2_8821C
              DEVOURER_JAGUAR3_8822C DEVOURER_JAGUAR3_8822E DEVOURER_8733B
              DEVOURER_KESTREL_8852B DEVOURER_KESTREL_8852C
              DEVOURER_PCIE DEVOURER_SDIO DEVOURER_MT7612U DEVOURER_MT76X0U
              DEVOURER_MT7921U DEVOURER_MT7921)
    set(${opt} OFF CACHE BOOL "" FORCE)
  endforeach()
  add_subdirectory(${DEVOURER_DIR} devourer EXCLUDE_FROM_ALL)
endif()

# Demo-side helpers we reuse: env-driven DeviceConfig/logging, USB selection.
add_library(devourer_common STATIC
  ${DEVOURER_DIR}/examples/common/env_config.cpp
  ${DEVOURER_DIR}/examples/common/usb_select.cpp)
target_include_directories(devourer_common PUBLIC ${DEVOURER_DIR}/examples/common)
target_link_libraries(devourer_common PUBLIC devourer PkgConfig::libusb Threads::Threads)

# One program per src/<name>.cpp.
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
foreach(src ${APP_SOURCES})
  get_filename_component(app ${src} NAME_WE)
  add_executable(${app} ${src})
  target_link_libraries(${app} PRIVATE devourer_common devourer
                        PkgConfig::libusb Threads::Threads)
endforeach()
