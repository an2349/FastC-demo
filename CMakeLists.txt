cmake_minimum_required(VERSION 3.16)
project(fastc2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()


add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion
                    -Wno-sign-conversion -Wnon-virtual-dtor)

option(FASTC_SANITIZE "Bật ASan + UBSan" OFF)
if(FASTC_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=address,undefined)
endif()

set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)


find_library(LIBURING_LIB uring)
find_path(LIBURING_INC liburing.h)
if(LIBURING_LIB AND LIBURING_INC)
    set(FASTC_HAVE_URING ON)
    message(STATUS "liburing: ${LIBURING_LIB}")
else()
    set(FASTC_HAVE_URING OFF)
    message(STATUS "liburing không có -- ingest dùng recvmmsg")
endif()


add_library(fastc_core
    src/node/dsp.cpp
    src/node/node.cpp
    src/node/ranging.cpp
    src/fusion/solve.cpp
    src/fusion/associate.cpp
    src/fusion/config.cpp
    src/fusion/calibrate.cpp
    src/fusion/track.cpp
    src/ingest/reassembly.cpp
    src/ingest/network_policy.cpp
)
target_include_directories(fastc_core PUBLIC include)
target_link_libraries(fastc_core PUBLIC Threads::Threads)

add_library(fastc_ingest src/ingest/receiver.cpp)
target_link_libraries(fastc_ingest PUBLIC fastc_core)
if(FASTC_HAVE_URING)
    target_compile_definitions(fastc_ingest PUBLIC FASTC_HAVE_URING=1)
    target_include_directories(fastc_ingest PUBLIC ${LIBURING_INC})
    target_link_libraries(fastc_ingest PUBLIC ${LIBURING_LIB})
endif()

add_library(fastc_api src/api/http.cpp)
target_link_libraries(fastc_api PUBLIC fastc_core)

add_executable(fastc2 src/supervisor/main.cpp)
target_link_libraries(fastc2 PRIVATE fastc_core fastc_ingest fastc_api)


set(FASTC_RUNTIME_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/config/site.toml")
add_custom_command(OUTPUT "${FASTC_RUNTIME_CONFIG}"
    COMMAND ${CMAKE_COMMAND} -E make_directory
            "${CMAKE_CURRENT_BINARY_DIR}/config"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/config/site.toml"
            "${FASTC_RUNTIME_CONFIG}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/config/site.toml"
    COMMENT "Sync config/site.toml next to fastc2"
    VERBATIM)
add_custom_target(fastc2_config ALL DEPENDS "${FASTC_RUNTIME_CONFIG}")
add_dependencies(fastc2 fastc2_config)


add_executable(csi_synth tools/csi_synth.cpp)
target_link_libraries(csi_synth PRIVATE fastc_core)

add_executable(csi_record tools/csi_record.cpp)
target_link_libraries(csi_record PRIVATE fastc_core)

add_executable(csi_replay tools/csi_replay.cpp)
target_link_libraries(csi_replay PRIVATE fastc_core)


enable_testing()
add_executable(http_abort_stress tests/http_abort_stress.cpp)

add_executable(fastc_tests
    tests/unit/test_main.cpp
    tests/unit/test_dsp.cpp
    tests/unit/test_solve.cpp
    tests/unit/test_node.cpp
    tests/unit/test_ranging.cpp
    tests/unit/test_wire.cpp
    tests/unit/test_associate.cpp
    tests/unit/test_calibrate.cpp
    tests/unit/test_track.cpp
    tests/unit/test_network.cpp
)
target_link_libraries(fastc_tests PRIVATE fastc_core)
add_test(NAME unit COMMAND fastc_tests)

add_test(NAME e2e_synth
         COMMAND ${CMAKE_COMMAND}
                 -DSYNTH=$<TARGET_FILE:csi_synth>
                 -DTESTS=$<TARGET_FILE:fastc_tests>
                 -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_e2e.cmake)

add_test(NAME runtime_node_respawn
         COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_runtime.sh
                 $<TARGET_FILE:fastc2>
                 $<TARGET_FILE:csi_synth>
                 $<TARGET_FILE:csi_replay>
                 $<TARGET_FILE:csi_record>
                 $<TARGET_FILE:http_abort_stress>
                 ${CMAKE_CURRENT_SOURCE_DIR}/config/site.toml
                 ${FASTC_HAVE_URING})
set_tests_properties(runtime_node_respawn
                     PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
