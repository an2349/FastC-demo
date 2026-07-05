cmake_minimum_required(VERSION 3.10)
project(FAST-C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native -Wall -Wextra -fno-exceptions -fno-rtti -pthread")

find_library(LIBURING uring REQUIRED)
find_library(LIBSODIUM sodium REQUIRED)

include_directories(include common src/WifiSensing src/WifiSensing/Worker)

#add_executable(Broker src/main.cpp )

add_executable(Broker src/main.cpp
        src/BrokerServer.cpp
        include/Protocol.h
        src/Workers.cpp
        src/MemManager.cpp
        src/Workers.h
        src/MemManager.h
        include/MQTT_flag.h
        src/Frame/FastC_handler.cpp
        src/Frame/FastC_handler.h
        src/BrokerServer.h
        src/HandShake/HandShake_handler.cpp
        src/HandShake/HandShake_handler.h
        include/wifi_sensing_base_udp_packet.h
        include/Csiprocessor.h
        src/WifiSensing/CsiHandler.cpp
        src/WifiSensing/CsiHandler.h
        src/WifiSensing/ws_config.h
        src/WifiSensing/Worker/CsiWorker.cpp
        src/WifiSensing/Worker/CsiWorker.h
        src/RenderServer.cpp
        src/RenderServer.h
        src/Crypto/Crypto.cpp
        src/Crypto/Crypto.h
        src/SessionStore.h
)
target_link_libraries(Broker pthread ${LIBURING} ${LIBSODIUM})
