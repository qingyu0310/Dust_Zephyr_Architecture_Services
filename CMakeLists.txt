# services/CMakeLists.txt

if(CONFIG_DUST_SVC_IMU)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/imu/imu.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/imu/heater.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/imu/processor.cpp
    )
    target_include_directories(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/imu
        ${CMAKE_CURRENT_SOURCE_DIR}/../modules/imu
    )
endif()

if(CONFIG_DUST_SVC_REMOTE)
    zephyr_linker_sources(ROM_SECTIONS ../cmd/linker/remote.ld)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/remotes/remote.cpp
    )
    target_include_directories(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/remotes
    )
endif()
