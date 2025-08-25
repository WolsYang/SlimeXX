cmake_minimum_required(VERSION 3.20)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(lsm6dsr_kalman)

target_include_directories(app PRIVATE include drivers)

target_sources(app PRIVATE
    src/main.c
    drivers/lsm6dsr_driver.c
    kalman_filter.c
)
