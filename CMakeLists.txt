cmake_minimum_required(VERSION 3.16)
project(libmsp C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(msp STATIC src/libmsp.c)
target_include_directories(msp PUBLIC include)

if(MSVC)
    target_compile_options(msp PRIVATE /W4)
else()
    target_compile_options(msp PRIVATE -Wall -Wextra -Wpedantic)
endif()

option(LIBMSP_BUILD_TESTS "Build and run libmsp tests" ON)

if(LIBMSP_BUILD_TESTS)
    file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.c)

    foreach(test_src IN LISTS TEST_SOURCES)
        get_filename_component(test_name ${test_src} NAME_WE)

        add_executable(${test_name} ${test_src})
        target_link_libraries(${test_name} PRIVATE msp)

        if(MSVC)
            target_compile_options(${test_name} PRIVATE /W4)
            target_compile_definitions(${test_name} PRIVATE _CRT_SECURE_NO_WARNINGS)
        else()
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()

        add_custom_target(run_${test_name} ALL
            COMMAND ${test_name}
            DEPENDS ${test_name}
            COMMENT "Running ${test_name}.c"
            VERBATIM)
    endforeach()
endif()