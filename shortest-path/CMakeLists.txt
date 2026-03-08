cmake_minimum_required(VERSION 3.10)
project(main)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Boost settings
set(BOOST_ROOT "D:/boost_1_86_0")
set(BOOST_INCLUDEDIR "D:/boost_1_86_0")
set(BOOST_LIBRARYDIR "D:/boost_1_86_0/stage/lib")
set(Boost_NO_BOOST_CMAKE ON)
set(Boost_USE_STATIC_LIBS ON)
set(Boost_DEBUG ON)

# Find Boost
find_package(Boost REQUIRED)
if(Boost_FOUND)
    include_directories(${Boost_INCLUDE_DIRS})
    link_directories(${Boost_LIBRARY_DIRS})
else()
    message(FATAL_ERROR "Boost not found. Check BOOST_ROOT, BOOST_INCLUDEDIR, and BOOST_LIBRARYDIR.")
endif()

# TBB settings
set(TBB_DIR "C:/Program Files (x86)/Intel/oneAPI/tbb/2022.0/lib/cmake/tbb")
find_package(TBB REQUIRED)

# Protozero settings
set(PROTOZERO_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/protozero/include")
include_directories(${PROTOZERO_INCLUDE_DIR})

# Find and include Expat
find_package(EXPAT REQUIRED)
if(EXPAT_FOUND)
    include_directories(${EXPAT_INCLUDE_DIRS})
endif()

# Find and include Zlib
find_package(ZLIB REQUIRED)
if(ZLIB_FOUND)
    include_directories(${ZLIB_INCLUDE_DIRS})
endif()

# Find and include OpenMP
find_package(OpenMP REQUIRED)
if(OpenMP_CXX_FOUND)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

# Find and include BZip2
find_package(BZip2 REQUIRED)
if(BZIP2_FOUND)
    include_directories(${BZIP2_INCLUDE_DIRS})
endif()

# Find libosmium
set(LIBOSMIUM_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/libosmium/include")
find_path(LIBOSMIUM_INCLUDE_DIR osmium/version.hpp HINTS ${LIBOSMIUM_INCLUDE_DIR})
if(NOT LIBOSMIUM_INCLUDE_DIR)
    message(FATAL_ERROR "libosmium not found. Please set LIBOSMIUM_INCLUDE_DIR to the directory containing osmium/version.hpp.")
endif()
include_directories(${LIBOSMIUM_INCLUDE_DIR})

# Add executable
add_executable(main main.cpp)

# Link libraries
target_link_libraries(main
        "${BOOST_LIBRARYDIR}/libboost_system-vc143-mt-x64-1_86.lib"
        "${BOOST_LIBRARYDIR}/libboost_filesystem-vc143-mt-x64-1_86.lib"
        "${BOOST_LIBRARYDIR}/libboost_thread-vc143-mt-x64-1_86.lib"
        ${EXPAT_LIBRARIES}
        ${ZLIB_LIBRARIES}
        ${BZIP2_LIBRARIES}
        OpenMP::OpenMP_CXX
        TBB::tbb
        )

# Add definitions for libosmium (PBF and XML support)
target_compile_definitions(main PRIVATE OSMIUM_WITH_PBF_INPUT=1 OSMIUM_WITH_XML_INPUT=1)
