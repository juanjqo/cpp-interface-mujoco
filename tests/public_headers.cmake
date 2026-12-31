# The plugins are loaded by any version with the same first two numbers as the one that they were built with (see
# src/PluginFile.cpp). So, the public headers, without their comments, can only change if one of those numbers does.
#
#   cmake -P tests/public_headers.cmake               checks it, as the test public_headers
#   cmake -D UPDATE=ON -P tests/public_headers.cmake  writes the headers of a new version in public_headers.txt

cmake_minimum_required(VERSION 3.22)
set(ROOT ${CMAKE_CURRENT_LIST_DIR}/..)
set(FILE ${CMAKE_CURRENT_LIST_DIR}/public_headers.txt)

file(READ ${ROOT}/CMakeLists.txt project)
if(NOT project MATCHES "VERSION ([0-9]+\\.[0-9]+)\\.[0-9]+")
    message(FATAL_ERROR "The version is not in CMakeLists.txt")
endif()
set(version ${CMAKE_MATCH_1})

file(GLOB_RECURSE headers RELATIVE ${ROOT}/include ${ROOT}/include/*.h)
list(SORT headers)
set(now "${version}\n")
foreach(header IN LISTS headers)
    file(READ ${ROOT}/include/${header} code)
    string(REGEX REPLACE "/\\*([^*]|\\*+[^*/])*\\*+/" "" code "${code}")
    string(REGEX REPLACE "//[^\n]*" "" code "${code}")
    string(REGEX REPLACE "[ \t\r\n]+" "" code "${code}")
    string(SHA256 hash "${code}")
    string(APPEND now "${hash} ${header}\n")
endforeach()

if(UPDATE)
    file(WRITE ${FILE} "${now}")
    return()
endif()
file(READ ${FILE} before)
string(REPLACE "\r" "" before "${before}")
if(now STREQUAL before)
    return()
endif()
set(how "run: cmake -D UPDATE=ON -P tests/public_headers.cmake")
if(before MATCHES "^${version}\n")
    message(FATAL_ERROR "The public headers are not those of ${version}, so the plugins that were built with it could fail. Raise the "
                        "second number of the version in CMakeLists.txt, and ${how}")
endif()
message(FATAL_ERROR "tests/public_headers.txt is of another version. To write the headers of ${version}, ${how}")
