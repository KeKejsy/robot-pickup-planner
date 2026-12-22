# Stages executables, data/, assets/, and required MinGW/SFML runtime DLLs into dist/
cmake_minimum_required(VERSION 3.20)
if(POLICY CMP0207)
    cmake_policy(SET CMP0207 NEW)
endif()

file(MAKE_DIRECTORY "${DIST_DIR}")

set(EXECUTABLES "${CLI_EXE}")
if(GUI_EXE)
    list(APPEND EXECUTABLES "${GUI_EXE}")
endif()

foreach(EXE IN LISTS EXECUTABLES)
    file(COPY "${EXE}" DESTINATION "${DIST_DIR}")
endforeach()

if(WIN32)
    get_filename_component(MINGW_BIN_DIR "${CXX_COMPILER}" DIRECTORY)
    set(SEARCH_DIRS "${MINGW_BIN_DIR}")
    if(EXISTS "C:/msys64/ucrt64/bin" AND NOT MINGW_BIN_DIR STREQUAL "C:/msys64/ucrt64/bin")
        list(APPEND SEARCH_DIRS "C:/msys64/ucrt64/bin")
    endif()

    file(GET_RUNTIME_DEPENDENCIES
        EXECUTABLES ${EXECUTABLES}
        RESOLVED_DEPENDENCIES_VAR RESOLVED_DLLS
        UNRESOLVED_DEPENDENCIES_VAR UNRESOLVED_DLLS
        DIRECTORIES ${SEARCH_DIRS}
        PRE_EXCLUDE_REGEXES "^api-ms-.*" "^ext-ms-.*"
        POST_EXCLUDE_REGEXES ".*[\\\\/][Ww][Ii][Nn][Dd][Oo][Ww][Ss][\\\\/].*"
    )

    foreach(DLL IN LISTS RESOLVED_DLLS)
        file(COPY "${DLL}" DESTINATION "${DIST_DIR}")
    endforeach()

    if(UNRESOLVED_DLLS)
        message(WARNING "Unresolved non-system runtime dependencies: ${UNRESOLVED_DLLS}")
    endif()
endif()

if(EXISTS "${SOURCE_DIR}/data")
    file(COPY "${SOURCE_DIR}/data" DESTINATION "${DIST_DIR}")
endif()

if(EXISTS "${SOURCE_DIR}/assets")
    file(COPY "${SOURCE_DIR}/assets" DESTINATION "${DIST_DIR}")
endif()

message(STATUS "Staged bundle in ${DIST_DIR}")
