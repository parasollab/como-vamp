# CoMotion modification notice:
# This file was changed by Parasol Lab at the University of Illinois
# Urbana-Champaign in 2026 to prefer a vendored CPM.cmake file and support
# offline/bundled CoMotion builds.

set(_VAMP_CPM_SOURCE_FILE "${CMAKE_CURRENT_LIST_DIR}/CPM.cmake")
set(_VAMP_CPM_FILE "${_VAMP_CPM_SOURCE_FILE}")

if(NOT EXISTS "${_VAMP_CPM_FILE}")
  set(_VAMP_CPM_FILE "${CMAKE_CURRENT_BINARY_DIR}/cmake/CPM.cmake")
endif()

if(NOT COMMAND CPMAddPackage)
  foreach(_VAMP_CPM_CACHE_VAR
      CPM_DIRECTORY
      CPM_DRY_RUN
      CPM_FILE
      CPM_INDENT
      CPM_MODULE_PATH
      CPM_PACKAGES
      CPM_PACKAGE_LOCK_FILE
      CPM_VERSION)
    unset(${_VAMP_CPM_CACHE_VAR} CACHE)
    unset(${_VAMP_CPM_CACHE_VAR})
  endforeach()
endif()

if(NOT EXISTS "${_VAMP_CPM_FILE}")
  file(
    DOWNLOAD
    https://github.com/cpm-cmake/CPM.cmake/releases/download/v0.40.1/CPM.cmake
    "${_VAMP_CPM_FILE}"
    EXPECTED_HASH SHA256=117cbf2711572f113bab262933eb5187b08cfc06dce0714a1ee94f2183ddc3ec
    STATUS _VAMP_CPM_DOWNLOAD_STATUS
  )
  list(GET _VAMP_CPM_DOWNLOAD_STATUS 0 _VAMP_CPM_DOWNLOAD_CODE)
  list(GET _VAMP_CPM_DOWNLOAD_STATUS 1 _VAMP_CPM_DOWNLOAD_MESSAGE)
  if(NOT _VAMP_CPM_DOWNLOAD_CODE EQUAL 0)
    message(FATAL_ERROR
      "Failed to download CPM.cmake for VAMP: ${_VAMP_CPM_DOWNLOAD_MESSAGE}")
  endif()
endif()

set(CPM_USE_LOCAL_PACKAGES ON)
include("${_VAMP_CPM_FILE}")
