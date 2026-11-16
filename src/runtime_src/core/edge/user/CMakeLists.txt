# SPDX-License-Identifier: Apache-2.0
# Copyright (C) 2019-2022 Xilinx, Inc. All rights reserved.
# Copyright (C) 2025 Advanced Micro Devices, Inc. All rights reserved.

# In XRT_EDGE builds xrt_core is built from PCIe source files so that the PCIe
# singleton (pci::system, module_loader) is used.  The zocl shim is delivered
# as a separate loadable plugin (libxrt_driver_zocl.so) that registers via the
# PCIe driver manager at dlopen() time.

include_directories(
  ${DRM_INCLUDE_DIRS}
  ${CMAKE_BINARY_DIR} # include gen/version.h
  )

add_subdirectory(plugin/xdp)

if (DEFINED XRT_AIE_BUILD)
  file(GLOB XRT_CORE_EDGE_USER_AIE_FILES
    "aie/*.h"
    "aie/*.cpp"
    "aie/*.c"
    "aie/common_layer/*.h"
    "aie/common_layer/*.cpp"
  )

  set(CMAKE_CXX_FLAGS "-DXAIE_DEBUG ${CMAKE_CXX_FLAGS}")
  add_library(core_edge_user_aie_object OBJECT ${XRT_CORE_EDGE_USER_AIE_FILES})
endif()

set(CMAKE_CXX_FLAGS "-DXCLHAL_MAJOR_VER=2 ${CMAKE_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS "-DXCLHAL_MINOR_VER=1 ${CMAKE_CXX_FLAGS}")

set(AIE_BUILD_DEFINED "$<BOOL:DEFINED XRT_AIE_BUILD>")
set(AIE_TARGET_EXISTS "$<TARGET_EXISTS:core_edge_user_aie_object>")

# -----------------------------------------------------------------------
# xrt_core — built from PCIe sources so the PCIe singleton is in effect.
# Reference individual .cpp files by path; do NOT add_subdirectory(pcie)
# so that PCIe install rules are not activated.
# -----------------------------------------------------------------------
set(XRT_PCIE_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../pcie")

set(XRT_PCIE_CORE_FILES
  ${XRT_PCIE_CORE_DIR}/linux/system_linux.cpp
  ${XRT_PCIE_CORE_DIR}/linux/pcidrv.cpp
  ${XRT_PCIE_CORE_DIR}/linux/pcidev.cpp
  ${XRT_PCIE_CORE_DIR}/linux/device_linux.cpp
  ${XRT_PCIE_CORE_DIR}/common/device_pcie.cpp
  ${XRT_PCIE_CORE_DIR}/common/system_pcie.cpp
)

add_library(xrt_core SHARED ${XRT_PCIE_CORE_FILES}
  $<TARGET_OBJECTS:core_smi_alveo_objects>
  $<TARGET_OBJECTS:core_common_objects>
  $<TARGET_OBJECTS:core_edge_common_objects>
  )

set_target_properties(xrt_core PROPERTIES VERSION ${XRT_VERSION_STRING}
  SOVERSION ${XRT_SOVERSION})

target_link_libraries(xrt_core
  PRIVATE
  xrt_coreutil
  pthread
  rt
  dl
  uuid
  )

install(TARGETS xrt_core
  EXPORT xrt-targets
  LIBRARY DESTINATION ${XRT_INSTALL_LIB_DIR}
)

# -----------------------------------------------------------------------
# xrt_driver_zocl — loadable plugin; links against xrt_core at runtime.
# Registers drv_zocl with pci::register_driver() via static initializer.
# -----------------------------------------------------------------------
set(XRT_ZOCL_PLUGIN_FILES
  drv_zocl.cpp
  dev_zocl.cpp
  device_zocl.cpp
  plugin_zocl.cpp
  shim.cpp
  hwctx_object.cpp
  aie_sys_parser.cpp
  dev.cpp
)

add_library(xrt_driver_zocl SHARED ${XRT_ZOCL_PLUGIN_FILES}
  $<TARGET_OBJECTS:core_edgeuser_plugin_xdp_objects>
  $<$<AND:${AIE_BUILD_DEFINED},${AIE_TARGET_EXISTS}>:$<TARGET_OBJECTS:core_edge_user_aie_object>>
  )

set_target_properties(xrt_driver_zocl PROPERTIES VERSION ${XRT_VERSION_STRING}
  SOVERSION ${XRT_SOVERSION})

if (DEFINED XRT_AIE_BUILD)
  target_link_libraries(xrt_driver_zocl
    PRIVATE
    xrt_core
    xrt_coreutil
    pthread
    rt
    dl
    uuid
    xaiengine
    )
else()
  target_link_libraries(xrt_driver_zocl
    PRIVATE
    xrt_core
    xrt_coreutil
    pthread
    rt
    dl
    uuid
    )
endif()

if (DEFINED XRT_LIBDFX)
  cmake_policy(PUSH)
    cmake_policy(SET CMP0079 NEW)
    target_link_libraries(xrt_driver_zocl PRIVATE dfx)
    target_compile_definitions(xrt_driver_zocl PRIVATE XRT_ENABLE_LIBDFX)
  cmake_policy(POP)
endif()

install(TARGETS xrt_driver_zocl
  LIBRARY DESTINATION ${XRT_INSTALL_LIB_DIR}
)
