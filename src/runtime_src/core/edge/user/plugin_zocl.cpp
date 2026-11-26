// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2025 Advanced Micro Devices, Inc. All rights reserved.
//
// Plugin registration entry point.  This translation unit is compiled only
// into libxrt_driver_zocl.so.  The static initializer runs at dlopen() time
// and registers drv_zocl with the PCIe driver manager so that scan_devices()
// discovers zocl platform devices.

#ifndef __HWEM__

#include "drv_zocl.h"
#include "core/pcie/linux/system_linux.h"

#include <cstdlib>
#include <cstring>

namespace {
struct PluginInit {
  PluginInit()
  {
    // Skip registration when running under an emulation shim (libxrt_hwemu.so /
    // libxrt_swemu.so).  In emulation the shim is loaded first via shim_loader
    // with RTLD_GLOBAL and owns all device management; the zocl plugin should
    // not interfere.  This mirrors the PCIe convention where the shim selected
    // by shim_name() is authoritative and plugins are no-ops in that context.
    const char* mode = std::getenv("XCL_EMULATION_MODE");
    if (mode && (std::strcmp(mode, "hw_emu") == 0 || std::strcmp(mode, "sw_emu") == 0))
      return;
    xrt_core::pci::register_driver(std::make_shared<xrt_core::edge::drv_zocl>());
  }
} plugin_init;
} // namespace

#endif  // !__HWEM__
