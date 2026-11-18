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

namespace {
struct PluginInit {
  PluginInit()
  {
    xrt_core::pci::register_driver(std::make_shared<xrt_core::edge::drv_zocl>());
  }
} plugin_init;
} // namespace

#endif  // !__HWEM__
