// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2025 Advanced Micro Devices, Inc. All rights

#include "drv_zocl.h"

#ifdef __HWEM__
// Stub implementations for hw_emu.  Device discovery is intentionally empty
// because zocl hardware is not available in hw_emu simulation.
#include "dev_zocl.h"

namespace xrt_core::edge {

void
drv_zocl::scan_devices(std::vector<std::shared_ptr<dev>>& /*dev_list*/)
{
}

std::shared_ptr<dev>
drv_zocl::create_edev(const std::string& /*sysfs*/) const
{
  return nullptr;
}

} // namespace xrt_core::edge

#else  // !__HWEM__

#include "dev_zocl.h"

namespace xrt_core::edge {

std::shared_ptr<xrt_core::pci::dev>
drv_zocl::
create_pcidev(const std::string& sysfs) const
{
  return std::make_shared<dev_zocl>(shared_from_this(), sysfs);
}

} //namespace xrt_core::edge

#endif  // !__HWEM__
