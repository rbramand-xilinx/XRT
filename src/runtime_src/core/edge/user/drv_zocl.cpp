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

void
drv_zocl::
scan_devices(std::vector<std::shared_ptr<xrt_core::pci::dev>>& ready_list,
             std::vector<std::shared_ptr<xrt_core::pci::dev>>& nonready_list) const
{
  const auto ready_start = ready_list.size();
  pci::drv::scan_devices(ready_list, nonready_list);
  // Align m_func with device list position so the edge-device branch in
  // str2index (which returns std::get<3>(bdf) == m_func) returns the
  // correct index regardless of how many devices precede us in the list.
  for (auto i = ready_start; i < ready_list.size(); ++i)
    ready_list[i]->m_func = static_cast<uint16_t>(i);
}

std::shared_ptr<xrt_core::pci::dev>
drv_zocl::
create_pcidev(const std::string& sysfs) const
{
  return std::make_shared<dev_zocl>(shared_from_this(), sysfs);
}

} //namespace xrt_core::edge

#endif  // !__HWEM__
