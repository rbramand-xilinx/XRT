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
  // zocl is a platform device — not enumerable via /sys/bus/platform/drivers/zocl.
  // Discover it the same way the original edge scan_devices did: let dev_zocl
  // find the render node via /dev/dri/by-path/ in its constructor.
  // Set m_func = list position so str2index("N") and bdf2index("0000:00:00.N") agree.
  try {
    auto dev = create_pcidev("");
    if (!dev)
      return;
    dev->m_func = static_cast<uint16_t>(ready_list.size());
    if (dev->m_is_ready)
      ready_list.push_back(std::move(dev));
    else
      nonready_list.push_back(std::move(dev));
  }
  catch (const std::exception&) {
    // Device not present or render node not found — nothing to add.
  }
}

std::shared_ptr<xrt_core::pci::dev>
drv_zocl::
create_pcidev(const std::string& sysfs) const
{
  return std::make_shared<dev_zocl>(shared_from_this(), sysfs);
}

} //namespace xrt_core::edge

#endif  // !__HWEM__
