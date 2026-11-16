// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2025 Advanced Micro Devices, Inc. All rights

#ifndef DRV_ZOCL_H_
#define DRV_ZOCL_H_

#include <memory>
#include <string>
#include <vector>
#include "core/pcie/linux/pcidrv.h"

namespace xrt_core::edge {

class drv_zocl : public xrt_core::pci::drv
{
public:
  std::string name() const override { return "zocl"; }
  bool is_user() const override { return true; }
  std::string dev_node_prefix() const override { return "renderD"; }
  std::string dev_node_dir() const override { return "dri"; }
  std::string sysfs_dev_node_dir() const override { return "drm"; }

  std::shared_ptr<xrt_core::pci::dev>
  create_pcidev(const std::string& sysfs) const override;
};

} //namespace xrt_core::edge
#endif
