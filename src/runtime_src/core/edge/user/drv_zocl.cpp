// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2025 Advanced Micro Devices, Inc. All rights

#include "drv_zocl.h"
#include "dev_zocl.h"

#include <chrono>
#include <filesystem>
#include <regex>
#include <string>
#include <thread>

#ifdef __HWEM__

#include "core/common/message.h"

namespace xrt_core::edge {

namespace fs = std::filesystem;

void
drv_zocl::scan_devices(std::vector<std::shared_ptr<dev>>& dev_list)
{
  static const std::regex zocl_filter{"platform.*zyxclmm_drm-render"};
  static const std::string render_dir{"/dev/dri/"};
  static const std::string by_path{"/dev/dri/by-path/"};

  // hw_emu: wait up to 60 s for the render node symlink to appear
  const std::string render_dev_sym{by_path + "platform-zyxclmm_drm-render"};
  for (int attempt = 0; attempt < 60; ++attempt) {
    std::error_code ec;
    if (fs::exists(render_dev_sym, ec))
      break;
    xrt_core::message::send(xrt_core::message::severity_level::debug, "XRT",
      render_dev_sym + " is not created yet, 0 devices");
    if (attempt + 1 < 60)
      std::this_thread::sleep_for(std::chrono::seconds(1));
  }

  if (!fs::exists(by_path))
    return;

  for (const auto& entry : fs::directory_iterator(by_path)) {
    if (!std::regex_match(entry.path().filename().string(), zocl_filter))
      continue;
    auto target = fs::read_symlink(entry.path()).filename().string();
    dev_list.push_back(create_edev(render_dir + target));
    break;
  }
}

std::shared_ptr<dev>
drv_zocl::create_edev(const std::string& sysfs) const
{
  return std::make_shared<dev_zocl>(sysfs);
}

} // namespace xrt_core::edge

#else  // !__HWEM__

#include <cstring>
#include <fcntl.h>
#include <memory>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>
#include <drm/drm.h>

namespace xrt_core::edge {

namespace fs = std::filesystem;

static constexpr size_t version_name_len{128};
static constexpr size_t version_desc_len{512};
static constexpr size_t version_date_len{128};

void
drv_zocl::
scan_devices(std::vector<std::shared_ptr<xrt_core::pci::dev>>& ready_list,
             std::vector<std::shared_ptr<xrt_core::pci::dev>>& nonready_list) const
{
  static const std::regex zocl_filter{"platform.*zyxclmm_drm-render"};
  static const std::string render_dir{"/dev/dri/"};
  static const std::string by_path{"/dev/dri/by-path/"};

  if (!fs::exists(by_path))
    return;

  for (const auto& entry : fs::directory_iterator(by_path)) {
    if (!std::regex_match(entry.path().filename().string(), zocl_filter))
      continue;

    auto target = fs::read_symlink(entry.path()).filename().string();
    std::string render_node = render_dir + target;

    if (!fs::exists(render_node))
      break;

    // Validate this is a zocl device via DRM_IOCTL_VERSION
    auto file_d = open(render_node.c_str(), O_RDWR);  // NOLINT
    auto fd_close = [](int* fd) { if (fd && *fd >= 0) ::close(*fd); };
    auto fd = std::unique_ptr<int, decltype(fd_close)>(&file_d, fd_close);
    if (*fd < 0)
      break;

    std::vector<char> name(version_name_len, 0);
    std::vector<char> desc(version_desc_len, 0);
    std::vector<char> date(version_date_len, 0);
    drm_version version{};
    std::memset(&version, 0, sizeof(version));
    version.name = name.data();
    version.name_len = version_name_len;
    version.desc = desc.data();
    version.desc_len = version_desc_len;
    version.date = date.data();
    version.date_len = version_date_len;

    if (ioctl(*fd, DRM_IOCTL_VERSION, &version) != 0)  // NOLINT
      break;

    static const std::string ver_name{"zocl"};
    if (std::strncmp(version.name, ver_name.c_str(), ver_name.length()) != 0)
      break;

    try {
      auto dev = create_pcidev(render_node);
      if (!dev)
        break;
      // Align m_func with list position so str2index("N") and
      // bdf2index("0000:00:00.N") both return the correct device index.
      dev->m_func = static_cast<uint16_t>(ready_list.size());
      if (dev->m_is_ready)
        ready_list.push_back(std::move(dev));
      else
        nonready_list.push_back(std::move(dev));
    }
    catch (const std::exception&) {}
    break;  // only one zocl device per system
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
