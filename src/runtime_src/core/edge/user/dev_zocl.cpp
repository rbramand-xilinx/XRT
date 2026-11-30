// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2025 Advanced Micro Devices, Inc. All rights

#include "dev_zocl.h"

#ifdef __HWEM__
// Stub implementations used by xrt_hwemu.  hw_emu does not use the real zocl
// PCIe plugin path, so device discovery is intentionally left empty.
namespace xrt_core::edge {

dev_zocl::dev_zocl(const std::string& root) : dev(root) {}
dev_zocl::~dev_zocl() = default;

device::handle_type
dev_zocl::create_shim(device::id_type /*id*/) const
{
  return nullptr;
}

std::shared_ptr<xrt_core::device>
dev_zocl::create_device(device::handle_type /*handle*/, device::id_type /*id*/) const
{
  return nullptr;
}

} // namespace xrt_core::edge

#else  // !__HWEM__

#include "drv_zocl.h"
#include "device_zocl.h"
#include "shim.h"
#include "plugin/xdp/aie_status.h"
#include "core/common/message.h"

#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <memory>
#include <regex>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <drm/drm.h>

namespace xrt_core::edge {

namespace fs = std::filesystem;

static constexpr size_t version_name_len{128};
static constexpr size_t version_desc_len{512};
static constexpr size_t version_date_len{128};

// Scan /dev/dri/by-path/ for the zocl render node symlink.
// Returns the render device filename (e.g. "renderD128").
static std::string
find_zocl_render_node()
{
  static const std::regex zocl_filter{"platform.*zyxclmm_drm-render"};
  static const std::string render_dir{"/dev/dri/"};
  static const std::string by_path{"/dev/dri/by-path/"};

#ifdef __HWEM__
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
#endif

  if (!fs::exists(by_path))
    throw std::runtime_error("Device search path: " + by_path + " doesn't exist");

  for (const auto& entry : fs::directory_iterator(by_path)) {
    if (!std::regex_match(entry.path().filename().string(), zocl_filter))
      continue;
    auto target = fs::read_symlink(entry.path()).filename().string();
    return render_dir + target;
  }
  throw std::runtime_error("Device node symlink cannot be found in " + by_path);
}

dev_zocl::dev_zocl(std::shared_ptr<const xrt_core::pci::drv> drv,
                   const std::string& sysfs)
  : xrt_core::pci::dev(drv, sysfs)
{
  // Discover the DRM render node and validate via DRM_IOCTL_VERSION.
  m_drm_node = find_zocl_render_node();

  if (!fs::exists(m_drm_node))
    throw std::runtime_error(m_drm_node + " device node doesn't exist");

  auto file_d = open(m_drm_node.c_str(), O_RDWR);  // NOLINT
  auto fd_close = [](int* fd) { if (fd && *fd >= 0) ::close(*fd); };
  auto fd = std::unique_ptr<int, decltype(fd_close)>(&file_d, fd_close);
  if (*fd < 0)
    throw std::runtime_error("Failed to open device file " + m_drm_node);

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
    throw std::runtime_error("Failed to get DRM version for device file " + m_drm_node);

  static const std::string ver_name{"zocl"};
  if (std::strncmp(version.name, ver_name.c_str(), ver_name.length()) != 0)
    throw std::runtime_error("Driver DRM version check failed for device file " + m_drm_node);

  m_is_ready = true;

  // Synthetic BDF for a non-PCI device: domain/bus/dev all zero.
  // m_func is set to the device's list position by drv_zocl::scan_devices
  // so that str2index("N") and bdf2index("0000:00:00.N") agree.
  m_domain = 0;
  m_bus    = 0;
  m_dev    = 0;
  m_func   = 0;
}

dev_zocl::~dev_zocl()
{
  xdp::aie::sts::end_poll(nullptr);
}

std::string
dev_zocl::get_subdev_path(const std::string& /*subdev*/, uint32_t /*idx*/) const
{
  return m_drm_node;
}

device::handle_type
dev_zocl::create_shim(device::id_type id) const
{
  auto handle = new ZYNQ::shim(id,
    std::const_pointer_cast<xrt_core::edge::dev_zocl>(shared_from_this()));
  return static_cast<device::handle_type>(handle);
}

std::shared_ptr<xrt_core::device>
dev_zocl::create_device(device::handle_type handle, device::id_type id) const
{
  // deliberately not using std::make_shared (used with weak_ptr)
  return std::shared_ptr<xrt_core::device_zocl>(new xrt_core::device_zocl(handle, id));
}

} //namespace xrt_core::edge

#endif  // !__HWEM__
