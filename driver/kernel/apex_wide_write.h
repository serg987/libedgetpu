// Atomic 64-bit CSR writes through the kernel driver.
//
// Some PCIe hosts (e.g. Allwinner A527/T527) split every 64-bit CPU store to the PCIe window into two 32-bit
// writes. The Apex scalar-core/tile CSRs commit all 64 bits on any write and are corrupted by such a split. A kernel
// driver that knows about this advertises APEX_CAP_WIDE_MMIO_UNSAFE through APEX_IOCTL_GET_CAPS and offers
// APEX_IOCTL_REG_WRITE64, which performs one atomic 64-bit write. Drivers without these ioctls answer ENOTTY and the
// runtime keeps storing to the mmap'ed registers directly (the behavior of all earlier driver versions).
//
// Must stay in sync with src/apex.h of the gasket-driver fork.
#ifndef DARWINN_DRIVER_KERNEL_APEX_WIDE_WRITE_H_
#define DARWINN_DRIVER_KERNEL_APEX_WIDE_WRITE_H_

#if defined(__linux__)

#include <stdint.h>
#include <sys/ioctl.h>

namespace platforms {
namespace darwinn {
namespace driver {

constexpr unsigned kApexIoctlBase = 0x7F;

struct ApexRegWrite64 {
  uint64_t offset;  // BAR2 offset, 8-byte aligned.
  uint64_t value;
};

struct ApexCaps {
  uint32_t flags;
  uint32_t reserved;
};

constexpr uint32_t kApexCapRegWrite64 = 1u << 0;
constexpr uint32_t kApexCapWideMmioUnsafe = 1u << 1;

#define APEX_IOCTL_REG_WRITE64 _IOW(::platforms::darwinn::driver::kApexIoctlBase, 2, ApexRegWrite64)
#define APEX_IOCTL_GET_CAPS _IOR(::platforms::darwinn::driver::kApexIoctlBase, 3, ApexCaps)

// BAR2 windows with 64-bit-commit registers: tile CSRs, scalar-core CSRs, idle generator. The host-interface
// registers at 0x46000 and above (0x48000: user HIB) are 32-bit granular and safe to store directly.
inline bool IsWideCsrOffset(uint64_t offset) {
  return (offset >= 0x40000 && offset < 0x46000) ||
         (offset >= 0x4a000 && offset < 0x4b000);
}

}  // namespace driver
}  // namespace darwinn
}  // namespace platforms

#endif  // __linux__

#endif  // DARWINN_DRIVER_KERNEL_APEX_WIDE_WRITE_H_
