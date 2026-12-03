// Copyright 2019 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "driver/kernel/kernel_registers.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <string>

#include "absl/strings/str_format.h"
#include "driver/kernel/apex_wide_write.h"
#include "driver/registers/registers.h"
#include "port/errors.h"
#include "port/integral_types.h"
#include "port/status.h"
#include "port/status_macros.h"
#include "port/statusor.h"
#include "port/std_mutex_lock.h"
#include "port/stringprintf.h"

namespace platforms {
namespace darwinn {
namespace driver {

KernelRegisters::KernelRegisters(const std::string& device_path,
                                 const std::vector<MmapRegion>& mmap_region,
                                 bool read_only)
    : device_path_(device_path), read_only_(read_only) {
  for (const auto& region : mmap_region) {
    mmap_region_.push_back({region.offset, region.size, nullptr});
  }
}

KernelRegisters::KernelRegisters(const std::string& device_path,
                                 uint64 mmap_offset, uint64 mmap_size,
                                 bool read_only)
    : KernelRegisters(device_path, {{mmap_offset, mmap_size}}, read_only) {}

KernelRegisters::~KernelRegisters() {
  Status status;
  if (fd_ != INVALID_FD_VALUE) {
    LOG(WARNING)
        << "Destroying KernelRegisters - Close() had not yet been called!";
    status = Close();
    if (!status.ok()) {
      LOG(ERROR) << status;
    }
  }
}

void KernelRegisters::UnmapAllRegions() {
  Status status;
  for (auto& region : mmap_region_) {
    if (region.registers != nullptr) {
      status = UnmapRegion(fd_, region);
      if (status.ok()) {
        LOG(ERROR) << status;
      }
      region.registers = nullptr;
    }
  }
}

Status KernelRegisters::Open() {
  StdMutexLock lock(&mutex_);
  if (fd_ != INVALID_FD_VALUE) {
    return FailedPreconditionError("Device already open.");
  }

  VLOG(1) << StringPrintf("Opening %s. read_only=%d", device_path_.c_str(),
                          read_only_);
  int mode = O_RDWR;
  if (read_only_) {
    mode = O_RDONLY;
  }

  fd_ = open(device_path_.c_str(), mode);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError(
        StringPrintf("Device open failed : %d (%s)", fd_, strerror(errno)));
  }

  for (auto& region : mmap_region_) {
    VLOG(1) << StringPrintf("mmap_offset=0x%016llx, mmap_size=%lld",
                            static_cast<long long>(region.offset),
                            static_cast<long long>(region.size));

    auto statusor = MapRegion(fd_, region, read_only_);
    if (!statusor.ok()) {
      close(fd_);
      fd_ = INVALID_FD_VALUE;
      return statusor.status();
    }
    region.registers = std::move(statusor.ValueOrDie());
    VLOG(3) << "Got map addr at 0x" << std::hex << region.registers;
  }

#if defined(__linux__)
  // Ask the kernel driver whether 64-bit CSR stores through the mmap are atomic on this host.
  // EDGETPU_WIDE_WRITE=mmio|ioctl overrides the answer (debugging); default is the driver's answer.
  wide_via_ioctl_ = false;
  if (!read_only_) {
    const char* force = getenv("EDGETPU_WIDE_WRITE");
    ApexCaps caps = {};
    bool have_caps = ioctl(fd_, APEX_IOCTL_GET_CAPS, &caps) == 0;
    const int caps_errno = have_caps ? 0 : errno;
    // ENOTTY: a driver without this ioctl, which is the case for every earlier version; keep writing through the
    // mapping as they always did. Any other failure (a sandbox denying the ioctl, say) leaves the host's behavior
    // unknown, and on a host that splits 64-bit stores the registers would be corrupted silently: refuse to open.
    if (!have_caps && caps_errno != ENOTTY &&
        (force == nullptr || strcmp(force, "mmio") != 0)) {
      for (auto& region : mmap_region_) {
        if (region.registers != nullptr) {
          Status unmap_status = UnmapRegion(fd_, region);
          if (!unmap_status.ok()) {
            LOG(ERROR) << unmap_status;
          }
          region.registers = nullptr;
        }
      }
      close(fd_);
      fd_ = INVALID_FD_VALUE;
      return InternalError(StringPrintf(
          "APEX_IOCTL_GET_CAPS failed: %s (set EDGETPU_WIDE_WRITE=mmio to skip the query)",
          strerror(caps_errno)));  // NOLINT
    }
    if (force != nullptr && strcmp(force, "ioctl") == 0) {
      wide_via_ioctl_ = have_caps && (caps.flags & kApexCapRegWrite64);
    } else if (force != nullptr && strcmp(force, "mmio") == 0) {
      wide_via_ioctl_ = false;
    } else {
      wide_via_ioctl_ = have_caps && (caps.flags & kApexCapWideMmioUnsafe);
    }
    VLOG(1) << "Atomic 64-bit CSR writes via ioctl: " << wide_via_ioctl_;
  }
#endif

  return Status();  // OK
}

Status KernelRegisters::Close() {
  StdMutexLock lock(&mutex_);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError("Device not open.");
  }

  for (auto& region : mmap_region_) {
    if (region.registers != nullptr) {
      VLOG(1) << StringPrintf(
          "Closing %s. mmap_offset=0x%016llx, mmap_size=%lld, read_only=%d",
          device_path_.c_str(),
          static_cast<long long>(region.offset),  // NOLINT(runtime/int)
          static_cast<long long>(region.size),    // NOLINT(runtime/int)
          read_only_);
      Status status = UnmapRegion(fd_, region);
      if (!status.ok()) {
        LOG(ERROR) << status;
      }
      region.registers = nullptr;
    }
  }

  close(fd_);
  fd_ = INVALID_FD_VALUE;

  return Status();  // OK
}

StatusOr<uint8*> KernelRegisters::LockAndGetMappedOffset(uint64 offset,
                                                         int alignment) const {
  StdMutexLock lock(&mutex_);
  return GetMappedOffset(offset, alignment);
}

inline StatusOr<uint8*> KernelRegisters::GetMappedOffset(uint64 offset,
                                                         int alignment) const {
  const size_t end_of_region = offset + alignment;

  if (end_of_region < offset) {
    return OutOfRangeError(
        StringPrintf("Offset (0x%016llx) + size_bytes is larger than 64-bit",
                     static_cast<long long>(offset)));
  }

  for (const auto& region : mmap_region_) {
    if ((offset >= region.offset) &&
        ((end_of_region - region.offset) <= region.size)) {
      if (region.registers != nullptr) {
        return reinterpret_cast<uint8*>(region.registers) + offset -
               region.offset;
      } else {
        return InternalError("Region not mapped yet");
      }
    }
  }

  return OutOfRangeError(absl::StrFormat(
      "Offset (0x%016llx) is not covered by any region", offset));
}

Status KernelRegisters::Write(uint64 offset, uint64 value) {
  StdMutexLock lock(&mutex_);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError("Device not open.");
  }
  if (read_only_) {
    return FailedPreconditionError("Read only, cannot write.");
  }
  if (offset % sizeof(uint64) != 0) {
    return FailedPreconditionError(StringPrintf(
        "Offset (0x%016llx) not aligned to 8B",
        static_cast<unsigned long long>(offset)));  // NOLINT(runtime/int)
  }

  ASSIGN_OR_RETURN(auto mmap_register, GetMappedOffset(offset, sizeof(uint64)));
#if defined(__linux__)
  if (wide_via_ioctl_ && IsWideCsrOffset(offset)) {
    ApexRegWrite64 w{offset, value};
    if (ioctl(fd_, APEX_IOCTL_REG_WRITE64, &w) != 0) {
      return InternalError(StringPrintf(
          "APEX_IOCTL_REG_WRITE64 failed at 0x%llx: %s",
          static_cast<unsigned long long>(offset), strerror(errno)));  // NOLINT
    }
    return Status();  // OK
  }
#endif
  *reinterpret_cast<uint64*>(mmap_register) = value;
  VLOG(5) << StringPrintf(
      "Write: offset = 0x%016llx, value = 0x%016llx",
      static_cast<unsigned long long>(offset),  // NOLINT(runtime/int)
      static_cast<unsigned long long>(value));  // NOLINT(runtime/int)

  return Status();  // OK
}

StatusOr<uint64> KernelRegisters::Read(uint64 offset) {
  StdMutexLock lock(&mutex_);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError("Device not open.");
  }
  if (offset % sizeof(uint64) != 0) {
    return FailedPreconditionError(StringPrintf(
        "Offset (0x%016llx) not aligned to 8B",
        static_cast<unsigned long long>(offset)));  // NOLINT(runtime/int)
  }

  ASSIGN_OR_RETURN(auto mmap_register, GetMappedOffset(offset, sizeof(uint64)));
  uint64 value = *reinterpret_cast<uint64*>(mmap_register);
  VLOG(5) << StringPrintf(
      "Read: offset = 0x%016llx, value: = 0x%016llx",
      static_cast<unsigned long long>(offset),  // NOLINT(runtime/int)
      static_cast<unsigned long long>(value));  // NOLINT(runtime/int)

  return value;
}

Status KernelRegisters::Write32(uint64 offset, uint32 value) {
  StdMutexLock lock(&mutex_);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError("Device not open.");
  }
  if (read_only_) {
    return FailedPreconditionError("Read only, cannot write.");
  }
  if (offset % sizeof(uint32) != 0) {
    return FailedPreconditionError(StringPrintf(
        "Offset (0x%016llx) not aligned to 4B",
        static_cast<unsigned long long>(offset)));  // NOLINT(runtime/int)
  }

  ASSIGN_OR_RETURN(auto mmap_register, GetMappedOffset(offset, sizeof(uint32)));
  *reinterpret_cast<uint32*>(mmap_register) = value;
  VLOG(5) << StringPrintf(
      "Write: offset = 0x%016llx, value = 0x%08x",
      static_cast<unsigned long long>(offset),  // NOLINT(runtime/int)
      value);

  return Status();  // OK
}

StatusOr<uint32> KernelRegisters::Read32(uint64 offset) {
  StdMutexLock lock(&mutex_);
  if (fd_ == INVALID_FD_VALUE) {
    return FailedPreconditionError("Device not open.");
  }
  if (offset % sizeof(uint32) != 0) {
    return FailedPreconditionError(StringPrintf(
        "Offset (0x%016llx) not aligned to 8B",
        static_cast<unsigned long long>(offset)));  // NOLINT(runtime/int)
  }

  ASSIGN_OR_RETURN(auto mmap_register, GetMappedOffset(offset, sizeof(uint32)));
  uint32 value = *reinterpret_cast<uint32*>(mmap_register);
  VLOG(5) << StringPrintf(
      "Read: offset = 0x%016llx, value: = 0x%08x",
      static_cast<unsigned long long>(offset),  // NOLINT(runtime/int)
      value);

  return value;
}

}  // namespace driver
}  // namespace darwinn
}  // namespace platforms
