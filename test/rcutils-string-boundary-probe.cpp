// Copyright (c) 2026, The Robot Web Tools Contributors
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

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

#include <rcutils/allocator.h>
#include <rcutils/strdup.h>

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

int main(int argc, char** argv) {
  if (argc != 2 ||
      (strcmp(argv[1], "bounded") != 0 && strcmp(argv[1], "unbounded") != 0)) {
    fprintf(stderr, "Usage: rcutils-string-probe bounded|unbounded\n");
    return EXIT_FAILURE;
  }
  const bool bounded = strcmp(argv[1], "bounded") == 0;
  size_t page_size;
  void* allocation;
#ifdef _WIN32
  SYSTEM_INFO system = {};
  GetSystemInfo(&system);
  page_size = system.dwPageSize;
  allocation = VirtualAlloc(nullptr, page_size * 2, MEM_RESERVE | MEM_COMMIT,
                            PAGE_READWRITE);
  if (!allocation) {
    fprintf(stderr, "VirtualAlloc failed: %" PRIu32 "\n",
            static_cast<uint32_t>(GetLastError()));
    return EXIT_FAILURE;
  }
  DWORD previous;
  if (!VirtualProtect(static_cast<char*>(allocation) + page_size, page_size,
                      PAGE_NOACCESS, &previous)) {
    fprintf(stderr, "VirtualProtect failed: %" PRIu32 "\n",
            static_cast<uint32_t>(GetLastError()));
    VirtualFree(allocation, 0, MEM_RELEASE);
    return EXIT_FAILURE;
  }
  HMODULE runtime = GetModuleHandleA("VCRUNTIME140.dll");
  if (runtime) {
    for (const char* name : {"memchr", "memcpy"}) {
      FARPROC symbol = GetProcAddress(runtime, name);
      if (symbol) {
        const auto offset = reinterpret_cast<uintptr_t>(symbol) -
                            reinterpret_cast<uintptr_t>(runtime);
        printf("[rcutils-probe] %s offset=0x%" PRIxPTR "\n", name, offset);
      } else {
        printf("[rcutils-probe] %s unavailable\n", name);
      }
    }
  } else {
    printf("[rcutils-probe] VCRUNTIME140.dll unavailable\n");
  }
#else
  const auto size = sysconf(_SC_PAGESIZE);
  if (size <= 0) {
    perror("sysconf");
    return EXIT_FAILURE;
  }
  page_size = static_cast<size_t>(size);
  allocation = mmap(nullptr, page_size * 2, PROT_READ | PROT_WRITE,
                    MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (allocation == MAP_FAILED) {
    perror("mmap");
    return EXIT_FAILURE;
  }
  if (mprotect(static_cast<char*>(allocation) + page_size, page_size,
               PROT_NONE) != 0) {
    perror("mprotect");
    munmap(allocation, page_size * 2);
    return EXIT_FAILURE;
  }
#endif

  const rcutils_allocator_t allocator = rcutils_get_default_allocator();
  bool passed = true;
  for (const bool guarded : {false, true}) {
    if (!passed) break;
    for (const size_t length :
         {size_t{0}, size_t{1}, size_t{3}, size_t{31}, size_t{32}, size_t{63},
          size_t{64}, size_t{407}}) {
      char sample[512] = {};
      memset(sample, '7', length);
      char* value = sample;
      if (guarded) {
        value = static_cast<char*>(allocation) + page_size - length - 1;
        memcpy(value, sample, length + 1);
      }
      printf("[rcutils-probe] mode=%s storage=%s length=%zu\n", argv[1],
             guarded ? "guarded" : "ordinary", length);
      fflush(stdout);
      char* copy = bounded ? rcutils_strndup(value, length, allocator)
                           : rcutils_strdup(value, allocator);
      if (!copy) {
        fprintf(stderr, "[rcutils-probe] copy returned null\n");
        passed = false;
        break;
      }
      passed = memcmp(copy, sample, length + 1) == 0;
      allocator.deallocate(copy, allocator.state);
      if (!passed) {
        fprintf(stderr, "[rcutils-probe] copied string differs\n");
        break;
      }
    }
  }
#ifdef _WIN32
  if (!VirtualFree(allocation, 0, MEM_RELEASE)) {
    fprintf(stderr, "VirtualFree failed: %" PRIu32 "\n",
            static_cast<uint32_t>(GetLastError()));
    return EXIT_FAILURE;
  }
#else
  if (munmap(allocation, page_size * 2) != 0) {
    perror("munmap");
    return EXIT_FAILURE;
  }
#endif
  return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}
