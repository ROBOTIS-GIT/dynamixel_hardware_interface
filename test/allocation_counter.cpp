// Copyright 2026 ROBOTIS CO., LTD.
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
//
// Authors: Wonho Yun, Woojin Wie

#include "allocation_counter.hpp"

#include <cstdlib>
#include <memory>
#include <new>

namespace
{
using Allocation = std::unique_ptr<void, decltype(&std::free)>;

void recordAllocation()
{
  using dynamixel_hardware_interface::test::allocation_count;
  using dynamixel_hardware_interface::test::count_allocations;
  if (count_allocations) {++allocation_count;}
}
}  // namespace

[[gnu::noinline]] void * operator new(std::size_t size)
{
  recordAllocation();
  Allocation block(std::malloc(size ? size : 1), &std::free);
  if (!block) {throw std::bad_alloc();}
  return block.release();
}

[[gnu::noinline]] void * operator new[](std::size_t size)
{
  return ::operator new(size);
}

[[gnu::noinline]] void * operator new(std::size_t size, std::align_val_t alignment)
{
  recordAllocation();
  void * memory = nullptr;
  if (posix_memalign(&memory, static_cast<std::size_t>(alignment), size ? size : 1) != 0) {
    throw std::bad_alloc();
  }
  return memory;
}

[[gnu::noinline]] void * operator new[](std::size_t size, std::align_val_t alignment)
{
  return ::operator new(size, alignment);
}

[[gnu::noinline]] void operator delete(void * memory) noexcept
{
  Allocation block(memory, &std::free);
}

void operator delete[](void * memory) noexcept {::operator delete(memory);}
void operator delete(void * memory, std::size_t) noexcept {::operator delete(memory);}
void operator delete[](void * memory, std::size_t) noexcept {::operator delete(memory);}

void operator delete(void * memory, std::align_val_t) noexcept
{
  ::operator delete(memory);
}

void operator delete[](void * memory, std::align_val_t) noexcept
{
  ::operator delete(memory);
}

void operator delete(void * memory, std::size_t, std::align_val_t) noexcept
{
  ::operator delete(memory);
}

void operator delete[](void * memory, std::size_t, std::align_val_t) noexcept
{
  ::operator delete(memory);
}
