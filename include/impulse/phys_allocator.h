#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_allocator.h — Custom allocators for zero-heap physics (§8)            ║
// ║  IPhysAllocator interface + PhysArena, PhysPool, PhysSlab, PhysArray,       ║
// ║  PhysHashMap. No raw new/delete in engine code.                             ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_math_scalar.h>
#include <impulse/phys_types.h>

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <new>
#include <type_traits>
#include <utility>

namespace impulse {

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  IPhysAllocator — Base interface for all allocators                          ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class IPhysAllocator {
public:
    virtual ~IPhysAllocator() = default;

    /// Allocate `size` bytes with given alignment.
    [[nodiscard]] virtual void* allocate(usize size, usize alignment = 16) = 0;

    /// Free a previously allocated block.
    virtual void deallocate(void* ptr) = 0;

    /// Reallocate (for growable containers). Default: alloc + copy + free.
    [[nodiscard]] virtual void* reallocate(void* ptr, usize oldSize, usize newSize,
                                           usize alignment = 16) {
        void* newPtr = allocate(newSize, alignment);
        if (ptr && oldSize > 0) {
            std::memcpy(newPtr, ptr, phys_min(oldSize, newSize));
            deallocate(ptr);
        }
        return newPtr;
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysMallocAllocator — malloc-backed default for unit tests                  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class PhysMallocAllocator final : public IPhysAllocator {
public:
    [[nodiscard]] void* allocate(usize size, usize alignment = 16) override {
        // TRADEOFF: Using aligned_alloc on POSIX, _aligned_malloc on Windows.
        // This is the only place raw allocation calls are permitted (test/init path).
        void* ptr = nullptr;
#if defined(PHYS_OS_WINDOWS)
        ptr = _aligned_malloc(size, alignment);
#else
        // aligned_alloc requires size to be a multiple of alignment
        usize alignedSize = phys_align_up(size, alignment);
        ptr = std::aligned_alloc(alignment, alignedSize);
#endif
        PHYS_ASSERT(ptr != nullptr);
        return ptr;
    }

    void deallocate(void* ptr) override {
        if (!ptr) return;
#if defined(PHYS_OS_WINDOWS)
        _aligned_free(ptr);
#else
        std::free(ptr);
#endif
    }

    [[nodiscard]] void* reallocate(void* ptr, usize oldSize, usize newSize,
                                   usize alignment = 16) override {
        // Can't use realloc with aligned allocations, so fallback to alloc+copy+free
        void* newPtr = allocate(newSize, alignment);
        if (ptr && oldSize > 0) {
            std::memcpy(newPtr, ptr, phys_min(oldSize, newSize));
            deallocate(ptr);
        }
        return newPtr;
    }

    static PhysMallocAllocator& instance() {
        static PhysMallocAllocator inst;
        return inst;
    }
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysArena — Linear bump allocator, reset per-frame (§8)                    ║
// ║  ASAN-clean: no use-after-free within a frame.                              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class PhysArena final : public IPhysAllocator {
public:
    explicit PhysArena(usize capacity, IPhysAllocator& backing = PhysMallocAllocator::instance())
        : backing_(&backing), capacity_(capacity), offset_(0) {
        buffer_ = static_cast<u8*>(backing_->allocate(capacity_, 64));
    }

    ~PhysArena() override {
        if (buffer_) {
            backing_->deallocate(buffer_);
        }
    }

    // Non-copyable, movable
    PhysArena(const PhysArena&) = delete;
    PhysArena& operator=(const PhysArena&) = delete;
    PhysArena(PhysArena&& other) noexcept
        : backing_(other.backing_),
          buffer_(other.buffer_),
          capacity_(other.capacity_),
          offset_(other.offset_) {
        other.buffer_ = nullptr;
        other.capacity_ = 0;
        other.offset_ = 0;
    }

    [[nodiscard]] void* allocate(usize size, usize alignment = 16) override {
        usize aligned = phys_align_up(offset_, alignment);
        PHYS_ASSERT_MSG(aligned + size <= capacity_, "PhysArena: out of memory");
        void* ptr = buffer_ + aligned;
        offset_ = aligned + size;
        return ptr;
    }

    void deallocate(void* /*ptr*/) override {
        // Linear allocator: individual deallocation is a no-op.
        // Memory is reclaimed on reset().
    }

    /// Reset the arena for a new frame. O(1).
    void reset() { offset_ = 0; }

    /// Current usage in bytes.
    [[nodiscard]] usize used() const { return offset_; }

    /// Total capacity in bytes.
    [[nodiscard]] usize capacity() const { return capacity_; }

    /// Remaining bytes.
    [[nodiscard]] usize remaining() const { return capacity_ - offset_; }

private:
    IPhysAllocator* backing_;
    u8* buffer_;
    usize capacity_;
    usize offset_;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysPool<T> — Typed freelist pool allocator, O(1) alloc/free (§8)          ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

template <typename T>
class PhysPool {
public:
    explicit PhysPool(u32 maxElements,
                      IPhysAllocator& backing = PhysMallocAllocator::instance())
        : backing_(&backing), maxElements_(maxElements), freeCount_(maxElements) {
        static_assert(sizeof(T) >= sizeof(u32), "Pool element must be >= 4 bytes");

        usize dataSize = static_cast<usize>(maxElements) * sizeof(T);
        buffer_ = static_cast<T*>(backing_->allocate(dataSize, alignof(T)));

        // Build free list: each free slot stores the index of the next free slot
        freeList_ = static_cast<u32*>(
            backing_->allocate(static_cast<usize>(maxElements) * sizeof(u32), alignof(u32)));
        for (u32 i = 0; i < maxElements; ++i) {
            freeList_[i] = i + 1;
        }
    }

    ~PhysPool() {
        if (buffer_) backing_->deallocate(buffer_);
        if (freeList_) backing_->deallocate(freeList_);
    }

    PhysPool(const PhysPool&) = delete;
    PhysPool& operator=(const PhysPool&) = delete;

    /// Allocate one element, returns index.
    [[nodiscard]] u32 allocate() {
        PHYS_ASSERT_MSG(freeCount_ > 0, "PhysPool: exhausted");
        u32 idx = nextFree_;
        nextFree_ = freeList_[idx];
        --freeCount_;
        return idx;
    }

    /// Allocate and construct in-place.
    template <typename... Args>
    [[nodiscard]] u32 emplace(Args&&... args) {
        u32 idx = allocate();
        new (&buffer_[idx]) T(std::forward<Args>(args)...);
        return idx;
    }

    /// Free an element by index.
    void free(u32 index) {
        PHYS_ASSERT(index < maxElements_);
        buffer_[index].~T();
        freeList_[index] = nextFree_;
        nextFree_ = index;
        ++freeCount_;
    }

    /// Access element by index (no bounds check in release).
    [[nodiscard]] T& operator[](u32 index) {
        PHYS_ASSERT(index < maxElements_);
        return buffer_[index];
    }

    [[nodiscard]] const T& operator[](u32 index) const {
        PHYS_ASSERT(index < maxElements_);
        return buffer_[index];
    }

    [[nodiscard]] u32 freeCount() const { return freeCount_; }
    [[nodiscard]] u32 usedCount() const { return maxElements_ - freeCount_; }
    [[nodiscard]] u32 maxSize() const { return maxElements_; }

    [[nodiscard]] T* data() { return buffer_; }
    [[nodiscard]] const T* data() const { return buffer_; }

private:
    IPhysAllocator* backing_;
    T* buffer_ = nullptr;
    u32* freeList_ = nullptr;
    u32 maxElements_;
    u32 freeCount_;
    u32 nextFree_ = 0;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysSlab — Large block, thread-local sub-allocation (§8)                   ║
// ║  Cross-thread safe via thread-local slab ownership.                         ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class PhysSlab final : public IPhysAllocator {
public:
    /// Create a slab with the given block size and maximum number of blocks.
    explicit PhysSlab(usize blockSize, u32 maxBlocks,
                      IPhysAllocator& backing = PhysMallocAllocator::instance())
        : backing_(&backing),
          blockSize_(blockSize),
          maxBlocks_(maxBlocks),
          allocatedBlocks_(0) {
        usize totalSize = blockSize * maxBlocks;
        buffer_ = static_cast<u8*>(backing_->allocate(totalSize, 64));

        // Free list of block indices
        freeStack_ =
            static_cast<u32*>(backing_->allocate(maxBlocks * sizeof(u32), alignof(u32)));
        for (u32 i = 0; i < maxBlocks; ++i) {
            freeStack_[i] = maxBlocks - 1 - i;  // Stack: top = 0
        }
        freeTop_.store(static_cast<i32>(maxBlocks), std::memory_order_relaxed);
    }

    ~PhysSlab() override {
        if (buffer_) backing_->deallocate(buffer_);
        if (freeStack_) backing_->deallocate(freeStack_);
    }

    PhysSlab(const PhysSlab&) = delete;
    PhysSlab& operator=(const PhysSlab&) = delete;

    [[nodiscard]] void* allocate(usize size, usize /*alignment*/ = 16) override {
        PHYS_ASSERT_MSG(size <= blockSize_, "PhysSlab: request exceeds block size");

        i32 top = freeTop_.fetch_sub(1, std::memory_order_acquire);
        PHYS_ASSERT_MSG(top > 0, "PhysSlab: out of blocks");

        u32 blockIdx = freeStack_[static_cast<u32>(top - 1)];
        return buffer_ + static_cast<usize>(blockIdx) * blockSize_;
    }

    void deallocate(void* ptr) override {
        if (!ptr) return;

        auto offset = static_cast<usize>(static_cast<u8*>(ptr) - buffer_);
        u32 blockIdx = static_cast<u32>(offset / blockSize_);
        PHYS_ASSERT(blockIdx < maxBlocks_);

        i32 slot = freeTop_.fetch_add(1, std::memory_order_release);
        freeStack_[static_cast<u32>(slot)] = blockIdx;
    }

    [[nodiscard]] usize blockSize() const { return blockSize_; }
    [[nodiscard]] u32 maxBlocks() const { return maxBlocks_; }

private:
    IPhysAllocator* backing_;
    u8* buffer_ = nullptr;
    u32* freeStack_ = nullptr;
    usize blockSize_;
    u32 maxBlocks_;
    u32 allocatedBlocks_;
    std::atomic<i32> freeTop_{0};
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysArray<T> — Growable array, doubling strategy, 64B aligned (§8)         ║
// ║  Drop-in replacement for std::vector on the hot path.                       ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

template <typename T>
class PhysArray {
public:
    explicit PhysArray(IPhysAllocator& alloc = PhysMallocAllocator::instance())
        : alloc_(&alloc) {}

    explicit PhysArray(u32 initialCapacity,
                       IPhysAllocator& alloc = PhysMallocAllocator::instance())
        : alloc_(&alloc) {
        reserve(initialCapacity);
    }

    ~PhysArray() { destroy(); }

    // Move semantics
    PhysArray(PhysArray&& other) noexcept
        : alloc_(other.alloc_),
          data_(other.data_),
          size_(other.size_),
          capacity_(other.capacity_) {
        other.data_ = nullptr;
        other.size_ = 0;
        other.capacity_ = 0;
    }

    PhysArray& operator=(PhysArray&& other) noexcept {
        if (this != &other) {
            destroy();
            alloc_ = other.alloc_;
            data_ = other.data_;
            size_ = other.size_;
            capacity_ = other.capacity_;
            other.data_ = nullptr;
            other.size_ = 0;
            other.capacity_ = 0;
        }
        return *this;
    }

    // Copy
    PhysArray(const PhysArray& other) : alloc_(other.alloc_) {
        reserve(other.size_);
        for (u32 i = 0; i < other.size_; ++i) {
            new (&data_[i]) T(other.data_[i]);
        }
        size_ = other.size_;
    }

    PhysArray& operator=(const PhysArray& other) {
        if (this != &other) {
            clear();
            reserve(other.size_);
            for (u32 i = 0; i < other.size_; ++i) {
                new (&data_[i]) T(other.data_[i]);
            }
            size_ = other.size_;
        }
        return *this;
    }

    void reserve(u32 newCapacity) {
        if (newCapacity <= capacity_) return;

        usize oldBytes = static_cast<usize>(capacity_) * sizeof(T);
        usize newBytes = static_cast<usize>(newCapacity) * sizeof(T);

        T* newData = static_cast<T*>(alloc_->reallocate(data_, oldBytes, newBytes, 64));
        data_ = newData;
        capacity_ = newCapacity;
    }

    void resize(u32 newSize) {
        if (newSize > capacity_) {
            reserve(phys_max(newSize, capacity_ * 2));
        }
        // Default-construct new elements
        for (u32 i = size_; i < newSize; ++i) {
            new (&data_[i]) T();
        }
        // Destroy excess elements
        if constexpr (!std::is_trivially_destructible_v<T>) {
            for (u32 i = newSize; i < size_; ++i) {
                data_[i].~T();
            }
        }
        size_ = newSize;
    }

    void resize(u32 newSize, const T& value) {
        if (newSize > capacity_) {
            reserve(phys_max(newSize, capacity_ * 2));
        }
        for (u32 i = size_; i < newSize; ++i) {
            new (&data_[i]) T(value);
        }
        if constexpr (!std::is_trivially_destructible_v<T>) {
            for (u32 i = newSize; i < size_; ++i) {
                data_[i].~T();
            }
        }
        size_ = newSize;
    }

    template <typename... Args>
    T& emplaceBack(Args&&... args) {
        if (size_ == capacity_) {
            grow();
        }
        new (&data_[size_]) T(std::forward<Args>(args)...);
        return data_[size_++];
    }

    void pushBack(const T& value) { emplaceBack(value); }
    void pushBack(T&& value) { emplaceBack(std::move(value)); }

    void popBack() {
        PHYS_ASSERT(size_ > 0);
        --size_;
        if constexpr (!std::is_trivially_destructible_v<T>) {
            data_[size_].~T();
        }
    }

    /// Remove element at index by swapping with last element. O(1).
    void swapRemove(u32 index) {
        PHYS_ASSERT(index < size_);
        if (index < size_ - 1) {
            data_[index] = std::move(data_[size_ - 1]);
        }
        popBack();
    }

    void clear() {
        if constexpr (!std::is_trivially_destructible_v<T>) {
            for (u32 i = 0; i < size_; ++i) {
                data_[i].~T();
            }
        }
        size_ = 0;
    }

    [[nodiscard]] T& operator[](u32 i) {
        PHYS_ASSERT(i < size_);
        return data_[i];
    }
    [[nodiscard]] const T& operator[](u32 i) const {
        PHYS_ASSERT(i < size_);
        return data_[i];
    }

    [[nodiscard]] T& back() {
        PHYS_ASSERT(size_ > 0);
        return data_[size_ - 1];
    }
    [[nodiscard]] const T& back() const {
        PHYS_ASSERT(size_ > 0);
        return data_[size_ - 1];
    }

    [[nodiscard]] T* data() { return data_; }
    [[nodiscard]] const T* data() const { return data_; }
    [[nodiscard]] u32 size() const { return size_; }
    [[nodiscard]] u32 capacity() const { return capacity_; }
    [[nodiscard]] bool empty() const { return size_ == 0; }

    [[nodiscard]] T* begin() { return data_; }
    [[nodiscard]] T* end() { return data_ + size_; }
    [[nodiscard]] const T* begin() const { return data_; }
    [[nodiscard]] const T* end() const { return data_ + size_; }

private:
    void grow() {
        u32 newCap = capacity_ == 0 ? 8 : capacity_ * 2;
        reserve(newCap);
    }

    void destroy() {
        if (data_) {
            clear();
            alloc_->deallocate(data_);
            data_ = nullptr;
        }
        capacity_ = 0;
    }

    IPhysAllocator* alloc_ = nullptr;
    T* data_ = nullptr;
    u32 size_ = 0;
    u32 capacity_ = 0;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PhysHashMap<K,V> — Open-addressing, Robin Hood hashing (§8)                ║
// ║  No rehash during frame. Cache-friendly.                                    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

template <typename K, typename V>
class PhysHashMap {
public:
    struct Entry {
        K key;
        V value;
        u32 hash;
        u8 occupied;
        u8 psl;  // Probe Sequence Length (Robin Hood)
    };

    explicit PhysHashMap(u32 initialCapacity = 64,
                         IPhysAllocator& alloc = PhysMallocAllocator::instance())
        : alloc_(&alloc), capacity_(phys_next_power_of_2(initialCapacity)) {
        usize bytes = static_cast<usize>(capacity_) * sizeof(Entry);
        entries_ = static_cast<Entry*>(alloc_->allocate(bytes, 64));
        std::memset(entries_, 0, bytes);
    }

    ~PhysHashMap() {
        if (entries_) {
            alloc_->deallocate(entries_);
        }
    }

    PhysHashMap(const PhysHashMap&) = delete;
    PhysHashMap& operator=(const PhysHashMap&) = delete;

    PhysHashMap(PhysHashMap&& other) noexcept
        : alloc_(other.alloc_),
          entries_(other.entries_),
          capacity_(other.capacity_),
          size_(other.size_) {
        other.entries_ = nullptr;
        other.capacity_ = 0;
        other.size_ = 0;
    }

    /// Insert or update a key-value pair.
    void insert(const K& key, const V& value) {
        // Maintain load factor < 70%
        if (size_ * 10 >= capacity_ * 7) {
            rehash(capacity_ * 2);
        }

        u32 h = hashKey(key);
        u32 idx = h & (capacity_ - 1);
        u8 psl = 0;

        Entry newEntry;
        newEntry.key = key;
        newEntry.value = value;
        newEntry.hash = h;
        newEntry.occupied = 1;
        newEntry.psl = psl;

        while (true) {
            if (!entries_[idx].occupied) {
                newEntry.psl = psl;
                entries_[idx] = newEntry;
                ++size_;
                return;
            }

            // If existing entry has same key, update value
            if (entries_[idx].hash == h && entries_[idx].key == key) {
                entries_[idx].value = value;
                return;
            }

            // Robin Hood: if current entry has shorter PSL, swap
            if (entries_[idx].psl < psl) {
                Entry tmp = entries_[idx];
                newEntry.psl = psl;
                entries_[idx] = newEntry;
                newEntry = tmp;
                psl = newEntry.psl;
            }

            idx = (idx + 1) & (capacity_ - 1);
            ++psl;
        }
    }

    /// Find a value by key. Returns nullptr if not found.
    [[nodiscard]] V* find(const K& key) {
        u32 h = hashKey(key);
        u32 idx = h & (capacity_ - 1);
        u8 psl = 0;

        while (true) {
            if (!entries_[idx].occupied) return nullptr;
            if (entries_[idx].psl < psl) return nullptr;

            if (entries_[idx].hash == h && entries_[idx].key == key) {
                return &entries_[idx].value;
            }

            idx = (idx + 1) & (capacity_ - 1);
            ++psl;
        }
    }

    [[nodiscard]] const V* find(const K& key) const {
        return const_cast<PhysHashMap*>(this)->find(key);
    }

    /// Remove a key. Returns true if found and removed.
    bool remove(const K& key) {
        u32 h = hashKey(key);
        u32 idx = h & (capacity_ - 1);
        u8 psl = 0;

        while (true) {
            if (!entries_[idx].occupied) return false;
            if (entries_[idx].psl < psl) return false;

            if (entries_[idx].hash == h && entries_[idx].key == key) {
                // Backward shift deletion for Robin Hood
                entries_[idx].occupied = 0;
                --size_;

                u32 next = (idx + 1) & (capacity_ - 1);
                while (entries_[next].occupied && entries_[next].psl > 0) {
                    entries_[idx] = entries_[next];
                    entries_[idx].psl--;
                    entries_[next].occupied = 0;
                    idx = next;
                    next = (next + 1) & (capacity_ - 1);
                }
                return true;
            }

            idx = (idx + 1) & (capacity_ - 1);
            ++psl;
        }
    }

    void clear() {
        std::memset(entries_, 0, static_cast<usize>(capacity_) * sizeof(Entry));
        size_ = 0;
    }

    [[nodiscard]] u32 size() const { return size_; }
    [[nodiscard]] u32 capacity() const { return capacity_; }
    [[nodiscard]] bool empty() const { return size_ == 0; }

    /// Iterate over all entries
    template <typename Func>
    void forEach(Func&& fn) {
        for (u32 i = 0; i < capacity_; ++i) {
            if (entries_[i].occupied) {
                fn(entries_[i].key, entries_[i].value);
            }
        }
    }

    template <typename Func>
    void forEach(Func&& fn) const {
        for (u32 i = 0; i < capacity_; ++i) {
            if (entries_[i].occupied) {
                fn(entries_[i].key, entries_[i].value);
            }
        }
    }

private:
    void rehash(u32 newCapacity) {
        Entry* oldEntries = entries_;
        u32 oldCapacity = capacity_;

        capacity_ = newCapacity;
        usize bytes = static_cast<usize>(capacity_) * sizeof(Entry);
        entries_ = static_cast<Entry*>(alloc_->allocate(bytes, 64));
        std::memset(entries_, 0, bytes);
        size_ = 0;

        for (u32 i = 0; i < oldCapacity; ++i) {
            if (oldEntries[i].occupied) {
                insert(oldEntries[i].key, oldEntries[i].value);
            }
        }

        alloc_->deallocate(oldEntries);
    }

    [[nodiscard]] static u32 hashKey(u32 key) {
        // FNV-1a-inspired hash for u32 keys
        u32 h = key;
        h ^= h >> 16;
        h *= 0x45d9f3bu;
        h ^= h >> 16;
        return h;
    }

    [[nodiscard]] static u32 hashKey(u64 key) {
        u32 lo = static_cast<u32>(key);
        u32 hi = static_cast<u32>(key >> 32);
        return hashKey(lo ^ (hi * 0x9e3779b9u));
    }

    // For BroadphasePair: hash both proxy values
    [[nodiscard]] static u32 hashKey(const BroadphasePair& key) {
        return hashKey(static_cast<u64>(key.proxyA.value) << 32 | key.proxyB.value);
    }

    IPhysAllocator* alloc_;
    Entry* entries_ = nullptr;
    u32 capacity_ = 0;
    u32 size_ = 0;
};

}  // namespace impulse
