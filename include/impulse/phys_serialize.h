#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_serialize.h — Binary serialization stream (§9)                        ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_types.h>

namespace impulse {

class PhysStream {
public:
    virtual ~PhysStream() = default;

    virtual void writeBytes(const void* data, usize size) = 0;
    virtual void readBytes(void* data, usize size) = 0;
    [[nodiscard]] virtual usize position() const = 0;
    virtual void seek(usize pos) = 0;

    // Typed helpers
    template <typename T>
    void write(const T& value) {
        writeBytes(&value, sizeof(T));
    }

    template <typename T>
    T read() {
        T value;
        readBytes(&value, sizeof(T));
        return value;
    }
};

/// Memory-backed stream for testing.
class MemoryStream final : public PhysStream {
public:
    explicit MemoryStream(usize initialCapacity = 4096);
    ~MemoryStream() override;

    void writeBytes(const void* data, usize size) override;
    void readBytes(void* data, usize size) override;
    [[nodiscard]] usize position() const override { return pos_; }
    void seek(usize pos) override { pos_ = pos; }
    void reset() { pos_ = 0; size_ = 0; }

    [[nodiscard]] const u8* data() const { return buffer_; }
    [[nodiscard]] usize size() const { return size_; }

private:
    u8* buffer_ = nullptr;
    usize pos_ = 0;
    usize size_ = 0;
    usize capacity_ = 0;
};

}  // namespace impulse
