// phys_serialize.cpp — Memory stream implementation (§9)
#include <impulse/phys_serialize.h>
#include <cstdlib>
#include <cstring>

namespace impulse {

MemoryStream::MemoryStream(usize initialCapacity)
    : capacity_(initialCapacity) {
    buffer_ = static_cast<u8*>(std::malloc(capacity_));
}

MemoryStream::~MemoryStream() {
    if (buffer_) std::free(buffer_);
}

void MemoryStream::writeBytes(const void* data, usize size) {
    if (pos_ + size > capacity_) {
        usize newCap = capacity_ * 2;
        while (newCap < pos_ + size) newCap *= 2;
        buffer_ = static_cast<u8*>(std::realloc(buffer_, newCap));
        capacity_ = newCap;
    }
    std::memcpy(buffer_ + pos_, data, size);
    pos_ += size;
    if (pos_ > size_) size_ = pos_;
}

void MemoryStream::readBytes(void* data, usize size) {
    if (pos_ + size <= size_) {
        std::memcpy(data, buffer_ + pos_, size);
        pos_ += size;
    }
}

}  // namespace impulse
