#include "network/DataSerializer.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

namespace dgx {
namespace {

constexpr size_t kMaxPointsPerView = 512;

static void appendBytes(std::vector<uint8_t>& out, const void* src, size_t size) {
    const auto* ptr = static_cast<const uint8_t*>(src);
    out.insert(out.end(), ptr, ptr + size);
}

template <typename T>
static bool readBytes(const std::vector<uint8_t>& in, size_t& offset, T& out) {
    if (offset + sizeof(T) > in.size()) {
        return false;
    }

    std::memcpy(&out, in.data() + offset, sizeof(T));
    offset += sizeof(T);
    return true;
}

static bool appendView(const CharucoPacketView& view, std::vector<uint8_t>& out) {
    if (view.corners.size() != view.ids.size()) {
        return false;
    }
    if (view.corners.size() > kMaxPointsPerView) {
        return false;
    }

    const uint32_t count = static_cast<uint32_t>(view.corners.size());
    appendBytes(out, &count, sizeof(count));

    for (size_t i = 0; i < view.corners.size(); ++i) {
        const int32_t id = static_cast<int32_t>(view.ids[i]);
        appendBytes(out, &id, sizeof(id));
        appendBytes(out, &view.corners[i].x, sizeof(float));
        appendBytes(out, &view.corners[i].y, sizeof(float));
    }

    return true;
}

static bool readView(const std::vector<uint8_t>& in, size_t& offset, CharucoPacketView& out) {
    uint32_t count = 0;
    if (!readBytes(in, offset, count)) {
        return false;
    }

    if (count > kMaxPointsPerView) {
        return false;
    }

    out.corners.clear();
    out.ids.clear();
    out.corners.reserve(count);
    out.ids.reserve(count);

    for (uint32_t i = 0; i < count; ++i) {
        int32_t id = 0;
        float x = 0.0F;
        float y = 0.0F;

        if (!readBytes(in, offset, id) || !readBytes(in, offset, x) || !readBytes(in, offset, y)) {
            return false;
        }

        out.ids.push_back(static_cast<int>(id));
        out.corners.emplace_back(x, y);
    }

    return true;
}

}  // namespace

bool DataSerializer::serializeRequest(const PoseSampleRequest& request, std::vector<uint8_t>& outBuffer) {
    outBuffer.clear();
    outBuffer.reserve(64 + (request.realView.corners.size() + request.mirrorView.corners.size()) * 12);

    const uint32_t magic = kRequestMagic;
    const uint16_t version = kProtocolVersion;
    const uint16_t reserved = 0;

    appendBytes(outBuffer, &magic, sizeof(magic));
    appendBytes(outBuffer, &version, sizeof(version));
    appendBytes(outBuffer, &reserved, sizeof(reserved));
    appendBytes(outBuffer, &request.sequence, sizeof(request.sequence));
    appendBytes(outBuffer, &request.timestampUs, sizeof(request.timestampUs));
    appendBytes(outBuffer, &request.frameWidth, sizeof(request.frameWidth));
    appendBytes(outBuffer, &request.frameHeight, sizeof(request.frameHeight));
    appendBytes(outBuffer, &request.splitX, sizeof(request.splitX));

    if (!appendView(request.realView, outBuffer)) {
        return false;
    }
    if (!appendView(request.mirrorView, outBuffer)) {
        return false;
    }

    return true;
}

bool DataSerializer::deserializeRequest(const std::vector<uint8_t>& buffer, PoseSampleRequest& outRequest) {
    size_t offset = 0;

    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t reserved = 0;

    if (!readBytes(buffer, offset, magic) || !readBytes(buffer, offset, version) || !readBytes(buffer, offset, reserved)) {
        return false;
    }

    if (magic != kRequestMagic || version != kProtocolVersion) {
        return false;
    }

    if (!readBytes(buffer, offset, outRequest.sequence) ||
        !readBytes(buffer, offset, outRequest.timestampUs) ||
        !readBytes(buffer, offset, outRequest.frameWidth) ||
        !readBytes(buffer, offset, outRequest.frameHeight) ||
        !readBytes(buffer, offset, outRequest.splitX)) {
        return false;
    }

    if (!readView(buffer, offset, outRequest.realView) || !readView(buffer, offset, outRequest.mirrorView)) {
        return false;
    }

    return offset == buffer.size();
}

bool DataSerializer::serializeResponse(const PoseSampleResponse& response, std::vector<uint8_t>& outBuffer) {
    outBuffer.clear();
    outBuffer.reserve(96);

    const uint32_t magic = kResponseMagic;
    const uint16_t version = kProtocolVersion;
    const uint16_t reserved = 0;
    const uint8_t valid = response.valid ? 1U : 0U;
    const uint8_t pad[7] = {0, 0, 0, 0, 0, 0, 0};

    appendBytes(outBuffer, &magic, sizeof(magic));
    appendBytes(outBuffer, &version, sizeof(version));
    appendBytes(outBuffer, &reserved, sizeof(reserved));
    appendBytes(outBuffer, &response.sequence, sizeof(response.sequence));
    appendBytes(outBuffer, &response.timestampUs, sizeof(response.timestampUs));
    appendBytes(outBuffer, &response.serverTimestampUs, sizeof(response.serverTimestampUs));
    appendBytes(outBuffer, &valid, sizeof(valid));
    appendBytes(outBuffer, pad, sizeof(pad));
    appendBytes(outBuffer, &response.tvec[0], sizeof(double));
    appendBytes(outBuffer, &response.tvec[1], sizeof(double));
    appendBytes(outBuffer, &response.tvec[2], sizeof(double));
    appendBytes(outBuffer, &response.eulerDeg[0], sizeof(double));
    appendBytes(outBuffer, &response.eulerDeg[1], sizeof(double));
    appendBytes(outBuffer, &response.eulerDeg[2], sizeof(double));

    return true;
}

bool DataSerializer::deserializeResponse(const std::vector<uint8_t>& buffer, PoseSampleResponse& outResponse) {
    size_t offset = 0;

    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t reserved = 0;

    if (!readBytes(buffer, offset, magic) || !readBytes(buffer, offset, version) || !readBytes(buffer, offset, reserved)) {
        return false;
    }

    if (magic != kResponseMagic || version != kProtocolVersion) {
        return false;
    }

    uint8_t valid = 0;
    uint8_t pad[7] = {0, 0, 0, 0, 0, 0, 0};

    if (!readBytes(buffer, offset, outResponse.sequence) ||
        !readBytes(buffer, offset, outResponse.timestampUs) ||
        !readBytes(buffer, offset, outResponse.serverTimestampUs) ||
        !readBytes(buffer, offset, valid)) {
        return false;
    }

    for (uint8_t& b : pad) {
        if (!readBytes(buffer, offset, b)) {
            return false;
        }
    }

    if (!readBytes(buffer, offset, outResponse.tvec[0]) ||
        !readBytes(buffer, offset, outResponse.tvec[1]) ||
        !readBytes(buffer, offset, outResponse.tvec[2]) ||
        !readBytes(buffer, offset, outResponse.eulerDeg[0]) ||
        !readBytes(buffer, offset, outResponse.eulerDeg[1]) ||
        !readBytes(buffer, offset, outResponse.eulerDeg[2])) {
        return false;
    }

    outResponse.valid = (valid != 0U);
    return offset == buffer.size();
}

}  // namespace dgx
