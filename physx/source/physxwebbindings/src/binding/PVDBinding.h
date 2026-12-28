#pragma once

#if PX_SUPPORT_PVD
EM_JS(int, hasTransport, (), { return !!Module['pvdTransport']; });
EM_JS(int, connectTransport, (), { return Module['pvdTransport'].connect(); });
EM_JS(void, disconnectTransport, (), { Module['pvdTransport'].disconnect(); });
EM_JS(int, transportConnected, (), { return Module['pvdTransport'].isConnected(); });
EM_JS(int, writeTransport, (const uint8_t *ptr, uint32_t len),
      { return Module['pvdTransport'].write(HEAPU8.slice(ptr, ptr + len)); });
class JsPvdTransport final : public PxPvdTransport {
    uint64_t bytes = 0;

public:
    bool connect() override { return connectTransport(); }
    void disconnect() override { disconnectTransport(); }
    bool isConnected() override { return transportConnected(); }
    bool write(const uint8_t *data, uint32_t count) override {
        if (!writeTransport(data, count)) return false;
        bytes += count;
        return true;
    }
    uint64_t getWrittenDataSize() override { return bytes; }
    PxPvdTransport &lock() override { return *this; }
    void unlock() override {}
    void flush() override {}
    void release() override {}
};
#endif
