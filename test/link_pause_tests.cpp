// A link whose thread is paused at any point by something more urgent - a PLC's
// task, an interrupt, another thread - for longer than the silence that ends an
// RTU frame. The line goes on meanwhile, so no pause may cost a frame.
//
// The clock is a fake one: it advances by itself, and jumps by a pause at a
// chosen one of the places where the link looks at the time or at the line.

#include <cstdint>
#include <cstdio>
#include <vector>

#include "ModbusCrc.h"
#include "ModbusLink.h"
#include "ModbusPlatform.h"
#include "codec/ModbusRtuCodec.h"

namespace {

int g_failed = 0;
#define CHECK(c) do { if (!(c)) { g_failed++; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

uint32_t g_now = 0, g_steps = 0, g_pauseAt = 0, g_pauseUs = 0;

// Every look at the clock or the line is a place to be paused at.
void step() {
    g_now += 3;
    if (++g_steps == g_pauseAt) g_now += g_pauseUs;
}

constexpr uint32_t kBaud = 19200, kByteUs = 11u * 1000000u / kBaud;

struct Line : ModbusTransport {
    struct Byte { uint32_t at; uint8_t value; };
    std::vector<Byte> bytes;
    size_t taken = 0;
    bool begin() override { return true; }
    void end() override {}
    int available() override {
        step();
        int n = 0;
        while (taken + (size_t)n < bytes.size() && bytes[taken + (size_t)n].at <= g_now) n++;
        return n;
    }
    int read() override {
        step();
        return taken < bytes.size() && bytes[taken].at <= g_now ? bytes[taken++].value : -1;
    }
    size_t write(const uint8_t*, size_t n) override { return n; }
    bool isConnected() const override { return true; }
    uint32_t bitsPerSecond() const override { return kBaud; }
    // the last byte arrives at the time returned
    uint32_t send(uint32_t from, const std::vector<uint8_t>& f) {
        for (uint8_t b : f) { from += kByteUs; bytes.push_back({from, b}); }
        return from;
    }
};

struct Sink : ModbusAduSink {
    int frames = 0;
    size_t thrown = 0;
    void onAdu(const ModbusAdu&) override { frames++; }
    void onFrameError(ModbusFrameError, size_t n) override { thrown += n; }
};

std::vector<uint8_t> request() {   // write two registers
    std::vector<uint8_t> f = {3, 16, 0, 10, 0, 2, 4, 0, 0, 0, 7, 0, 0};
    mb_crc16Append(f.data() + 11, mb_crc16(f.data(), 11));
    return f;
}

// Three requests on the line, the link polled every millisecond, paused once at
// step `pauseAt` for `pauseUs`.
void run(uint32_t pauseAt, uint32_t pauseUs, const std::vector<uint8_t>& noise, Sink& sink) {
    g_now = 1000; g_steps = 0; g_pauseAt = pauseAt; g_pauseUs = pauseUs;
    Line line;
    ModbusRtuCodec codec;
    codec.expect(ModbusExpect::Request);
    ModbusLink link(line, codec);
    link.begin();
    uint32_t at = 2000;
    if (!noise.empty()) at = line.send(at, noise) + 10000;
    for (int i = 0; i < 3; i++) at = line.send(at, request()) + 5000;
    while (g_now < at + 50000) { link.poll(sink); g_now += 1000; }
}

}  // namespace

int main() {
    mb_setClockSource([]() -> mb_time_t { return g_now / 1000; }, []() -> mb_time_t { step(); return g_now; });
    // a pause at every place in turn, shorter and longer than t3.5 (2 ms here) and than a whole request
    int lost = 0;
    for (uint32_t pauseUs : {500u, 2500u, 4000u, 9000u, 30000u})
        for (uint32_t k = 1; k < 700; k++) {
            Sink s;
            run(k, pauseUs, {}, s);
            if (s.frames != 3 || s.thrown) lost++;
        }
    if (lost) std::printf("%d of %d pauses cost a frame\n", lost, 5 * 699);
    CHECK(lost == 0);
    // what the silence is for: a runt ahead of the requests goes, and costs none of them
    for (const std::vector<uint8_t>& noise : {std::vector<uint8_t>{0x00}, std::vector<uint8_t>{3, 16, 0}, std::vector<uint8_t>{0xFF, 3, 3, 0, 1, 2, 3}}) {
        Sink s;
        run(0, 0, noise, s);
        CHECK(s.frames == 3);
        CHECK(s.thrown >= noise.size());
    }
    std::printf(g_failed ? "%d checks failed\n" : "link_pause_tests: passed\n", g_failed);
    return g_failed ? 1 : 0;
}
