// SPDX-License-Identifier: MIT
// Comprehensive x64 ASan host unit tests for epi::nfc (nci_core.hxx).
// Covers NCI 1.0/2.0 framing, split RX, TX validation, PN557/SN100T/SN220x
// CORE_RESET_NTF decoding, NXP_ACT_PROP_EXTN, CORE_SET_CONFIG builder & raw
// block validator, VEN hard-reset state machine, and standby I2C retry logic.

#include "../src/core/nci_core.hxx"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

using namespace epi::nfc;

namespace {

int g_checks = 0;
int g_failed = 0;

void Check(bool cond, const char* expr, int line) {
    ++g_checks;
    if (!cond) {
        ++g_failed;
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expr);
    }
}

#define CHECK(expr) Check((expr), #expr, __LINE__)

void TestNciFramingAndValidation() {
    // Valid NCI 2.0 CORE_RESET_CMD (20 00 01 00)
    const uint8_t resetCmd[] = {0x20, 0x00, 0x01, 0x00};
    NciHeader hdr = {};
    CHECK(ValidateTxPacket(resetCmd, sizeof(resetCmd), &hdr));
    CHECK(hdr.IsCommand() && hdr.IsControl() && !hdr.IsData());
    CHECK(hdr.pbf == 0 && hdr.gidOrConnId == 0 && hdr.oid == 0 && hdr.payloadLen == 1);
    CHECK(hdr.TotalSize() == 4);
    CHECK(!ValidateRxPacket(resetCmd, sizeof(resetCmd))); // Command not valid on RX

    // Valid NCI Data packet with max 255-byte payload (total 258 bytes!)
    uint8_t maxData[kNciMaxPacketSize] = {};
    maxData[0] = 0x10; // MT=Data(0), PBF=1, ConnID=0
    maxData[1] = 0x00;
    maxData[2] = 0xFF; // 255 bytes
    for (size_t i = 0; i < 255; ++i) maxData[3 + i] = static_cast<uint8_t>(i);
    CHECK(ValidateTxPacket(maxData, sizeof(maxData), &hdr));
    CHECK(ValidateRxPacket(maxData, sizeof(maxData), &hdr));
    CHECK(hdr.IsData() && hdr.pbf == 1 && hdr.payloadLen == 255 && hdr.TotalSize() == 258);

    // Data packet with non-zero bits 7:6 in byte 1 is allowed (RFU check only applies to control packets)
    uint8_t dataByte1[] = {0x01, 0xC0, 0x00};
    CHECK(ValidateTxPacket(dataByte1, sizeof(dataByte1)));
    CHECK(ValidateRxPacket(dataByte1, sizeof(dataByte1)));

    // Control packet with non-zero RFU bits 7:6 in byte 1 MUST be rejected
    const uint8_t badRfuCtrl[] = {0x20, 0x40, 0x00};
    CHECK(!ParseHeader(badRfuCtrl, sizeof(badRfuCtrl), hdr));
    CHECK(!ValidateTxPacket(badRfuCtrl, sizeof(badRfuCtrl)));

    // Reserved MT values (4..7) MUST be rejected
    for (uint8_t mt = 4; mt <= 7; ++mt) {
        const uint8_t badMt[] = {static_cast<uint8_t>(mt << 5), 0x00, 0x00};
        CHECK(!ParseHeader(badMt, sizeof(badMt), hdr));
        CHECK(!ValidatePacket(badMt, sizeof(badMt)));
    }

    // Length mismatches, truncated, null, and oversized (> 258 B) MUST be rejected
    CHECK(!ValidateTxPacket(nullptr, 4));
    CHECK(!ValidateTxPacket(resetCmd, 2));
    CHECK(!ValidateTxPacket(resetCmd, 3)); // header says payloadLen=1 but len=3
    const uint8_t overLen[259] = {0x20, 0x00, 0xFF};
    CHECK(!ValidateTxPacket(overLen, sizeof(overLen)));

    // Response and Notification rejected on TX, accepted on RX
    const uint8_t rsp[] = {0x40, 0x00, 0x01, 0x00};
    const uint8_t ntf[] = {0x60, 0x00, 0x00};
    CHECK(!ValidateTxPacket(rsp, sizeof(rsp)));
    CHECK(ValidateRxPacket(rsp, sizeof(rsp)));
    CHECK(!ValidateTxPacket(ntf, sizeof(ntf)));
    CHECK(ValidateRxPacket(ntf, sizeof(ntf)));
}

void TestSplitRxReassembly() {
    // 1. Zero-length payload completes immediately after 3-byte header
    SplitRxReassembler rx;
    const uint8_t zeroHdr[3] = {0x40, 0x05, 0x00};
    CHECK(rx.FeedHeader(zeroHdr));
    CHECK(rx.IsComplete());
    CHECK(rx.ExpectedPayloadLen() == 0);
    CHECK(rx.PacketSize() == 3);
    CHECK(std::memcmp(rx.PacketData(), zeroHdr, 3) == 0);
    // Feeding extra payload after completion must fail
    const uint8_t extra[1] = {0xAA};
    CHECK(!rx.FeedPayload(extra, 1));
    CHECK(rx.GetState() == SplitRxReassembler::State::Error);

    // 2. Max-size (3 + 255 = 258 byte) split RX reassembly
    const uint8_t maxHdr[3] = {0x00, 0x00, 0xFF};
    uint8_t maxPayload[255] = {};
    for (size_t i = 0; i < 255; ++i) maxPayload[i] = static_cast<uint8_t>(i ^ 0x5A);
    CHECK(rx.FeedHeader(maxHdr));
    CHECK(!rx.IsComplete());
    CHECK(rx.GetState() == SplitRxReassembler::State::NeedPayload);
    CHECK(rx.ExpectedPayloadLen() == 255);
    CHECK(rx.FeedPayload(maxPayload, sizeof(maxPayload)));
    CHECK(rx.IsComplete());
    CHECK(rx.PacketSize() == 258);
    CHECK(std::memcmp(rx.PacketData(), maxHdr, 3) == 0);
    CHECK(std::memcmp(rx.PacketData() + 3, maxPayload, 255) == 0);

    // 3. Mismatched payload length rejected
    const uint8_t rspHdr[3] = {0x40, 0x00, 0x04};
    CHECK(rx.FeedHeader(rspHdr));
    const uint8_t shortPayload[3] = {1, 2, 3};
    CHECK(!rx.FeedPayload(shortPayload, sizeof(shortPayload)));
    CHECK(rx.GetState() == SplitRxReassembler::State::Error);

    // 4. Command header on RX rejected
    const uint8_t cmdHdr[3] = {0x20, 0x00, 0x01};
    CHECK(!rx.FeedHeader(cmdHdr));
    CHECK(rx.GetState() == SplitRxReassembler::State::Error);

    // 5. End-to-end ReadNciPacketSplit via fake I2C responder
    struct FakeI2cRx {
        std::deque<std::vector<uint8_t>> chunks;
        bool i2cRead(uint8_t* buf, size_t len) {
            if (chunks.empty() || chunks.front().size() != len) return false;
            std::memcpy(buf, chunks.front().data(), len);
            chunks.pop_front();
            return true;
        }
    };
    FakeI2cRx fake;
    fake.chunks.push_back({0x60, 0x00, 0x09});
    fake.chunks.push_back({0x02, 0x00, 0x20, 0x04, 0x04, 0x04, 0x01, 0x12, 0x12});
    CHECK(ReadNciPacketSplit(fake, rx));
    CHECK(rx.IsComplete() && rx.PacketSize() == 12);
    CHECK(fake.chunks.empty());

    // Short read on payload must fail cleanly
    fake.chunks.push_back({0x40, 0x00, 0x05});
    fake.chunks.push_back({0x00, 0x01}); // wrong length
    CHECK(!ReadNciPacketSplit(fake, rx));
    CHECK(!rx.IsComplete());
}

void TestCoreResetInitAndChipDecoding() {
    // CORE_RESET_CMD
    uint8_t cmd[5] = {};
    CHECK(BuildCoreResetCmd(kResetTypeKeepConfig, cmd) == 4);
    const uint8_t expectReset[] = {0x20, 0x00, 0x01, 0x00};
    CHECK(std::memcmp(cmd, expectReset, 4) == 0);
    CHECK(ValidateTxPacket(cmd, 4));

    // CORE_RESET_RSP (NCI 2.0: 40 00 01 00)
    const uint8_t rsp20[] = {0x40, 0x00, 0x01, 0x00};
    CoreResetRsp r = {};
    CHECK(DecodeCoreResetRsp(rsp20, sizeof(rsp20), r));
    CHECK(r.status == kStatusOk && r.isNci2 && r.nciVersion == 0x20);

    // CORE_RESET_RSP (NCI 1.x: 40 00 03 00 11 00)
    const uint8_t rsp1x[] = {0x40, 0x00, 0x03, 0x00, 0x11, 0x00};
    CHECK(DecodeCoreResetRsp(rsp1x, sizeof(rsp1x), r));
    CHECK(r.status == kStatusOk && !r.isNci2 && r.nciVersion == 0x11 && r.configStatus == 0x00);

    // Reject invalid CORE_RESET_RSP (bad payload len 2, or NCI 2.0 version in 3-byte 1.x response)
    const uint8_t badRspLen[] = {0x40, 0x00, 0x02, 0x00, 0x20};
    const uint8_t badRspVer[] = {0x40, 0x00, 0x03, 0x00, 0x20, 0x00};
    CHECK(!DecodeCoreResetRsp(badRspLen, sizeof(badRspLen), r));
    CHECK(!DecodeCoreResetRsp(badRspVer, sizeof(badRspVer), r));

    // CORE_RESET_NTF: Spacewar NXP PN557 FW 12.01.12
    const uint8_t ntfPn557[] = {
        0x60, 0x00, 0x09,
        0x02,       // Trigger = host cmd
        0x00,       // Config status = kept
        0x20,       // NCI 2.0
        0x04,       // Mfg ID = NXP (ISO/IEC 7816-6)
        0x04,       // Mfg info len = 4
        0x04, 0x01, 0x12, 0x12 // HW=0x04, ROM=0x01, FW=12.12
    };
    CoreResetNtf ntf = {};
    CHECK(DecodeCoreResetNtf(ntfPn557, sizeof(ntfPn557), ntf));
    CHECK(ntf.trigger == kResetTriggerHostCmd && ntf.configStatus == 0 && ntf.nciVersion == 0x20);
    CHECK(ntf.mfgId == kMfgIdNxp && ntf.mfgInfoLen == 4 && ntf.hasVersionInfo);
    CHECK(ntf.chipFamily == NxpChipFamily::Pn557);
    CHECK(ntf.hwVersion == 0x04 && ntf.romVersion == 0x01 && ntf.fwMajor == 0x12 && ntf.fwMinor == 0x12);
    CHECK(std::strcmp(ChipFamilyName(ntf.chipFamily), "NXP-PN557") == 0);

    // CORE_RESET_NTF: NXP SN100T / SN110T (HW 0xA4, ROM 0x02, FW 01.10)
    const uint8_t ntfSn100[] = {
        0x60, 0x00, 0x09,
        0x02, 0x00, 0x20, 0x04, 0x04,
        0xA4, 0x02, 0x01, 0x10
    };
    CHECK(DecodeCoreResetNtf(ntfSn100, sizeof(ntfSn100), ntf));
    CHECK(ntf.chipFamily == NxpChipFamily::Sn100x);
    CHECK(std::strcmp(ChipFamilyName(ntf.chipFamily), "NXP-SN100T/SN110T") == 0);

    // CORE_RESET_NTF: NXP SN220x (HW 0xC1, ROM 0x02, FW 02.05)
    const uint8_t ntfSn220[] = {
        0x60, 0x00, 0x09,
        0x01, 0x01, 0x20, 0x04, 0x04,
        0xC1, 0x02, 0x02, 0x05
    };
    CHECK(DecodeCoreResetNtf(ntfSn220, sizeof(ntfSn220), ntf));
    CHECK(ntf.chipFamily == NxpChipFamily::Sn220x);

    // CORE_RESET_NTF: Non-NXP manufacturer (e.g. 0x07)
    const uint8_t ntfOtherMfg[] = {0x60, 0x00, 0x06, 0x02, 0x00, 0x20, 0x07, 0x01, 0x99};
    CHECK(DecodeCoreResetNtf(ntfOtherMfg, sizeof(ntfOtherMfg), ntf));
    CHECK(ntf.chipFamily == NxpChipFamily::Unknown && !ntf.hasVersionInfo);

    // Malformed CORE_RESET_NTF (mfgInfoLen mismatch or truncated)
    const uint8_t badNtf1[] = {0x60, 0x00, 0x04, 0x02, 0x00, 0x20, 0x02};
    const uint8_t badNtf2[] = {0x60, 0x00, 0x07, 0x02, 0x00, 0x20, 0x02, 0x04, 0x01, 0x02};
    CHECK(!DecodeCoreResetNtf(badNtf1, sizeof(badNtf1), ntf));
    CHECK(!DecodeCoreResetNtf(badNtf2, sizeof(badNtf2), ntf));

    // CORE_INIT_CMD (NCI 2.0 vs NCI 1.x)
    CHECK(BuildCoreInitCmd(true, 0x0000, cmd) == 5);
    const uint8_t expectInit20[] = {0x20, 0x01, 0x02, 0x00, 0x00};
    CHECK(std::memcmp(cmd, expectInit20, 5) == 0 && ValidateTxPacket(cmd, 5));

    CHECK(BuildCoreInitCmd(false, 0x0000, cmd) == 3);
    const uint8_t expectInit1x[] = {0x20, 0x01, 0x00};
    CHECK(std::memcmp(cmd, expectInit1x, 3) == 0 && ValidateTxPacket(cmd, 3));
}

void TestNxpPropAndSetConfigBuilder() {
    // NXP_ACT_PROP_EXTN (2F 02 00) + response decoder
    uint8_t prop[3] = {};
    CHECK(BuildNxpActPropExtnCmd(prop) == 3);
    const uint8_t expectProp[] = {0x2F, 0x02, 0x00};
    CHECK(std::memcmp(prop, expectProp, 3) == 0 && ValidateTxPacket(prop, 3));

    const uint8_t propRsp[] = {0x4F, 0x02, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint8_t st = 0xFF;
    CHECK(DecodeNxpActPropExtnRsp(propRsp, sizeof(propRsp), st) && st == kStatusOk);
    const uint8_t badPropRsp[] = {0x4F, 0x02, 0x00};
    CHECK(!DecodeNxpActPropExtnRsp(badPropRsp, sizeof(badPropRsp), st));

    // CoreSetConfigBuilder: PLL 19.2 MHz + sample TVDD A0 0E + standard param
    CoreSetConfigBuilder b;
    CHECK(b.Empty());
    CHECK(b.AddNxpPll19_2MHzClock());
    CHECK(b.ParamCount() == 2);
    // Expected bytes: 20 02 09 02  A0 03 01 02  A0 04 01 02
    const uint8_t expectClk[] = {
        0x20, 0x02, 0x09, 0x02,
        0xA0, 0x03, 0x01, 0x02,
        0xA0, 0x04, 0x01, 0x02
    };
    CHECK(b.Size() == sizeof(expectClk));
    CHECK(std::memcmp(b.Data(), expectClk, sizeof(expectClk)) == 0);
    CHECK(ValidateRawCoreSetConfigCmd(b.Data(), b.Size()));

    // Add caller-supplied TVDD payload (A0 0E) and a standard NCI param (0x00 TOTAL_DURATION)
    const uint8_t tvdd[] = {0x01, 0x02, 0x03};
    const uint8_t dur[] = {0x2C, 0x01};
    CHECK(b.AddNxpExtTvdd(tvdd, sizeof(tvdd)));
    CHECK(b.AddStandardParam(0x00, dur, sizeof(dur)));
    CHECK(b.ParamCount() == 4);
    CHECK(ValidateRawCoreSetConfigCmd(b.Data(), b.Size()));

    // Overflow protection: cannot exceed 258 bytes total
    uint8_t bigVal[240] = {};
    CHECK(!b.AddNxpPropParam(0xA0, 0x55, bigVal, sizeof(bigVal)));
    CHECK(b.ParamCount() == 4); // unchanged after rejected append
    CHECK(ValidateRawCoreSetConfigCmd(b.Data(), b.Size()));

    // Raw validator rejects trailing garbage, wrong count, truncated TLV, non-SET_CONFIG
    const uint8_t badTrailing[] = {0x20, 0x02, 0x06, 0x01, 0xA0, 0x03, 0x01, 0x02, 0xFF};
    const uint8_t badTrunc[] = {0x20, 0x02, 0x04, 0x01, 0xA0, 0x03, 0x02};
    const uint8_t badZeroParams[] = {0x20, 0x02, 0x01, 0x00};
    const uint8_t notSetCfg[] = {0x20, 0x00, 0x01, 0x00};
    CHECK(!ValidateRawCoreSetConfigCmd(badTrailing, sizeof(badTrailing)));
    CHECK(!ValidateRawCoreSetConfigCmd(badTrunc, sizeof(badTrunc)));
    CHECK(!ValidateRawCoreSetConfigCmd(badZeroParams, sizeof(badZeroParams)));
    CHECK(!ValidateRawCoreSetConfigCmd(notSetCfg, sizeof(notSetCfg)));

    // CORE_SET_CONFIG_RSP decoder
    const uint8_t setRspOk[] = {0x40, 0x02, 0x02, 0x00, 0x00};
    uint8_t badCnt = 99;
    CHECK(DecodeCoreSetConfigRsp(setRspOk, sizeof(setRspOk), st, &badCnt) && st == kStatusOk && badCnt == 0);
}

void TestVenResetStateMachine() {
    struct Event {
        enum Type { Dwl, Ven, Delay } type;
        uint32_t value;
    };
    struct FakePins {
        std::vector<Event> log;
        int failOnCall = -1;
        int calls = 0;
        bool setDwlReq(bool high) {
            if (calls++ == failOnCall) return false;
            log.push_back({Event::Dwl, high ? 1u : 0u});
            return true;
        }
        bool setVen(bool high) {
            if (calls++ == failOnCall) return false;
            log.push_back({Event::Ven, high ? 1u : 0u});
            return true;
        }
        void delayMs(uint32_t ms) { log.push_back({Event::Delay, ms}); }
    };

    // Normal VEN reset: DWL=0, VEN=1, 10ms, VEN=0, 10ms, VEN=1, 10ms
    FakePins pins;
    VenResetState st = {};
    CHECK(ExecuteVenReset(pins, &st));
    CHECK(st.phase == VenResetPhase::Ready && st.venHigh && !st.dwlHigh && st.totalDelayMs == 30);
    CHECK(pins.log.size() == 7);
    CHECK(pins.log[0].type == Event::Dwl && pins.log[0].value == 0);
    CHECK(pins.log[1].type == Event::Ven && pins.log[1].value == 1);
    CHECK(pins.log[2].type == Event::Delay && pins.log[2].value == 10);
    CHECK(pins.log[3].type == Event::Ven && pins.log[3].value == 0);
    CHECK(pins.log[4].type == Event::Delay && pins.log[4].value == 10);
    CHECK(pins.log[5].type == Event::Ven && pins.log[5].value == 1);
    CHECK(pins.log[6].type == Event::Delay && pins.log[6].value == 10);

    // Shutdown: DWL=0, VEN=0, 10ms
    pins.log.clear();
    CHECK(ExecuteVenShutdown(pins, &st));
    CHECK(st.phase == VenResetPhase::Shutdown && !st.venHigh && !st.dwlHigh && st.totalDelayMs == 10);
    CHECK(pins.log.size() == 3);

    // Fault injection on each pin call aborts immediately
    for (int failAt = 0; failAt < 4; ++failAt) {
        FakePins failing;
        failing.failOnCall = failAt;
        CHECK(!ExecuteVenReset(failing, &st));
        CHECK(st.phase == VenResetPhase::Failed);
    }
}

void TestStandbyI2cRetry() {
    struct FakeI2cTx {
        std::deque<I2cTransferResult> script;
        std::vector<uint32_t> delays;
        std::vector<std::vector<uint8_t>> writes;
        I2cTransferResult i2cWrite(const uint8_t* data, size_t len) {
            writes.emplace_back(data, data + len);
            if (script.empty()) return I2cTransferResult::Ok;
            const auto r = script.front();
            script.pop_front();
            return r;
        }
        void delayMs(uint32_t ms) { delays.push_back(ms); }
    };

    const uint8_t cmd[] = {0x20, 0x00, 0x01, 0x00};

    // 1. Succeeds on 4th attempt after 3 standby NACKs (3 x 1 ms backoff)
    FakeI2cTx tx;
    tx.script = {
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
        I2cTransferResult::Ok,
    };
    WriteStats stats = {};
    CHECK(WriteNciWithStandbyRetry(tx, cmd, sizeof(cmd), 5, &stats) == I2cTransferResult::Ok);
    CHECK(stats.attempts == 4 && stats.backoffCount == 3 && tx.writes.size() == 4);
    CHECK(tx.delays.size() == 3 && tx.delays[0] == 1 && tx.delays[1] == 1 && tx.delays[2] == 1);

    // 2. Exhausts all 5 retries (4 backoffs, no trailing sleep after final attempt)
    tx = {};
    tx.script = {
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
        I2cTransferResult::RetryableNack,
    };
    CHECK(WriteNciWithStandbyRetry(tx, cmd, sizeof(cmd), 5, &stats) == I2cTransferResult::RetryableNack);
    CHECK(stats.attempts == 5 && stats.backoffCount == 4 && tx.delays.size() == 4);

    // 3. Fatal error does NOT retry
    tx = {};
    tx.script = {I2cTransferResult::FatalError};
    CHECK(WriteNciWithStandbyRetry(tx, cmd, sizeof(cmd), 5, &stats) == I2cTransferResult::FatalError);
    CHECK(stats.attempts == 1 && stats.backoffCount == 0 && tx.delays.empty());

    // 4. Max-size 258-byte NCI TX packet accepted as a single write
    uint8_t maxPkt[kNciMaxPacketSize] = {};
    maxPkt[0] = 0x20;
    maxPkt[1] = 0x02;
    maxPkt[2] = 0xFF;
    tx = {};
    CHECK(WriteNciWithStandbyRetry(tx, maxPkt, sizeof(maxPkt), 5, &stats) == I2cTransferResult::Ok);
    CHECK(tx.writes.size() == 1 && tx.writes[0].size() == 258);

    // 5. Invalid/oversized TX packet rejected BEFORE touching I2C
    uint8_t badPkt[259] = {0x20, 0x02, 0xFF};
    tx = {};
    CHECK(WriteNciWithStandbyRetry(tx, badPkt, sizeof(badPkt), 5, &stats) == I2cTransferResult::FatalError);
    CHECK(stats.attempts == 0 && tx.writes.empty());
}

} // namespace

int main() {
    TestNciFramingAndValidation();
    TestSplitRxReassembly();
    TestCoreResetInitAndChipDecoding();
    TestNxpPropAndSetConfigBuilder();
    TestVenResetStateMachine();
    TestStandbyI2cRetry();
    std::printf("nfc_test: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
