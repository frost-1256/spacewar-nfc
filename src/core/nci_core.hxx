// SPDX-License-Identifier: MIT
// Pure C++17 NCI 1.0/2.0 framing, NXP PN557/SNxxx decoder, config builder,
// VEN reset state machine, and I2C standby retry logic. Zero WDK dependencies.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace epi::nfc {

// ---- Protocol constants -----------------------------------------------------------------------------------------------

constexpr size_t kNciHeaderSize = 3;
constexpr size_t kNciMaxPayloadSize = 255;
constexpr size_t kNciMaxPacketSize = kNciHeaderSize + kNciMaxPayloadSize; // 258 bytes
constexpr size_t kNxpMaxFwPacketSize = 554;
constexpr size_t kSpbMaxTransferSize = 560;

constexpr uint8_t kStatusOk = 0x00;
constexpr uint8_t kStatusRejected = 0x01;
constexpr uint8_t kStatusFailed = 0x03;
constexpr uint8_t kStatusNotInitialized = 0x04;
constexpr uint8_t kStatusSyntaxError = 0x05;
constexpr uint8_t kStatusSemanticError = 0x06;
constexpr uint8_t kStatusInvalidParam = 0x09;
constexpr uint8_t kStatusMessageSizeExceeded = 0x0A;

constexpr uint8_t kResetTypeKeepConfig = 0x00;
constexpr uint8_t kResetTypeResetConfig = 0x01;

constexpr uint8_t kResetTriggerError = 0x00;
constexpr uint8_t kResetTriggerPowerOn = 0x01;
constexpr uint8_t kResetTriggerHostCmd = 0x02;

constexpr uint8_t kMfgIdNxp = 0x04; // ISO/IEC 7816-6 NXP Semiconductors (live-verified on SM7325)

// NXP proprietary CORE_SET_CONFIG 2-byte parameter tags (open-source NCI/hardware IDs)
constexpr uint8_t kNxpTagPrefix = 0xA0;
constexpr uint8_t kNxpTagClockSrc = 0x03;   // A0 03: 0x02 = PLL
constexpr uint8_t kNxpTagClockFreq = 0x04;  // A0 04: 0x02 = 19.2 MHz
constexpr uint8_t kNxpTagExtTvdd = 0x0E;    // A0 0E: PMU / external TVDD configuration

constexpr uint8_t kNxpClockSrcPll = 0x02;
constexpr uint8_t kNxpClockFreq19_2MHz = 0x02;

// Timing & retry constants (from hardware sequencing requirements)
constexpr uint32_t kVenPulseDelayMs = 10;
constexpr uint32_t kMaxStandbyRetries = 5;
constexpr uint32_t kStandbyBackoffMs = 1;

enum class NciMt : uint8_t {
    Data = 0x0,
    Command = 0x1,
    Response = 0x2,
    Notification = 0x3,
};

enum class NciGid : uint8_t {
    Core = 0x0,
    Rf = 0x1,
    Nfcee = 0x2,
    Proprietary = 0xF,
};

enum class NciCoreOid : uint8_t {
    Reset = 0x00,
    Init = 0x01,
    SetConfig = 0x02,
    GetConfig = 0x03,
    ConnCreate = 0x04,
    ConnClose = 0x05,
    ConnCredits = 0x06,
    GenericError = 0x07,
    InterfaceError = 0x08,
};

enum class NxpPropOid : uint8_t {
    ActPropExtn = 0x02,
};

enum class NxpChipFamily : uint8_t {
    Unknown = 0,
    Pn557,
    Sn100x,
    Sn220x,
    OtherNxp,
};

inline const char* ChipFamilyName(NxpChipFamily family) {
    switch (family) {
    case NxpChipFamily::Pn557: return "NXP-PN557";
    case NxpChipFamily::Sn100x: return "NXP-SN100T/SN110T";
    case NxpChipFamily::Sn220x: return "NXP-SN220x";
    case NxpChipFamily::OtherNxp: return "NXP-Other";
    default: return "Unknown";
    }
}

// ---- NCI Header & Packet Validation -----------------------------------------------------------------------------------

struct NciHeader {
    uint8_t mt = 0;           // bits 7:5 of byte 0 (0..3)
    uint8_t pbf = 0;          // bit 4 of byte 0 (0=complete, 1=segmented)
    uint8_t gidOrConnId = 0;  // bits 3:0 of byte 0 (GID for ctrl, ConnID for data)
    uint8_t oid = 0;          // bits 5:0 of byte 1 (OID for ctrl, raw byte1 for data)
    uint8_t payloadLen = 0;   // byte 2 (0..255)

    bool IsControl() const { return mt != static_cast<uint8_t>(NciMt::Data); }
    bool IsData() const { return mt == static_cast<uint8_t>(NciMt::Data); }
    bool IsCommand() const { return mt == static_cast<uint8_t>(NciMt::Command); }
    bool IsResponse() const { return mt == static_cast<uint8_t>(NciMt::Response); }
    bool IsNotification() const { return mt == static_cast<uint8_t>(NciMt::Notification); }
    size_t TotalSize() const { return kNciHeaderSize + static_cast<size_t>(payloadLen); }
};

inline bool ParseHeader(const uint8_t* bytes, size_t len, NciHeader& out) {
    if (!bytes || len < kNciHeaderSize) return false;
    const uint8_t b0 = bytes[0];
    const uint8_t b1 = bytes[1];
    const uint8_t b2 = bytes[2];
    const uint8_t mt = static_cast<uint8_t>((b0 >> 5) & 0x07u);
    if (mt > static_cast<uint8_t>(NciMt::Notification)) return false;
    // NCI 1.0/2.0: for control packets (MT 1..3), bits 7:6 of byte 1 are RFU and must be 0.
    if (mt != static_cast<uint8_t>(NciMt::Data) && (b1 & 0xC0u) != 0) return false;
    out.mt = mt;
    out.pbf = static_cast<uint8_t>((b0 >> 4) & 0x01u);
    out.gidOrConnId = static_cast<uint8_t>(b0 & 0x0Fu);
    out.oid = (mt == static_cast<uint8_t>(NciMt::Data)) ? b1 : static_cast<uint8_t>(b1 & 0x3Fu);
    out.payloadLen = b2;
    return true;
}

inline bool ValidatePacket(const uint8_t* bytes, size_t len, NciHeader* outHdr = nullptr) {
    if (!bytes || len < kNciHeaderSize || len > kNciMaxPacketSize) return false;
    NciHeader hdr;
    if (!ParseHeader(bytes, len, hdr)) return false;
    if (len != hdr.TotalSize()) return false;
    if (outHdr) *outHdr = hdr;
    return true;
}

// Host -> NFCC single-write packet validation (only Data or Command allowed).
inline bool ValidateTxPacket(const uint8_t* bytes, size_t len, NciHeader* outHdr = nullptr) {
    NciHeader hdr;
    if (!ValidatePacket(bytes, len, &hdr)) return false;
    if (!hdr.IsData() && !hdr.IsCommand()) return false;
    if (outHdr) *outHdr = hdr;
    return true;
}

// NFCC -> Host received packet validation (Data, Response, or Notification allowed).
inline bool ValidateRxPacket(const uint8_t* bytes, size_t len, NciHeader* outHdr = nullptr) {
    NciHeader hdr;
    if (!ValidatePacket(bytes, len, &hdr)) return false;
    if (hdr.IsCommand()) return false;
    if (outHdr) *outHdr = hdr;
    return true;
}

// ---- Split RX Reassembler (3-byte header + payload_len bytes) ---------------------------------------------------------

class SplitRxReassembler {
public:
    enum class State : uint8_t {
        Idle = 0,
        NeedPayload,
        Complete,
        Error,
    };

    void Reset() {
        m_state = State::Idle;
        m_header = {};
        m_size = 0;
    }

    bool FeedHeader(const uint8_t hdrBytes[kNciHeaderSize]) {
        Reset();
        if (!hdrBytes) {
            m_state = State::Error;
            return false;
        }
        NciHeader hdr;
        if (!ParseHeader(hdrBytes, kNciHeaderSize, hdr) || hdr.IsCommand()) {
            m_state = State::Error;
            return false;
        }
        std::memcpy(m_buf, hdrBytes, kNciHeaderSize);
        m_header = hdr;
        m_size = kNciHeaderSize;
        m_state = (hdr.payloadLen == 0) ? State::Complete : State::NeedPayload;
        return true;
    }

    bool FeedPayload(const uint8_t* payload, size_t len) {
        if (m_state != State::NeedPayload) {
            m_state = State::Error;
            return false;
        }
        if (!payload || len != m_header.payloadLen || len > kNciMaxPayloadSize) {
            m_state = State::Error;
            return false;
        }
        std::memcpy(m_buf + kNciHeaderSize, payload, len);
        m_size = kNciHeaderSize + len;
        m_state = State::Complete;
        return true;
    }

    State GetState() const { return m_state; }
    bool IsComplete() const { return m_state == State::Complete; }
    size_t ExpectedPayloadLen() const { return m_state == State::NeedPayload ? m_header.payloadLen : 0; }
    const NciHeader& Header() const { return m_header; }
    const uint8_t* PacketData() const { return m_buf; }
    size_t PacketSize() const { return m_size; }

private:
    State m_state = State::Idle;
    NciHeader m_header = {};
    uint8_t m_buf[kNciMaxPacketSize] = {};
    size_t m_size = 0;
};

// ---- Core NCI Builders & Decoders -------------------------------------------------------------------------------------

inline size_t BuildCoreResetCmd(uint8_t resetType, uint8_t out[4]) {
    out[0] = 0x20; // MT=CMD(1), PBF=0, GID=CORE(0)
    out[1] = static_cast<uint8_t>(NciCoreOid::Reset);
    out[2] = 0x01;
    out[3] = resetType;
    return 4;
}

inline size_t BuildCoreInitCmd(bool nci2, uint16_t featureEnable, uint8_t out[5]) {
    out[0] = 0x20; // MT=CMD(1), PBF=0, GID=CORE(0)
    out[1] = static_cast<uint8_t>(NciCoreOid::Init);
    if (nci2) {
        out[2] = 0x02;
        out[3] = static_cast<uint8_t>(featureEnable & 0xFFu);
        out[4] = static_cast<uint8_t>((featureEnable >> 8) & 0xFFu);
        return 5;
    }
    out[2] = 0x00;
    return 3;
}

inline size_t BuildNxpActPropExtnCmd(uint8_t out[3]) {
    out[0] = 0x2F; // MT=CMD(1), PBF=0, GID=PROPRIETARY(0xF)
    out[1] = static_cast<uint8_t>(NxpPropOid::ActPropExtn);
    out[2] = 0x00;
    return 3;
}

struct CoreResetRsp {
    uint8_t status = 0xFF;
    bool isNci2 = false;
    uint8_t nciVersion = 0;
    uint8_t configStatus = 0;
};

inline bool DecodeCoreResetRsp(const uint8_t* pkt, size_t len, CoreResetRsp& out) {
    out = {};
    NciHeader hdr;
    if (!ValidateRxPacket(pkt, len, &hdr)) return false;
    if (!hdr.IsResponse() || hdr.pbf != 0 ||
        hdr.gidOrConnId != static_cast<uint8_t>(NciGid::Core) ||
        hdr.oid != static_cast<uint8_t>(NciCoreOid::Reset)) {
        return false;
    }
    if (hdr.payloadLen == 1) {
        // NCI 2.0 CORE_RESET_RSP: 40 00 01 <status>
        out.status = pkt[3];
        out.isNci2 = true;
        out.nciVersion = 0x20;
        out.configStatus = 0;
        return true;
    }
    if (hdr.payloadLen == 3) {
        // NCI 1.x CORE_RESET_RSP: 40 00 03 <status> <nci_ver> <cfg_status>
        const uint8_t ver = pkt[4];
        if ((ver & 0xF0u) != 0x10u) return false;
        out.status = pkt[3];
        out.isNci2 = false;
        out.nciVersion = ver;
        out.configStatus = pkt[5];
        return true;
    }
    return false;
}

struct CoreResetNtf {
    uint8_t trigger = 0;
    uint8_t configStatus = 0;
    uint8_t nciVersion = 0;
    uint8_t mfgId = 0;
    uint8_t mfgInfoLen = 0;
    uint8_t mfgInfo[16] = {};
    NxpChipFamily chipFamily = NxpChipFamily::Unknown;
    uint8_t hwVersion = 0;
    uint8_t romVersion = 0;
    uint8_t fwMajor = 0;
    uint8_t fwMinor = 0;
    bool hasVersionInfo = false;
};

inline NxpChipFamily ClassifyNxpChip(uint8_t hw, uint8_t rom, uint8_t fwMajor) {
    // SN100T / SN110T / SN100U (NXP SN100x family: HW 0xA3..0xA5 or ROM 0x02 / FW 0x01)
    if (hw == 0xA3 || hw == 0xA4 || hw == 0xA5 || (rom == 0x02 && fwMajor == 0x01)) {
        return NxpChipFamily::Sn100x;
    }
    // SN220x family (HW 0xC0..0xC1 or ROM 0x02 / FW 0x02)
    if (hw == 0xC0 || hw == 0xC1 || (rom == 0x02 && fwMajor == 0x02)) {
        return NxpChipFamily::Sn220x;
    }
    // PN557 (NXP PN557: FW major 0x12 e.g. 12.01.12, or HW 0x04 / 0x51 / 0x52)
    if (fwMajor == 0x12 || hw == 0x04 || hw == 0x51 || hw == 0x52) {
        return NxpChipFamily::Pn557;
    }
    return NxpChipFamily::OtherNxp;
}

inline bool DecodeCoreResetNtf(const uint8_t* pkt, size_t len, CoreResetNtf& out) {
    out = {};
    NciHeader hdr;
    if (!ValidateRxPacket(pkt, len, &hdr)) return false;
    if (!hdr.IsNotification() || hdr.pbf != 0 ||
        hdr.gidOrConnId != static_cast<uint8_t>(NciGid::Core) ||
        hdr.oid != static_cast<uint8_t>(NciCoreOid::Reset)) {
        return false;
    }
    // NCI 2.0 CORE_RESET_NTF fixed body is 5 bytes:
    // [3]=Trigger [4]=ConfigStatus [5]=NciVersion [6]=MfgId [7]=MfgInfoLen [8..]=MfgInfo
    if (hdr.payloadLen < 5) return false;
    const uint8_t mfgLen = pkt[7];
    if (static_cast<size_t>(hdr.payloadLen) != 5u + mfgLen) return false;

    out.trigger = pkt[3];
    out.configStatus = pkt[4];
    out.nciVersion = pkt[5];
    out.mfgId = pkt[6];
    out.mfgInfoLen = mfgLen;
    const size_t copyLen = mfgLen <= sizeof(out.mfgInfo) ? mfgLen : sizeof(out.mfgInfo);
    if (copyLen > 0) std::memcpy(out.mfgInfo, pkt + 8, copyLen);

    if (out.mfgId == kMfgIdNxp) {
        if (mfgLen >= 4) {
            out.hwVersion = pkt[8];
            out.romVersion = pkt[9];
            out.fwMajor = pkt[10];
            out.fwMinor = pkt[11];
            out.hasVersionInfo = true;
            out.chipFamily = ClassifyNxpChip(out.hwVersion, out.romVersion, out.fwMajor);
        } else {
            out.chipFamily = NxpChipFamily::OtherNxp;
        }
    } else {
        out.chipFamily = NxpChipFamily::Unknown;
    }
    return true;
}

inline bool DecodeNxpActPropExtnRsp(const uint8_t* pkt, size_t len, uint8_t& status) {
    status = 0xFF;
    NciHeader hdr;
    if (!ValidateRxPacket(pkt, len, &hdr)) return false;
    if (!hdr.IsResponse() || hdr.pbf != 0 ||
        hdr.gidOrConnId != static_cast<uint8_t>(NciGid::Proprietary) ||
        hdr.oid != static_cast<uint8_t>(NxpPropOid::ActPropExtn) ||
        hdr.payloadLen < 1) {
        return false;
    }
    status = pkt[3];
    return true;
}

inline bool DecodeCoreSetConfigRsp(const uint8_t* pkt, size_t len, uint8_t& status, uint8_t* badParamCount = nullptr) {
    status = 0xFF;
    if (badParamCount) *badParamCount = 0;
    NciHeader hdr;
    if (!ValidateRxPacket(pkt, len, &hdr)) return false;
    if (!hdr.IsResponse() || hdr.pbf != 0 ||
        hdr.gidOrConnId != static_cast<uint8_t>(NciGid::Core) ||
        hdr.oid != static_cast<uint8_t>(NciCoreOid::SetConfig) ||
        hdr.payloadLen < 2) {
        return false;
    }
    status = pkt[3];
    const uint8_t numBad = pkt[4];
    if (badParamCount) *badParamCount = numBad;
    return true;
}

// ---- Clean CORE_SET_CONFIG (20 02 ...) Builder & Validator ------------------------------------------------------------

class CoreSetConfigBuilder {
public:
    CoreSetConfigBuilder() { Reset(); }

    void Reset() {
        m_buf[0] = 0x20;
        m_buf[1] = static_cast<uint8_t>(NciCoreOid::SetConfig);
        m_buf[2] = 1; // payload len (starts with numParams byte)
        m_buf[3] = 0; // numParams
        m_size = 4;
    }

    // Add a 1-byte standard NCI parameter (tag < 0xA0).
    bool AddStandardParam(uint8_t tag, const uint8_t* val, size_t valLen) {
        if (tag >= 0xA0 || valLen > 250 || (!val && valLen > 0)) return false;
        if (m_buf[3] == 0xFF) return false;
        const size_t entryLen = 2u + valLen;
        if (m_size + entryLen > kNciMaxPacketSize) return false;
        m_buf[m_size++] = tag;
        m_buf[m_size++] = static_cast<uint8_t>(valLen);
        if (valLen > 0) {
            std::memcpy(m_buf + m_size, val, valLen);
            m_size += valLen;
        }
        m_buf[3] = static_cast<uint8_t>(m_buf[3] + 1);
        m_buf[2] = static_cast<uint8_t>(m_size - kNciHeaderSize);
        return true;
    }

    // Add a 2-byte NXP proprietary parameter (e.g. A0 03, A0 04, A0 0E).
    bool AddNxpPropParam(uint8_t tagHi, uint8_t tagLo, const uint8_t* val, size_t valLen) {
        if (tagHi < 0xA0 || tagHi > 0xAF || valLen > 250 || (!val && valLen > 0)) return false;
        if (m_buf[3] == 0xFF) return false;
        const size_t entryLen = 3u + valLen;
        if (m_size + entryLen > kNciMaxPacketSize) return false;
        m_buf[m_size++] = tagHi;
        m_buf[m_size++] = tagLo;
        m_buf[m_size++] = static_cast<uint8_t>(valLen);
        if (valLen > 0) {
            std::memcpy(m_buf + m_size, val, valLen);
            m_size += valLen;
        }
        m_buf[3] = static_cast<uint8_t>(m_buf[3] + 1);
        m_buf[2] = static_cast<uint8_t>(m_size - kNciHeaderSize);
        return true;
    }

    // Clean open-source PLL 19.2 MHz clock configuration (A0 03 = 02, A0 04 = 02).
    bool AddNxpPll19_2MHzClock() {
        const uint8_t src = kNxpClockSrcPll;
        const uint8_t freq = kNxpClockFreq19_2MHz;
        const size_t savedSize = m_size;
        const uint8_t savedCount = m_buf[3];
        const uint8_t savedLen = m_buf[2];
        if (!AddNxpPropParam(kNxpTagPrefix, kNxpTagClockSrc, &src, 1) ||
            !AddNxpPropParam(kNxpTagPrefix, kNxpTagClockFreq, &freq, 1)) {
            m_size = savedSize;
            m_buf[3] = savedCount;
            m_buf[2] = savedLen;
            return false;
        }
        return true;
    }

    // Optional external TVDD parameter (A0 0E), caller- or registry-supplied payload.
    bool AddNxpExtTvdd(const uint8_t* tvddBytes, size_t len) {
        if (!tvddBytes || len == 0 || len > 32) return false;
        return AddNxpPropParam(kNxpTagPrefix, kNxpTagExtTvdd, tvddBytes, len);
    }

    bool Empty() const { return m_buf[3] == 0; }
    uint8_t ParamCount() const { return m_buf[3]; }
    const uint8_t* Data() const { return m_buf; }
    size_t Size() const { return m_size; }

private:
    uint8_t m_buf[kNciMaxPacketSize] = {};
    size_t m_size = 4;
};

// Strictly validate a raw CORE_SET_CONFIG_CMD (20 02 <len> <numParams> [TLV]*)
// supplied via registry (e.g. optional antenna RF config blocks).
inline bool ValidateRawCoreSetConfigCmd(const uint8_t* bytes, size_t len) {
    NciHeader hdr;
    if (!ValidateTxPacket(bytes, len, &hdr)) return false;
    if (!hdr.IsCommand() || hdr.pbf != 0 ||
        hdr.gidOrConnId != static_cast<uint8_t>(NciGid::Core) ||
        hdr.oid != static_cast<uint8_t>(NciCoreOid::SetConfig) ||
        hdr.payloadLen < 1) {
        return false;
    }
    const uint8_t numParams = bytes[3];
    if (numParams == 0) return false;
    size_t pos = 4;
    for (uint8_t i = 0; i < numParams; ++i) {
        if (pos >= len) return false;
        const uint8_t tag0 = bytes[pos++];
        // NXP / NCI 2.0 extended proprietary tags occupy 0xA0..0xAF (2-byte ID)
        if (tag0 >= 0xA0 && tag0 <= 0xAF) {
            if (pos >= len) return false;
            ++pos; // second tag byte
        }
        if (pos >= len) return false;
        const uint8_t valLen = bytes[pos++];
        if (valLen > len - pos) return false;
        pos += valLen;
    }
    return pos == len;
}

// ---- VEN Hard-Reset State Machine -------------------------------------------------------------------------------------

enum class VenResetPhase : uint8_t {
    Idle = 0,
    DwlLow,
    VenHigh1,
    VenLow,
    VenHigh2,
    Ready,
    Shutdown,
    Failed,
};

struct VenResetState {
    VenResetPhase phase = VenResetPhase::Idle;
    bool venHigh = false;
    bool dwlHigh = false;
    uint32_t totalDelayMs = 0;
};

// Executes: DWL_REQ=0, VEN 1 -> 10ms -> 0 -> 10ms -> 1 -> 10ms.
// Ops must provide:
//   bool setDwlReq(bool high)
//   bool setVen(bool high)
//   void delayMs(uint32_t ms)
template <class Ops>
inline bool ExecuteVenReset(Ops& ops, VenResetState* stateOut = nullptr) {
    VenResetState st = {};
    auto fail = [&]() {
        st.phase = VenResetPhase::Failed;
        if (stateOut) *stateOut = st;
        return false;
    };

    st.phase = VenResetPhase::DwlLow;
    if (!ops.setDwlReq(false)) return fail();
    st.dwlHigh = false;

    st.phase = VenResetPhase::VenHigh1;
    if (!ops.setVen(true)) return fail();
    st.venHigh = true;
    ops.delayMs(kVenPulseDelayMs);
    st.totalDelayMs += kVenPulseDelayMs;

    st.phase = VenResetPhase::VenLow;
    if (!ops.setVen(false)) return fail();
    st.venHigh = false;
    ops.delayMs(kVenPulseDelayMs);
    st.totalDelayMs += kVenPulseDelayMs;

    st.phase = VenResetPhase::VenHigh2;
    if (!ops.setVen(true)) return fail();
    st.venHigh = true;
    ops.delayMs(kVenPulseDelayMs);
    st.totalDelayMs += kVenPulseDelayMs;

    st.phase = VenResetPhase::Ready;
    if (stateOut) *stateOut = st;
    return true;
}

template <class Ops>
inline bool ExecuteVenShutdown(Ops& ops, VenResetState* stateOut = nullptr) {
    VenResetState st = {};
    const bool okDwl = ops.setDwlReq(false);
    const bool okVen = ops.setVen(false);
    st.dwlHigh = false;
    st.venHigh = false;
    if (okDwl && okVen) {
        ops.delayMs(kVenPulseDelayMs);
        st.totalDelayMs = kVenPulseDelayMs;
        st.phase = VenResetPhase::Shutdown;
    } else {
        st.phase = VenResetPhase::Failed;
    }
    if (stateOut) *stateOut = st;
    return okDwl && okVen;
}

// ---- I2C Standby Retry TX & Split RX Helpers --------------------------------------------------------------------------

enum class I2cTransferResult : uint8_t {
    Ok = 0,
    RetryableNack,
    FatalError,
};

struct WriteStats {
    uint32_t attempts = 0;
    uint32_t backoffCount = 0;
    I2cTransferResult finalResult = I2cTransferResult::FatalError;
};

// Validates TX NCI packet (<= 258 B) and writes as a single I2C transfer,
// retrying up to maxRetries (default 5) with 1 ms backoff on standby NACK.
// Ops must provide:
//   I2cTransferResult i2cWrite(const uint8_t* data, size_t len)
//   void delayMs(uint32_t ms)
template <class Ops>
inline I2cTransferResult WriteNciWithStandbyRetry(
    Ops& ops,
    const uint8_t* packet,
    size_t len,
    uint32_t maxRetries = kMaxStandbyRetries,
    WriteStats* statsOut = nullptr) {
    WriteStats stats = {};
    if (!ValidateTxPacket(packet, len) || maxRetries == 0) {
        stats.finalResult = I2cTransferResult::FatalError;
        if (statsOut) *statsOut = stats;
        return I2cTransferResult::FatalError;
    }
    if (maxRetries > kMaxStandbyRetries) maxRetries = kMaxStandbyRetries;

    for (uint32_t attempt = 0; attempt < maxRetries; ++attempt) {
        ++stats.attempts;
        const I2cTransferResult res = ops.i2cWrite(packet, len);
        stats.finalResult = res;
        if (res == I2cTransferResult::Ok || res == I2cTransferResult::FatalError) {
            if (statsOut) *statsOut = stats;
            return res;
        }
        if (attempt + 1 < maxRetries) {
            ops.delayMs(kStandbyBackoffMs);
            ++stats.backoffCount;
        }
    }
    if (statsOut) *statsOut = stats;
    return I2cTransferResult::RetryableNack;
}

// Performs split NXP I2C NCI read: 3-byte header, then payload_len bytes if > 0.
// Ops must provide:
//   bool i2cRead(uint8_t* buf, size_t len)
template <class Ops>
inline bool ReadNciPacketSplit(Ops& ops, SplitRxReassembler& rx) {
    rx.Reset();
    uint8_t hdr[kNciHeaderSize] = {};
    if (!ops.i2cRead(hdr, kNciHeaderSize)) return false;
    if (!rx.FeedHeader(hdr)) return false;
    const size_t payloadLen = rx.ExpectedPayloadLen();
    if (payloadLen > 0) {
        uint8_t payload[kNciMaxPayloadSize] = {};
        if (!ops.i2cRead(payload, payloadLen)) {
            rx.Reset();
            return false;
        }
        if (!rx.FeedPayload(payload, payloadLen)) return false;
    }
    return rx.IsComplete();
}

} // namespace epi::nfc
