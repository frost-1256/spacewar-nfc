// SPDX-License-Identifier: MIT
// EpiNfc: Open-source Windows 11 ARM64 UMDF 2.x + NfcCx 1.0 client driver
// for NXP PN557 / SNxxx NCI 2.0 controllers over I2C (EpiI2cSpb IC10 1.1).
//
// Zero proprietary firmware blobs or RF tables are bundled; optional RF/TVDD
// configuration blocks may be supplied via Device Parameters registry keys.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#define NOMINMAX
#define UMDF_USING_NTSTATUS
#define RESHUB_USE_HELPER_ROUTINES

#include <ntstatus.h>
#include <windows.h>
#include <wdf.h>
#include <NfcCx.h>
#include <reshub.h>
#include <gpio.h>
#include <acpiioct.h>

#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

#include "../core/nci_core.hxx"

namespace epi::nfc::driver {

// ---- Constants --------------------------------------------------------------------------------------------------------

// ACPI _DSM UUID from Spacewar DSDT Device (NFCD):
// {a2e7f6c4-9638-4485-9f12-6b4e20b60d63}
static constexpr GUID kNfcDsmGuid = {
    0xa2e7f6c4, 0x9638, 0x4485, {0x9f, 0x12, 0x6b, 0x4e, 0x20, 0xb6, 0x0d, 0x63}
};
static constexpr ULONG kNfcDsmRevision = 1;
static constexpr ULONG kNfcDsmFnSetFwMode = 1;     // DWL_REQ (0 = normal NCI, 1 = FW download)
static constexpr ULONG kNfcDsmFnSetPowerMode = 2;  // VEN     (0 = OFF/LOW, 1 = ON/HIGH)

static constexpr ULONG kSpbIoTimeoutMs = 2000;
static constexpr ULONG kAcpiTimeoutMs = 3000;
static constexpr ULONG kSeqCmdTimeoutMs = 500;
static constexpr size_t kMaxRegRfBlocks = 8;

// ---- Lightweight diagnostic logger (LocalService profile, bounded size) -----------------------------------------------

class LogFile {
public:
    void Write(const char* text) {
        std::lock_guard<std::mutex> guard(m_mutex);
        SYSTEMTIME t;
        GetLocalTime(&t);
        char line[320];
        const int size = _snprintf_s(
            line,
            _TRUNCATE,
            "%04u-%02u-%02u %02u:%02u:%02u.%03u [EpiNfc] %s\r\n",
            t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, t.wMilliseconds,
            text);
        OutputDebugStringA(line);

        WCHAR path[MAX_PATH];
        const DWORD length = ExpandEnvironmentStringsW(
            L"%SystemRoot%\\ServiceProfiles\\LocalService\\AppData\\Local\\EpiNfc.log",
            path,
            MAX_PATH);
        if (!length || length > MAX_PATH) return;

        const HANDLE file = CreateFileW(
            path,
            FILE_APPEND_DATA | FILE_READ_ATTRIBUTES,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            nullptr,
            OPEN_ALWAYS,
            FILE_FLAG_OPEN_REPARSE_POINT,
            nullptr);
        if (file == INVALID_HANDLE_VALUE) return;

        LARGE_INTEGER now = {};
        DWORD written = 0;
        if (GetFileSizeEx(file, &now) && now.QuadPart < kMaxSize) {
            WriteFile(file, line, static_cast<DWORD>(size < 0 ? std::strlen(line) : size), &written, nullptr);
        }
        CloseHandle(file);
        if (now.QuadPart >= kMaxSize) DeleteFileW(path);
    }

private:
    static constexpr LONGLONG kMaxSize = 256 * 1024;
    std::mutex m_mutex;
};

// ---- Registry Settings ------------------------------------------------------------------------------------------------

struct Settings {
    bool applyClockConfig = true;
    bool strictVendorConfig = false;
    uint32_t maxStandbyRetries = kMaxStandbyRetries;
    std::vector<uint8_t> extTvddCfg;
    std::vector<std::vector<uint8_t>> rfConfigBlocks;
};

// ---- Device Object ----------------------------------------------------------------------------------------------------

class NfcDevice {
public:
    explicit NfcDevice(WDFDEVICE device) : m_device(device) {}

    ~NfcDevice() {
        CleanupHardwareResources();
        if (m_seqRspEvent) {
            CloseHandle(m_seqRspEvent);
            m_seqRspEvent = nullptr;
        }
    }

    NTSTATUS InitializeObjects() {
        m_seqRspEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!m_seqRspEvent) return STATUS_INSUFFICIENT_RESOURCES;

        WDF_WORKITEM_CONFIG wiCfg;
        WDF_WORKITEM_CONFIG_INIT(&wiCfg, OnSequenceWorkItem);
        wiCfg.AutomaticSerialization = FALSE;

        WDF_OBJECT_ATTRIBUTES wiAttr;
        WDF_OBJECT_ATTRIBUTES_INIT(&wiAttr);
        wiAttr.ParentObject = m_device;

        const NTSTATUS st = WdfWorkItemCreate(&wiCfg, &wiAttr, &m_seqWorkItem);
        if (!NT_SUCCESS(st)) return st;

        return STATUS_SUCCESS;
    }

    NTSTATUS PrepareHardware(WDFCMRESLIST raw, WDFCMRESLIST translated) {
        ReadSettings();

        bool hasI2c = false;
        LARGE_INTEGER i2cConnId = {};
        std::vector<LARGE_INTEGER> gpioConnIds;
        PCM_PARTIAL_RESOURCE_DESCRIPTOR irqRaw = nullptr;
        PCM_PARTIAL_RESOURCE_DESCRIPTOR irqTrans = nullptr;

        const ULONG count = WdfCmResourceListGetCount(translated);
        for (ULONG i = 0; i < count; ++i) {
            const PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(raw, i);
            const PCM_PARTIAL_RESOURCE_DESCRIPTOR t = WdfCmResourceListGetDescriptor(translated, i);
            if (!r || !t) continue;

            if (t->Type == CmResourceTypeConnection) {
                if (t->u.Connection.Class == CM_RESOURCE_CONNECTION_CLASS_SERIAL &&
                    t->u.Connection.Type == CM_RESOURCE_CONNECTION_TYPE_SERIAL_I2C &&
                    !hasI2c) {
                    i2cConnId.LowPart = t->u.Connection.IdLowPart;
                    i2cConnId.HighPart = t->u.Connection.IdHighPart;
                    hasI2c = true;
                } else if (t->u.Connection.Class == CM_RESOURCE_CONNECTION_CLASS_GPIO &&
                           t->u.Connection.Type == CM_RESOURCE_CONNECTION_TYPE_GPIO_IO) {
                    LARGE_INTEGER gid = {};
                    gid.LowPart = t->u.Connection.IdLowPart;
                    gid.HighPart = t->u.Connection.IdHighPart;
                    gpioConnIds.push_back(gid);
                }
            } else if (t->Type == CmResourceTypeInterrupt && !irqTrans) {
                irqRaw = r;
                irqTrans = t;
            }
        }

        if (!hasI2c || !irqTrans) {
            m_log.Write("PrepareHardware failed: missing required I2C SPB or IRQ resource");
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }

        NTSTATUS st = OpenResourceHubTarget(i2cConnId, GENERIC_READ | GENERIC_WRITE, &m_spbTarget);
        if (!NT_SUCCESS(st)) {
            char msg[128];
            _snprintf_s(msg, _TRUNCATE, "Failed to open I2C SPB target (0x%08lX)", static_cast<unsigned long>(st));
            m_log.Write(msg);
            CleanupHardwareResources();
            return st;
        }

        // Optional explicit GpioIo resources in _CRS: [0] = VEN (NFCP), [1] = DWL_REQ (NFCF).
        // When absent (stock Spacewar DSDT), ACPI _DSM (fn 1/2) is used automatically.
        if (gpioConnIds.size() >= 1) {
            st = OpenResourceHubTarget(gpioConnIds[0], GENERIC_WRITE, &m_venGpioTarget);
            if (!NT_SUCCESS(st)) {
                m_log.Write("Optional VEN GpioIo open failed; falling back to ACPI _DSM");
                m_venGpioTarget = nullptr;
            }
        }
        if (gpioConnIds.size() >= 2) {
            st = OpenResourceHubTarget(gpioConnIds[1], GENERIC_WRITE, &m_dwlGpioTarget);
            if (!NT_SUCCESS(st)) {
                m_log.Write("Optional DWL_REQ GpioIo open failed; falling back to ACPI _DSM");
                m_dwlGpioTarget = nullptr;
            }
        }

        // Passive-level UMDF 2.x interrupt for GPIO 41 (Level, ActiveHigh).
        WDF_INTERRUPT_CONFIG ic;
        WDF_INTERRUPT_CONFIG_INIT(&ic, OnInterruptIsr, nullptr);
        ic.InterruptRaw = irqRaw;
        ic.InterruptTranslated = irqTrans;
        ic.PassiveHandling = TRUE;

        st = WdfInterruptCreate(m_device, &ic, WDF_NO_OBJECT_ATTRIBUTES, &m_irq);
        if (!NT_SUCCESS(st)) {
            char msg[128];
            _snprintf_s(msg, _TRUNCATE, "WdfInterruptCreate failed (0x%08lX)", static_cast<unsigned long>(st));
            m_log.Write(msg);
            CleanupHardwareResources();
            return st;
        }

        st = RegisterSequenceHandlers();
        if (!NT_SUCCESS(st)) {
            CleanupHardwareResources();
            return st;
        }

        char msg[160];
        _snprintf_s(
            msg,
            _TRUNCATE,
            "PrepareHardware ok (VEN=%s, DWL=%s, regRfBlocks=%zu)",
            m_venGpioTarget ? "GpioIo" : "ACPI_DSM",
            m_dwlGpioTarget ? "GpioIo" : "ACPI_DSM",
            m_settings.rfConfigBlocks.size());
        m_log.Write(msg);
        return STATUS_SUCCESS;
    }

    NTSTATUS ReleaseHardware() {
        m_rxActive.store(false, std::memory_order_release);
        CancelSequenceWait();
        if (m_seqWorkItem) WdfWorkItemFlush(m_seqWorkItem);
        UnregisterSequenceHandlers();
        CleanupHardwareResources();
        (void)NfcCxDeviceDeinitialize(m_device);
        m_log.Write("ReleaseHardware complete");
        return STATUS_SUCCESS;
    }

    NTSTATUS D0EntryPostInterruptsEnabled() {
        m_rxActive.store(true, std::memory_order_release);
        NFC_CX_HARDWARE_EVENT ev = {};
        ev.HardwareStatus = STATUS_SUCCESS;
        ev.HostAction = HostActionStart;
        const NTSTATUS st = NfcCxHardwareEvent(m_device, &ev);
        if (!NT_SUCCESS(st)) {
            m_rxActive.store(false, std::memory_order_release);
            char msg[128];
            _snprintf_s(msg, _TRUNCATE, "NfcCxHardwareEvent(HostActionStart) failed (0x%08lX)", static_cast<unsigned long>(st));
            m_log.Write(msg);
        }
        return st;
    }

    NTSTATUS D0ExitPreInterruptsDisabled() {
        CancelSequenceWait();
        NFC_CX_HARDWARE_EVENT ev = {};
        ev.HardwareStatus = STATUS_SUCCESS;
        ev.HostAction = HostActionStop;
        const NTSTATUS st = NfcCxHardwareEvent(m_device, &ev);
        m_rxActive.store(false, std::memory_order_release);
        if (m_seqWorkItem) WdfWorkItemFlush(m_seqWorkItem);
        // Ensure VEN is safely driven LOW before leaving D0.
        (void)SetPowerPinsShutdown();
        return st;
    }

    // ---- NfcCx TX Callback --------------------------------------------------------------------------------------------

    void HandleWriteNciPacket(WDFREQUEST request) {
        void* buf = nullptr;
        size_t len = 0;
        NTSTATUS st = WdfRequestRetrieveInputBuffer(request, kNciHeaderSize, &buf, &len);
        if (!NT_SUCCESS(st)) {
            WdfRequestComplete(request, st);
            return;
        }
        const auto* bytes = static_cast<const uint8_t*>(buf);
        if (!ValidateTxPacket(bytes, len)) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }

        size_t bytesWritten = 0;
        st = WritePacketLocked(bytes, len, &bytesWritten);
        WdfRequestCompleteWithInformation(request, st, bytesWritten);
    }

    void HandleDeviceIoControl(WDFREQUEST request, size_t, size_t, ULONG) {
        WdfRequestComplete(request, STATUS_NOT_SUPPORTED);
    }

    // ---- Passive-Level GPIO 41 ISR ------------------------------------------------------------------------------------

    BOOLEAN HandleInterrupt() {
        if (!m_rxActive.load(std::memory_order_acquire) || !m_spbTarget) {
            return FALSE;
        }

        SplitRxReassembler rx;
        bool ok = false;
        {
            std::lock_guard<std::mutex> guard(m_ioLock);
            SpbOps ops{*this};
            ok = ReadNciPacketSplit(ops, rx);
        }

        if (!ok || !rx.IsComplete()) {
            m_log.Write("RX split read failed or malformed NCI header");
            return TRUE;
        }

        const uint8_t* pkt = rx.PacketData();
        const size_t pktLen = rx.PacketSize();
        const NciHeader& hdr = rx.Header();

        // Intercept private vendor command responses during SequenceInitComplete.
        if (TryDeliverSequenceResponse(hdr, pkt, pktLen)) {
            return TRUE;
        }

        // Snoop CORE_RESET_NTF (60 00 ...) to identify PN557 vs SN100T/SN110T and FW rev.
        CoreResetNtf ntf;
        if (DecodeCoreResetNtf(pkt, pktLen, ntf)) {
            m_lastResetNtf = ntf;
            m_hasResetNtf = true;
            char msg[192];
            _snprintf_s(
                msg,
                _TRUNCATE,
                "CORE_RESET_NTF: chip=%s nci=0x%02X mfg=0x%02X hw=0x%02X rom=0x%02X fw=%02X.%02X trig=%u cfg=%u",
                ChipFamilyName(ntf.chipFamily),
                ntf.nciVersion,
                ntf.mfgId,
                ntf.hwVersion,
                ntf.romVersion,
                ntf.fwMajor,
                ntf.fwMinor,
                ntf.trigger,
                ntf.configStatus);
            m_log.Write(msg);
        }

        // Snoop RF_INTF_ACTIVATED_NTF (61 05) and RF_DEACTIVATE_NTF (61 06) — protocol metadata ONLY, never UIDs/payloads!
        if (hdr.IsNotification() && hdr.gidOrConnId == static_cast<uint8_t>(NciGid::Rf)) {
            if (hdr.oid == 0x05 && hdr.payloadLen >= 4) {
                char msg[128];
                _snprintf_s(
                    msg,
                    _TRUNCATE,
                    "RF_INTF_ACTIVATED_NTF: id=%u intf=0x%02X proto=0x%02X techMode=0x%02X",
                    pkt[3], pkt[4], pkt[5], pkt[6]);
                m_log.Write(msg);
            } else if (hdr.oid == 0x06 && hdr.payloadLen >= 2) {
                char msg[96];
                _snprintf_s(
                    msg,
                    _TRUNCATE,
                    "RF_DEACTIVATE_NTF: type=0x%02X reason=0x%02X",
                    pkt[3], pkt[4]);
                m_log.Write(msg);
            }
        }

        // Forward complete reassembled NCI packet to NfcCx (NfcCx does not retain WDFMEMORY).
        WDFMEMORY mem = nullptr;
        void* memBuf = nullptr;
        NTSTATUS st = WdfMemoryCreate(WDF_NO_OBJECT_ATTRIBUTES, NonPagedPoolNx, 0, pktLen, &mem, &memBuf);
        if (NT_SUCCESS(st) && mem && memBuf) {
            std::memcpy(memBuf, pkt, pktLen);
            st = NfcCxNciReadNotification(m_device, mem);
            WdfObjectDelete(mem);
            if (!NT_SUCCESS(st)) {
                char msg[128];
                _snprintf_s(msg, _TRUNCATE, "NfcCxNciReadNotification failed (0x%08lX)", static_cast<unsigned long>(st));
                m_log.Write(msg);
            }
        }
        return TRUE;
    }

    // ---- NfcCx Sequence Handlers --------------------------------------------------------------------------------------

    void EnqueueSequence(
        NFC_CX_SEQUENCE seq,
        PFN_NFC_CX_SEQUENCE_COMPLETION_ROUTINE completion,
        WDFCONTEXT context) {
        {
            std::lock_guard<std::mutex> guard(m_seqStateLock);
            m_pendingSeq = seq;
            m_pendingSeqCompletion = completion;
            m_pendingSeqContext = context;
        }
        WdfWorkItemEnqueue(m_seqWorkItem);
    }

    void RunSequenceWorkItem() {
        NFC_CX_SEQUENCE seq = SequenceMaximum;
        PFN_NFC_CX_SEQUENCE_COMPLETION_ROUTINE completion = nullptr;
        WDFCONTEXT context = nullptr;
        {
            std::lock_guard<std::mutex> guard(m_seqStateLock);
            seq = m_pendingSeq;
            completion = m_pendingSeqCompletion;
            context = m_pendingSeqContext;
            m_pendingSeqCompletion = nullptr;
            m_pendingSeqContext = nullptr;
        }
        if (!completion) return;

        NTSTATUS status = STATUS_SUCCESS;
        ULONG flags = 0;

        switch (seq) {
        case SequencePreInit:
            status = HandleSequencePreInit();
            break;
        case SequenceInitComplete:
            status = HandleSequenceInitComplete();
            break;
        case SequencePreShutdown:
            status = HandleSequencePreShutdown();
            break;
        default:
            status = STATUS_SUCCESS;
            break;
        }

        completion(m_device, status, flags, context);
    }

private:
    struct PinOps {
        NfcDevice& self;
        bool setDwlReq(bool high) { return self.SetDwlPin(high); }
        bool setVen(bool high) { return self.SetVenPin(high); }
        void delayMs(uint32_t ms) { Sleep(ms); }
    };

    struct SpbOps {
        NfcDevice& self;
        I2cTransferResult i2cWrite(const uint8_t* data, size_t len) {
            return self.RawSpbWrite(data, len);
        }
        bool i2cRead(uint8_t* buf, size_t len) {
            return self.RawSpbRead(buf, len);
        }
        void delayMs(uint32_t ms) { Sleep(ms); }
    };

    NTSTATUS RegisterSequenceHandlers() {
        NTSTATUS st = NfcCxRegisterSequenceHandler(m_device, SequencePreInit, OnSequenceHandler);
        if (!NT_SUCCESS(st)) return st;
        m_regPreInit = true;

        st = NfcCxRegisterSequenceHandler(m_device, SequenceInitComplete, OnSequenceHandler);
        if (!NT_SUCCESS(st)) return st;
        m_regInitComplete = true;

        st = NfcCxRegisterSequenceHandler(m_device, SequencePreShutdown, OnSequenceHandler);
        if (!NT_SUCCESS(st)) return st;
        m_regPreShutdown = true;

        return STATUS_SUCCESS;
    }

    void UnregisterSequenceHandlers() {
        if (m_regPreShutdown) {
            (void)NfcCxUnregisterSequenceHandler(m_device, SequencePreShutdown);
            m_regPreShutdown = false;
        }
        if (m_regInitComplete) {
            (void)NfcCxUnregisterSequenceHandler(m_device, SequenceInitComplete);
            m_regInitComplete = false;
        }
        if (m_regPreInit) {
            (void)NfcCxUnregisterSequenceHandler(m_device, SequencePreInit);
            m_regPreInit = false;
        }
    }

    void CleanupHardwareResources() {
        if (m_irq) {
            WdfObjectDelete(m_irq);
            m_irq = nullptr;
        }
        CloseTarget(m_dwlGpioTarget);
        CloseTarget(m_venGpioTarget);
        CloseTarget(m_spbTarget);
    }

    static void CloseTarget(WDFIOTARGET& target) {
        if (!target) return;
        WdfIoTargetClose(target);
        WdfObjectDelete(target);
        target = nullptr;
    }

    NTSTATUS OpenResourceHubTarget(LARGE_INTEGER connId, ACCESS_MASK access, WDFIOTARGET* outTarget) {
        *outTarget = nullptr;
        WCHAR pathBuf[RESOURCE_HUB_PATH_CHARS] = {};
        UNICODE_STRING path = {};
        path.Buffer = pathBuf;
        path.Length = 0;
        path.MaximumLength = sizeof(pathBuf);

        NTSTATUS st = RESOURCE_HUB_CREATE_PATH_FROM_ID(&path, connId.LowPart, connId.HighPart);
        if (!NT_SUCCESS(st)) return st;

        WDF_OBJECT_ATTRIBUTES attr;
        WDF_OBJECT_ATTRIBUTES_INIT(&attr);
        attr.ParentObject = m_device;

        WDFIOTARGET target = nullptr;
        st = WdfIoTargetCreate(m_device, &attr, &target);
        if (!NT_SUCCESS(st)) return st;

        WDF_IO_TARGET_OPEN_PARAMS openParams;
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &path, access);
        openParams.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;

        st = WdfIoTargetOpen(target, &openParams);
        if (!NT_SUCCESS(st)) {
            WdfObjectDelete(target);
            return st;
        }
        *outTarget = target;
        return STATUS_SUCCESS;
    }

    // ---- VEN / DWL_REQ Control (GpioIo if present in _CRS, else ACPI _DSM) --------------------------------------------

    bool WriteGpioPin(WDFIOTARGET target, bool high) {
        if (!target) return false;
        BYTE val = high ? 1 : 0;
        WDF_MEMORY_DESCRIPTOR inDesc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &val, sizeof(val));

        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(kSpbIoTimeoutMs));

        ULONG_PTR bytes = 0;
        const NTSTATUS st = WdfIoTargetSendIoctlSynchronously(
            target, nullptr, IOCTL_GPIO_WRITE_PINS, &inDesc, nullptr, &opts, &bytes);
        return NT_SUCCESS(st);
    }

    bool EvalAcpiDsmInt(ULONG fnIndex, ULONG intArg) {
        // Layout: ACPI_EVAL_INPUT_BUFFER_COMPLEX + 4 arguments:
        //   Arg0: BUFFER (16 B GUID)          -> 4 + 16 = 20 B
        //   Arg1: INTEGER (revision = 1)      -> 4 + 4  = 8 B
        //   Arg2: INTEGER (function index)    -> 4 + 4  = 8 B
        //   Arg3: PACKAGE { INTEGER(intArg) } -> 4 + 8  = 12 B
        alignas(ULONG) uint8_t inBuf[sizeof(ACPI_EVAL_INPUT_BUFFER_COMPLEX) + 64] = {};
        auto* complex = reinterpret_cast<PACPI_EVAL_INPUT_BUFFER_COMPLEX>(inBuf);
        complex->Signature = ACPI_EVAL_INPUT_BUFFER_COMPLEX_SIGNATURE;
        complex->MethodName[0] = '_';
        complex->MethodName[1] = 'D';
        complex->MethodName[2] = 'S';
        complex->MethodName[3] = 'M';
        complex->ArgumentCount = 4;

        uint8_t* p = reinterpret_cast<uint8_t*>(&complex->Argument[0]);

        // Arg0: UUID buffer (16 bytes)
        auto* a0 = reinterpret_cast<PACPI_METHOD_ARGUMENT>(p);
        a0->Type = ACPI_METHOD_ARGUMENT_BUFFER;
        a0->DataLength = sizeof(GUID);
        std::memcpy(a0->Data, &kNfcDsmGuid, sizeof(GUID));
        p += FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + sizeof(GUID);

        // Arg1: Revision (INTEGER)
        auto* a1 = reinterpret_cast<PACPI_METHOD_ARGUMENT>(p);
        a1->Type = ACPI_METHOD_ARGUMENT_INTEGER;
        a1->DataLength = sizeof(ULONG);
        a1->Argument = kNfcDsmRevision;
        p += FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + sizeof(ULONG);

        // Arg2: Function index (INTEGER)
        auto* a2 = reinterpret_cast<PACPI_METHOD_ARGUMENT>(p);
        a2->Type = ACPI_METHOD_ARGUMENT_INTEGER;
        a2->DataLength = sizeof(ULONG);
        a2->Argument = fnIndex;
        p += FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + sizeof(ULONG);

        // Arg3: Package containing one INTEGER element
        constexpr USHORT kNestedArgSize = static_cast<USHORT>(FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + sizeof(ULONG));
        auto* a3 = reinterpret_cast<PACPI_METHOD_ARGUMENT>(p);
        a3->Type = ACPI_METHOD_ARGUMENT_PACKAGE;
        a3->DataLength = kNestedArgSize;
        auto* nested = reinterpret_cast<PACPI_METHOD_ARGUMENT>(a3->Data);
        nested->Type = ACPI_METHOD_ARGUMENT_INTEGER;
        nested->DataLength = sizeof(ULONG);
        nested->Argument = intArg;
        p += FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + kNestedArgSize;

        const ULONG totalSize = static_cast<ULONG>(p - inBuf);
        complex->Size = totalSize;

        alignas(ULONG) uint8_t outBuf[sizeof(ACPI_EVAL_OUTPUT_BUFFER) + 32] = {};
        WDF_MEMORY_DESCRIPTOR inDesc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, inBuf, totalSize);
        WDF_MEMORY_DESCRIPTOR outDesc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, sizeof(outBuf));

        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(kAcpiTimeoutMs));

        ULONG_PTR bytesReturned = 0;
        const NTSTATUS st = WdfIoTargetSendIoctlSynchronously(
            WdfDeviceGetIoTarget(m_device),
            nullptr,
            IOCTL_ACPI_EVAL_METHOD,
            &inDesc,
            &outDesc,
            &opts,
            &bytesReturned);
        if (!NT_SUCCESS(st)) {
            char msg[128];
            _snprintf_s(
                msg,
                _TRUNCATE,
                "ACPI _DSM(fn=%lu, arg=%lu) failed (0x%08lX)",
                static_cast<unsigned long>(fnIndex),
                static_cast<unsigned long>(intArg),
                static_cast<unsigned long>(st));
            m_log.Write(msg);
            return false;
        }
        return true;
    }

    bool SetVenPin(bool high) {
        if (m_venGpioTarget) return WriteGpioPin(m_venGpioTarget, high);
        return EvalAcpiDsmInt(kNfcDsmFnSetPowerMode, high ? 1u : 0u);
    }

    bool SetDwlPin(bool high) {
        if (m_dwlGpioTarget) return WriteGpioPin(m_dwlGpioTarget, high);
        return EvalAcpiDsmInt(kNfcDsmFnSetFwMode, high ? 1u : 0u);
    }

    bool SetPowerPinsShutdown() {
        PinOps ops{*this};
        VenResetState st = {};
        return ExecuteVenShutdown(ops, &st);
    }

    // ---- Low-Level SPB I2C Transport ----------------------------------------------------------------------------------

    I2cTransferResult RawSpbWrite(const uint8_t* data, size_t len) {
        if (!m_spbTarget || !data || len == 0 || len > kNciMaxPacketSize) {
            return I2cTransferResult::FatalError;
        }
        WDF_MEMORY_DESCRIPTOR desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&desc, const_cast<uint8_t*>(data), static_cast<ULONG>(len));

        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(kSpbIoTimeoutMs));

        ULONG_PTR written = 0;
        const NTSTATUS st = WdfIoTargetSendWriteSynchronously(
            m_spbTarget, nullptr, &desc, nullptr, &opts, &written);
        if (NT_SUCCESS(st) && written == len) return I2cTransferResult::Ok;
        if (st == STATUS_NO_SUCH_DEVICE || st == STATUS_RETRY || st == STATUS_DEVICE_BUSY) {
            return I2cTransferResult::RetryableNack;
        }
        return I2cTransferResult::FatalError;
    }

    bool RawSpbRead(uint8_t* buf, size_t len) {
        if (!m_spbTarget || !buf || len == 0 || len > kNciMaxPayloadSize) return false;

        WDF_MEMORY_DESCRIPTOR desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&desc, buf, static_cast<ULONG>(len));

        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(kSpbIoTimeoutMs));

        ULONG_PTR bytesRead = 0;
        const NTSTATUS st = WdfIoTargetSendReadSynchronously(
            m_spbTarget, nullptr, &desc, nullptr, &opts, &bytesRead);
        return NT_SUCCESS(st) && bytesRead == len;
    }

    NTSTATUS WritePacketLocked(const uint8_t* bytes, size_t len, size_t* bytesWrittenOut) {
        if (bytesWrittenOut) *bytesWrittenOut = 0;
        std::lock_guard<std::mutex> guard(m_ioLock);
        SpbOps ops{*this};
        WriteStats stats = {};
        const I2cTransferResult res = WriteNciWithStandbyRetry(
            ops, bytes, len, m_settings.maxStandbyRetries, &stats);
        if (res == I2cTransferResult::Ok) {
            if (bytesWrittenOut) *bytesWrittenOut = len;
            return STATUS_SUCCESS;
        }
        return (res == I2cTransferResult::RetryableNack) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
    }

    // ---- Sequence Implementations -------------------------------------------------------------------------------------

    NTSTATUS HandleSequencePreInit() {
        PinOps ops{*this};
        VenResetState st = {};
        if (!ExecuteVenReset(ops, &st)) {
            m_log.Write("SequencePreInit: VEN hard-reset failed");
            return STATUS_DEVICE_POWER_FAILURE;
        }
        m_log.Write("SequencePreInit: VEN hard-reset complete (DWL_REQ=0, VEN 1->0->1)");
        return STATUS_SUCCESS;
    }

    NTSTATUS TransactSequenceCommand(
        const uint8_t* cmd,
        size_t cmdLen,
        uint8_t expectGid,
        uint8_t expectOid,
        uint8_t* rspBuf,
        size_t rspCap,
        size_t& rspLenOut) {
        rspLenOut = 0;
        {
            std::lock_guard<std::mutex> guard(m_seqRspLock);
            m_awaitingSeqRsp = true;
            m_seqExpectGid = expectGid;
            m_seqExpectOid = expectOid;
            m_seqRspLen = 0;
            ResetEvent(m_seqRspEvent);
        }

        size_t written = 0;
        NTSTATUS st = WritePacketLocked(cmd, cmdLen, &written);
        if (!NT_SUCCESS(st)) {
            CancelSequenceWait();
            return st;
        }

        const DWORD waitRes = WaitForSingleObject(m_seqRspEvent, kSeqCmdTimeoutMs);
        {
            std::lock_guard<std::mutex> guard(m_seqRspLock);
            m_awaitingSeqRsp = false;
            if (waitRes != WAIT_OBJECT_0 || m_seqRspLen == 0) {
                return STATUS_IO_TIMEOUT;
            }
            if (m_seqRspLen > rspCap) return STATUS_BUFFER_TOO_SMALL;
            std::memcpy(rspBuf, m_seqRspBuf, m_seqRspLen);
            rspLenOut = m_seqRspLen;
        }
        return STATUS_SUCCESS;
    }

    bool TryDeliverSequenceResponse(const NciHeader& hdr, const uint8_t* pkt, size_t pktLen) {
        std::lock_guard<std::mutex> guard(m_seqRspLock);
        if (!m_awaitingSeqRsp) return false;
        if (!hdr.IsResponse() || hdr.gidOrConnId != m_seqExpectGid || hdr.oid != m_seqExpectOid) {
            return false;
        }
        if (pktLen <= sizeof(m_seqRspBuf)) {
            std::memcpy(m_seqRspBuf, pkt, pktLen);
            m_seqRspLen = pktLen;
        }
        m_awaitingSeqRsp = false;
        SetEvent(m_seqRspEvent);
        return true;
    }

    void CancelSequenceWait() {
        std::lock_guard<std::mutex> guard(m_seqRspLock);
        m_awaitingSeqRsp = false;
        m_seqRspLen = 0;
        if (m_seqRspEvent) SetEvent(m_seqRspEvent);
    }

    NTSTATUS HandleSequenceInitComplete() {
        if (!m_settings.applyClockConfig && m_settings.extTvddCfg.empty() && m_settings.rfConfigBlocks.empty()) {
            m_log.Write("SequenceInitComplete: no vendor config requested");
            return STATUS_SUCCESS;
        }

        // Step 1: Unlock NXP proprietary extensions (NXP_ACT_PROP_EXTN: 2F 02 00).
        uint8_t propCmd[3] = {};
        const size_t propLen = BuildNxpActPropExtnCmd(propCmd);
        uint8_t rsp[kNciMaxPacketSize] = {};
        size_t rspLen = 0;

        NTSTATUS st = TransactSequenceCommand(
            propCmd,
            propLen,
            static_cast<uint8_t>(NciGid::Proprietary),
            static_cast<uint8_t>(NxpPropOid::ActPropExtn),
            rsp,
            sizeof(rsp),
            rspLen);
        uint8_t nciStatus = 0xFF;
        if (!NT_SUCCESS(st) || !DecodeNxpActPropExtnRsp(rsp, rspLen, nciStatus) || nciStatus != kStatusOk) {
            char msg[128];
            _snprintf_s(
                msg,
                _TRUNCATE,
                "SequenceInitComplete: NXP_ACT_PROP_EXTN failed (nt=0x%08lX nci=0x%02X)",
                static_cast<unsigned long>(st),
                nciStatus);
            m_log.Write(msg);
            return m_settings.strictVendorConfig ? STATUS_IO_DEVICE_ERROR : STATUS_SUCCESS;
        }

        // Step 2: Apply clean PLL 19.2 MHz clock (+ optional registry TVDD A0 0E).
        CoreSetConfigBuilder cfg;
        if (m_settings.applyClockConfig) {
            (void)cfg.AddNxpPll19_2MHzClock();
        }
        if (!m_settings.extTvddCfg.empty()) {
            (void)cfg.AddNxpExtTvdd(m_settings.extTvddCfg.data(), m_settings.extTvddCfg.size());
        }
        if (!cfg.Empty()) {
            st = TransactSequenceCommand(
                cfg.Data(),
                cfg.Size(),
                static_cast<uint8_t>(NciGid::Core),
                static_cast<uint8_t>(NciCoreOid::SetConfig),
                rsp,
                sizeof(rsp),
                rspLen);
            uint8_t badCount = 0;
            if (!NT_SUCCESS(st) || !DecodeCoreSetConfigRsp(rsp, rspLen, nciStatus, &badCount) || nciStatus != kStatusOk) {
                char msg[128];
                _snprintf_s(
                    msg,
                    _TRUNCATE,
                    "SequenceInitComplete: clock/TVDD CORE_SET_CONFIG failed (nt=0x%08lX nci=0x%02X bad=%u)",
                    static_cast<unsigned long>(st),
                    nciStatus,
                    badCount);
                m_log.Write(msg);
                if (m_settings.strictVendorConfig) return STATUS_IO_DEVICE_ERROR;
            }
        }

        // Step 3: Apply any optional validated registry-supplied RF config blocks (RfConfig0..7).
        for (size_t idx = 0; idx < m_settings.rfConfigBlocks.size(); ++idx) {
            const auto& blk = m_settings.rfConfigBlocks[idx];
            st = TransactSequenceCommand(
                blk.data(),
                blk.size(),
                static_cast<uint8_t>(NciGid::Core),
                static_cast<uint8_t>(NciCoreOid::SetConfig),
                rsp,
                sizeof(rsp),
                rspLen);
            uint8_t badCount = 0;
            if (!NT_SUCCESS(st) || !DecodeCoreSetConfigRsp(rsp, rspLen, nciStatus, &badCount) || nciStatus != kStatusOk) {
                char msg[128];
                _snprintf_s(
                    msg,
                    _TRUNCATE,
                    "SequenceInitComplete: RfConfig%zu failed (nt=0x%08lX nci=0x%02X bad=%u)",
                    idx,
                    static_cast<unsigned long>(st),
                    nciStatus,
                    badCount);
                m_log.Write(msg);
                if (m_settings.strictVendorConfig) return STATUS_IO_DEVICE_ERROR;
            }
        }

        m_log.Write("SequenceInitComplete: NXP extension + config applied");
        return STATUS_SUCCESS;
    }

    NTSTATUS HandleSequencePreShutdown() {
        (void)SetPowerPinsShutdown();
        m_log.Write("SequencePreShutdown: VEN driven LOW");
        return STATUS_SUCCESS;
    }

    // ---- Registry Settings Reader -------------------------------------------------------------------------------------

    void ReadSettings() {
        m_settings = Settings();
        WDFKEY key = nullptr;
        if (!NT_SUCCESS(WdfDeviceOpenRegistryKey(
                m_device, PLUGPLAY_REGKEY_DEVICE, KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &key))) {
            return;
        }

        auto queryUlong = [&](PCWSTR name, ULONG fallback) -> ULONG {
            UNICODE_STRING valueName;
            RtlInitUnicodeString(&valueName, name);
            ULONG v = 0;
            return NT_SUCCESS(WdfRegistryQueryULong(key, &valueName, &v)) ? v : fallback;
        };

        m_settings.applyClockConfig = queryUlong(L"ApplyClockConfig", 1) != 0;
        m_settings.strictVendorConfig = queryUlong(L"StrictVendorConfig", 0) != 0;
        const ULONG retries = queryUlong(L"MaxStandbyRetries", kMaxStandbyRetries);
        m_settings.maxStandbyRetries = (retries >= 1 && retries <= kMaxStandbyRetries) ? retries : kMaxStandbyRetries;

        auto queryBinary = [&](PCWSTR name, std::vector<uint8_t>& out, size_t maxBytes) -> bool {
            UNICODE_STRING valueName;
            RtlInitUnicodeString(&valueName, name);
            ULONG type = 0;
            ULONG needed = 0;
            NTSTATUS st = WdfRegistryQueryValue(key, &valueName, 0, nullptr, &needed, &type);
            if (st != STATUS_BUFFER_OVERFLOW || type != REG_BINARY || needed == 0 || needed > maxBytes) {
                return false;
            }
            out.resize(needed);
            st = WdfRegistryQueryValue(key, &valueName, needed, out.data(), &needed, &type);
            if (!NT_SUCCESS(st) || needed != out.size()) {
                out.clear();
                return false;
            }
            return true;
        };

        (void)queryBinary(L"ExtTvddCfg", m_settings.extTvddCfg, 32);

        for (size_t i = 0; i < kMaxRegRfBlocks; ++i) {
            WCHAR name[32];
            _snwprintf_s(name, _TRUNCATE, L"RfConfig%zu", i);
            std::vector<uint8_t> blk;
            if (!queryBinary(name, blk, kNciMaxPacketSize)) continue;
            if (ValidateRawCoreSetConfigCmd(blk.data(), blk.size())) {
                m_settings.rfConfigBlocks.push_back(std::move(blk));
            } else {
                char msg[96];
                _snprintf_s(msg, _TRUNCATE, "Ignoring invalid registry block RfConfig%zu", i);
                m_log.Write(msg);
            }
        }

        WdfRegistryClose(key);
    }

    // ---- Static WDF/NfcCx Trampolines ---------------------------------------------------------------------------------

    static BOOLEAN OnInterruptIsr(WDFINTERRUPT interrupt, ULONG) {
        auto* self = FromDevice(WdfInterruptGetDevice(interrupt));
        return self ? self->HandleInterrupt() : FALSE;
    }

    static VOID OnSequenceHandler(
        WDFDEVICE device,
        NFC_CX_SEQUENCE sequence,
        PFN_NFC_CX_SEQUENCE_COMPLETION_ROUTINE completionRoutine,
        WDFCONTEXT completionContext) {
        auto* self = FromDevice(device);
        if (!self) {
            if (completionRoutine) completionRoutine(device, STATUS_INVALID_DEVICE_STATE, 0, completionContext);
            return;
        }
        self->EnqueueSequence(sequence, completionRoutine, completionContext);
    }

    static VOID OnSequenceWorkItem(WDFWORKITEM workItem) {
        auto* self = FromDevice(static_cast<WDFDEVICE>(WdfWorkItemGetParentObject(workItem)));
        if (self) self->RunSequenceWorkItem();
    }

    static NfcDevice* FromDevice(WDFDEVICE device);

    WDFDEVICE m_device = nullptr;
    LogFile m_log;
    Settings m_settings;

    WDFIOTARGET m_spbTarget = nullptr;
    WDFIOTARGET m_venGpioTarget = nullptr;
    WDFIOTARGET m_dwlGpioTarget = nullptr;
    WDFINTERRUPT m_irq = nullptr;
    WDFWORKITEM m_seqWorkItem = nullptr;

    std::mutex m_ioLock;
    std::atomic<bool> m_rxActive{false};

    bool m_regPreInit = false;
    bool m_regInitComplete = false;
    bool m_regPreShutdown = false;

    std::mutex m_seqStateLock;
    NFC_CX_SEQUENCE m_pendingSeq = SequenceMaximum;
    PFN_NFC_CX_SEQUENCE_COMPLETION_ROUTINE m_pendingSeqCompletion = nullptr;
    WDFCONTEXT m_pendingSeqContext = nullptr;

    std::mutex m_seqRspLock;
    HANDLE m_seqRspEvent = nullptr;
    bool m_awaitingSeqRsp = false;
    uint8_t m_seqExpectGid = 0;
    uint8_t m_seqExpectOid = 0;
    uint8_t m_seqRspBuf[kNciMaxPacketSize] = {};
    size_t m_seqRspLen = 0;

    bool m_hasResetNtf = false;
    CoreResetNtf m_lastResetNtf = {};
};

struct DeviceContext {
    NfcDevice* impl;
};
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DeviceContext, GetDeviceContext)

NfcDevice* NfcDevice::FromDevice(WDFDEVICE device) {
    if (!device) return nullptr;
    auto* ctx = GetDeviceContext(device);
    return ctx ? ctx->impl : nullptr;
}

// ---- WDF / NfcCx Entry Callbacks --------------------------------------------------------------------------------------

template <class Fn>
NTSTATUS Guard(Fn&& fn) {
    try {
        return fn();
    } catch (const std::exception&) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
}

VOID OnWriteNciPacket(WDFDEVICE device, WDFREQUEST request) {
    auto* ctx = GetDeviceContext(device);
    if (!ctx || !ctx->impl) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_STATE);
        return;
    }
    ctx->impl->HandleWriteNciPacket(request);
}

VOID OnDeviceIoControl(WDFDEVICE device, WDFREQUEST request, size_t outLen, size_t inLen, ULONG ioctl) {
    auto* ctx = GetDeviceContext(device);
    if (!ctx || !ctx->impl) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_STATE);
        return;
    }
    ctx->impl->HandleDeviceIoControl(request, outLen, inLen, ioctl);
}

NTSTATUS OnPrepareHardware(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    return Guard([&] {
        return GetDeviceContext(device)->impl->PrepareHardware(raw, translated);
    });
}

NTSTATUS OnReleaseHardware(WDFDEVICE device, WDFCMRESLIST) {
    return Guard([&] {
        return GetDeviceContext(device)->impl->ReleaseHardware();
    });
}

NTSTATUS OnD0EntryPostInterruptsEnabled(WDFDEVICE device, WDF_POWER_DEVICE_STATE) {
    return Guard([&] {
        return GetDeviceContext(device)->impl->D0EntryPostInterruptsEnabled();
    });
}

NTSTATUS OnD0ExitPreInterruptsDisabled(WDFDEVICE device, WDF_POWER_DEVICE_STATE) {
    return Guard([&] {
        return GetDeviceContext(device)->impl->D0ExitPreInterruptsDisabled();
    });
}

VOID OnDeviceCleanup(WDFOBJECT object) {
    auto* ctx = GetDeviceContext(object);
    if (ctx && ctx->impl) {
        delete ctx->impl;
        ctx->impl = nullptr;
    }
}

NTSTATUS OnDeviceAdd(WDFDRIVER, PWDFDEVICE_INIT deviceInit) {
    NFC_CX_CLIENT_CONFIG nfcCfg;
    NFC_CX_CLIENT_CONFIG_INIT(&nfcCfg, NFC_CX_TRANSPORT_I2C);
    nfcCfg.DriverFlags = NFC_CX_DRIVER_DISABLE_NFCEE_DISCOVERY |
                         NFC_CX_DRIVER_ISODEP_RNAK_PRESENCE_CHK_SUPPORTED;
    nfcCfg.EvtNfcCxWriteNciPacket = OnWriteNciPacket;
    nfcCfg.EvtNfcCxDeviceIoControl = OnDeviceIoControl;

    NTSTATUS st = NfcCxDeviceInitConfig(deviceInit, &nfcCfg);
    if (!NT_SUCCESS(st)) return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnpPower;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpPower);
    pnpPower.EvtDevicePrepareHardware = OnPrepareHardware;
    pnpPower.EvtDeviceReleaseHardware = OnReleaseHardware;
    pnpPower.EvtDeviceD0EntryPostInterruptsEnabled = OnD0EntryPostInterruptsEnabled;
    pnpPower.EvtDeviceD0ExitPreInterruptsDisabled = OnD0ExitPreInterruptsDisabled;
    WdfDeviceInitSetPnpPowerEventCallbacks(deviceInit, &pnpPower);

    WDF_OBJECT_ATTRIBUTES devAttr;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&devAttr, DeviceContext);
    devAttr.EvtCleanupCallback = OnDeviceCleanup;

    WDFDEVICE device = nullptr;
    st = WdfDeviceCreate(&deviceInit, &devAttr, &device);
    if (!NT_SUCCESS(st)) return st;

    auto* ctx = GetDeviceContext(device);
    ctx->impl = nullptr;
    st = Guard([&] {
        ctx->impl = new NfcDevice(device);
        return ctx->impl->InitializeObjects();
    });
    if (!NT_SUCCESS(st)) return st;

    return NfcCxDeviceInitialize(device);
}

} // namespace epi::nfc::driver

extern "C" DRIVER_INITIALIZE DriverEntry;
extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT driverObject, PUNICODE_STRING registryPath) {
    WDF_DRIVER_CONFIG cfg;
    WDF_DRIVER_CONFIG_INIT(&cfg, epi::nfc::driver::OnDeviceAdd);
    return WdfDriverCreate(driverObject, registryPath, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
}
