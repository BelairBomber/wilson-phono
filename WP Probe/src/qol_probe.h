// QOL probe (test build only): READ-ONLY look at SampQOL 0.5.2 (firmware 1.4.0.8 build).
//
// It never writes, hooks or patches anything. It only:
//   1. asks the dynamic linker whether /tmp/mpcqol.so (SampQOL) is already loaded
//      (RTLD_NOLOAD: it never loads anything),
//   2. checks that it is exactly the mpcqol-1408.so build: four exported function addresses
//      and two runs of machine code must match byte for byte,
//   3. only then calls two of SampQOL's exported one-line getters (padmix_open,
//      padmix_editing, knobfx_slot) and reads five 32/64-bit values that SampQOL keeps for its
//      editor page, after checking they lie inside SampQOL's own mapped memory.
// On any other SampQOL build, or without SampQOL, it reads nothing.
#pragma once
#include <dlfcn.h>
#include <link.h>
#include <cstdint>
#include <cstring>
#include <mutex>

namespace qolprobe {

enum State { kUnknown = 0, kOk = 1, kNone = -1, kOther = -2 };

struct Probe
{
    int state = kUnknown;
    uintptr_t base = 0;
    int (*fnOpen)() = nullptr;
    int (*fnEditing)() = nullptr;
    int (*fnSlot)() = nullptr;

    // offsets inside mpcqol-1408.so
    static constexpr uintptr_t kOpen = 0xf1848, kEditing = 0xf1858, kSlot = 0xc0cb8, kOverlay = 0x927e0;
    static constexpr uintptr_t kFields = 0x1a25680;   // 0x680 0x684 0x688(64) 0x690 0x694
    static constexpr uintptr_t kFieldsEnd = 0x1a25698;

    static int phdrCb(dl_phdr_info* info, size_t, void* data)
    {
        auto* p = static_cast<Probe*>(data);
        if ((uintptr_t)info->dlpi_addr != p->base) return 0;
        for (int i = 0; i < info->dlpi_phnum; ++i)
        {
            const ElfW(Phdr)& ph = info->dlpi_phdr[i];
            if (ph.p_type != PT_LOAD || !(ph.p_flags & PF_W)) continue;
            if (kFields >= ph.p_vaddr && kFieldsEnd <= ph.p_vaddr + ph.p_memsz) return 1;   // found, covered
        }
        return 2;   // found the object, fields not covered
    }

    void init()
    {
        void* h = dlopen("/tmp/mpcqol.so", RTLD_NOW | RTLD_NOLOAD);
        if (h == nullptr) { state = kNone; return; }
        void* o = dlsym(h, "padmix_open");
        void* e = dlsym(h, "padmix_editing");
        void* s = dlsym(h, "knobfx_slot");
        void* ov = dlsym(h, "overlay_update");
        Dl_info di{};
        if (!o || !e || !s || !ov || !dladdr(o, &di) || di.dli_fbase == nullptr) { dlclose(h); state = kOther; return; }
        base = (uintptr_t)di.dli_fbase;
        bool ok = (uintptr_t)o - base == kOpen && (uintptr_t)e - base == kEditing
               && (uintptr_t)s - base == kSlot && (uintptr_t)ov - base == kOverlay;
        if (ok)
        {
            static const uint8_t codeOpen[16] = { 0xa8,0xc9,0x00,0x90,0x08,0xc1,0x0f,0x91,0x00,0xfd,0xdf,0x88,0xc0,0x03,0x5f,0xd6 };
            static const uint8_t codeNote[52] = {
                0x88,0xc9,0x00,0xf0,0x89,0xc9,0x00,0xf0,0x8a,0xc9,0x00,0xf0,0x8b,0xc9,0x00,0xf0,0x01,0x81,0x46,0xb9,
                0x88,0xc9,0x00,0xf0,0x22,0x85,0x46,0xb9,0x44,0x45,0x43,0xf9,0x65,0x91,0x46,0xb9,0x06,0x95,0x46,0xb9,
                0x20,0x00,0x80,0x52,0xe3,0x03,0x1f,0x2a,0x56,0x02,0x00,0x94 };
            ok = std::memcmp((const void*)(base + kOpen), codeOpen, sizeof codeOpen) == 0
              && std::memcmp((const void*)(base + 0xf2d70), codeNote, sizeof codeNote) == 0
              && dl_iterate_phdr(&Probe::phdrCb, this) == 1;
        }
        // the library stays loaded (it is SampQOL itself); drop only the reference we took
        dlclose(h);
        if (!ok) { state = kOther; base = 0; return; }
        fnOpen = (int (*)())o; fnEditing = (int (*)())e; fnSlot = (int (*)())s;
        state = kOk;
    }

    // editor fields: off = 0x680..0x694 inside SampQOL's page at 0x1a25000 (checked in init)
    static constexpr uintptr_t kPage = 0x1a25000;
    uint32_t u32(uintptr_t off) const { return *(const volatile uint32_t*)(base + kPage + off); }
    uint64_t u64(uintptr_t off) const { return *(const volatile uint64_t*)(base + kPage + off); }
};

inline Probe& get()
{
    static Probe p;
    static std::once_flag once;
    std::call_once(once, [] { p.init(); });
    return p;
}

} // namespace qolprobe
