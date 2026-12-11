// SPDX-License-Identifier: BSD-2-Clause-Patent
// Portable C++17 core helpers for `tb376fc-e2e-probe` (line sanitizer, sysctl emitter,
// iOS 27 JSON .ips CrashReporter parser, Darwin BSD PF_ROUTE default-gateway parser).
#include "Tb376fcCameraDiagCore.h"

#include <cctype>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>

#if defined(__APPLE__)
#include <sys/sysctl.h>
#endif

namespace {

static void copy_str_trunc(char *dst, size_t cap, const std::string &src) {
    if (!dst || cap == 0u) return;
    size_t n = src.size();
    if (n >= cap) n = cap - 1u;
    if (n > 0u) std::memcpy(dst, src.data(), n);
    dst[n] = '\0';
}

static void skip_ws(const char *s, size_t len, size_t &pos) {
    while (pos < len && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r' || s[pos] == '\n')) {
        ++pos;
    }
}

// Parse a JSON string starting at opening '"' (pos advanced past closing '"').
static bool parse_json_string(const char *s, size_t len, size_t &pos, std::string &out) {
    skip_ws(s, len, pos);
    if (pos >= len || s[pos] != '"') return false;
    ++pos;
    out.clear();
    while (pos < len) {
        char c = s[pos++];
        if (c == '"') return true;
        if (c == '\\') {
            if (pos >= len) return false;
            char e = s[pos++];
            switch (e) {
                case '"':  out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/':  out.push_back('/'); break;
                case 'n':  out.push_back(' '); break;
                case 'r':  out.push_back(' '); break;
                case 't':  out.push_back(' '); break;
                case 'u':
                    if (pos + 4u <= len) {
                        pos += 4u;
                        out.push_back('?');
                    }
                    break;
                default:
                    out.push_back(e);
                    break;
            }
        } else {
            out.push_back((c >= 0x20 && c <= 0x7e) ? c : ' ');
        }
        if (out.size() > 512u) {
            // Keep scanning to closing quote without unbounded allocation
            while (pos < len) {
                char ch = s[pos++];
                if (ch == '\\' && pos < len) {
                    ++pos;
                } else if (ch == '"') {
                    return true;
                }
            }
            return false;
        }
    }
    return false;
}

static bool parse_json_uint64(const char *s, size_t len, size_t &pos, uint64_t &out) {
    skip_ws(s, len, pos);
    if (pos >= len || !std::isdigit(static_cast<unsigned char>(s[pos]))) return false;
    uint64_t v = 0u;
    while (pos < len && std::isdigit(static_cast<unsigned char>(s[pos]))) {
        v = v * 10u + static_cast<uint64_t>(s[pos++] - '0');
    }
    out = v;
    return true;
}

// Find a matching closing bracket/brace starting at s[start] == open_ch, respecting strings.
static size_t find_matching_delim(const char *s, size_t len, size_t start, char open_ch, char close_ch) {
    if (start >= len || s[start] != open_ch) return len;
    int depth = 0;
    bool in_str = false;
    for (size_t i = start; i < len; ++i) {
        char c = s[i];
        if (in_str) {
            if (c == '\\') {
                if (i + 1u < len) ++i;
            } else if (c == '"') {
                in_str = false;
            }
        } else {
            if (c == '"') {
                in_str = true;
            } else if (c == open_ch) {
                ++depth;
            } else if (c == close_ch) {
                --depth;
                if (depth == 0) return i;
            }
        }
    }
    return len;
}

// Find `"key" :` within [range_start, range_end) at nesting depth 1 inside an object.
static bool find_object_key(const char *s, size_t range_start, size_t range_end,
                            const char *key, size_t &val_pos) {
    const size_t klen = std::strlen(key);
    int depth = 0;
    bool in_str = false;
    for (size_t i = range_start; i < range_end; ++i) {
        char c = s[i];
        if (in_str) {
            if (c == '\\') {
                if (i + 1u < range_end) ++i;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '{' || c == '[') {
            ++depth;
            continue;
        }
        if (c == '}' || c == ']') {
            if (depth > 0) --depth;
            continue;
        }
        if (c == '"') {
            if (depth == 1) {
                size_t p = i;
                std::string found;
                if (parse_json_string(s, range_end, p, found)) {
                    size_t after = p;
                    skip_ws(s, range_end, after);
                    if (after < range_end && s[after] == ':') {
                        if (found.size() == klen && std::memcmp(found.data(), key, klen) == 0) {
                            val_pos = after + 1u;
                            skip_ws(s, range_end, val_pos);
                            return true;
                        }
                    }
                    i = p - 1u;
                    continue;
                }
            }
            in_str = true;
        }
    }
    return false;
}

static bool extract_obj_string(const char *s, size_t start, size_t end, const char *key, std::string &out) {
    size_t vp = 0u;
    if (!find_object_key(s, start, end, key, vp)) return false;
    return parse_json_string(s, end, vp, out);
}

static bool extract_obj_uint64(const char *s, size_t start, size_t end, const char *key, uint64_t &out) {
    size_t vp = 0u;
    if (!find_object_key(s, start, end, key, vp)) return false;
    return parse_json_uint64(s, end, vp, out);
}

static bool extract_obj_block(const char *s, size_t start, size_t end, const char *key,
                              char open_ch, char close_ch, size_t &blk_start, size_t &blk_end) {
    size_t vp = 0u;
    if (!find_object_key(s, start, end, key, vp)) return false;
    if (vp >= end || s[vp] != open_ch) return false;
    size_t close_pos = find_matching_delim(s, end, vp, open_ch, close_ch);
    if (close_pos >= end) return false;
    blk_start = vp;
    blk_end = close_pos + 1u;
    return true;
}

static std::string short_basename(const std::string &p) {
    size_t sl = p.find_last_of('/');
    std::string b = (sl == std::string::npos) ? p : p.substr(sl + 1u);
    if (b.size() > 22u) b.resize(22u);
    return b;
}

static bool parse_legacy_crash(const char *text, size_t len, Tb376fcE2eIpsSummary *out) {
    std::string body(text, std::min<size_t>(len, 8192u));
    auto find_line_val = [&](const char *prefix) -> std::string {
        size_t pos = body.find(prefix);
        if (pos == std::string::npos) return {};
        pos += std::strlen(prefix);
        while (pos < body.size() && (body[pos] == ' ' || body[pos] == '\t')) ++pos;
        size_t eol = body.find_first_of("\r\n", pos);
        if (eol == std::string::npos) eol = body.size();
        std::string v = body.substr(pos, eol - pos);
        if (v.size() > 64u) v.resize(64u);
        return v;
    };
    std::string proc = find_line_val("Process:");
    std::string etype = find_line_val("Exception Type:");
    if (proc.empty() && etype.empty()) return false;
    size_t sp = proc.find(" [");
    if (sp != std::string::npos) proc.resize(sp);
    copy_str_trunc(out->app_name, sizeof(out->app_name), proc.empty() ? "?" : proc);
    copy_str_trunc(out->exc_type, sizeof(out->exc_type), etype.empty() ? "?" : etype);
    out->valid = true;
    return true;
}

// Portable Darwin BSD routing wire constants (verified against iPhoneOS.sdk <net/route.h> & <net/rtsock.h>)
struct DarwinRtMetricsWire {
    uint32_t rmx_locks;
    uint32_t rmx_mtu;
    uint32_t rmx_hopcount;
    int32_t  rmx_expire;
    uint32_t rmx_recvpipe;
    uint32_t rmx_sendpipe;
    uint32_t rmx_ssthresh;
    uint32_t rmx_rtt;
    uint32_t rmx_rttvar;
    uint32_t rmx_pksent;
    uint32_t rmx_state;
    uint32_t rmx_filler[3];
};

struct DarwinRtMsgHdrWire {
    uint16_t rtm_msglen;
    uint8_t  rtm_version;
    uint8_t  rtm_type;
    uint16_t rtm_index;
    uint16_t _pad0;
    int32_t  rtm_flags;
    int32_t  rtm_addrs;
    int32_t  rtm_pid;
    int32_t  rtm_seq;
    int32_t  rtm_errno;
    int32_t  rtm_use;
    uint32_t rtm_inits;
    DarwinRtMetricsWire rtm_rmx;
};

static_assert(sizeof(DarwinRtMsgHdrWire) == 92u, "Darwin rt_msghdr wire size must be 92 bytes");

static constexpr uint8_t  kDarwinAfInet    = 2u;
static constexpr int32_t  kDarwinRtaDst    = 0x01;
static constexpr int32_t  kDarwinRtaGw     = 0x02;
static constexpr int32_t  kDarwinRtaMask   = 0x04;
static constexpr int32_t  kDarwinRtfUp     = 0x0001;
static constexpr int32_t  kDarwinRtfGw     = 0x0002;
static constexpr int32_t  kDarwinRtfIfScope = 0x1000000;

static size_t darwin_sa_roundup(uint8_t sa_len) {
    return (sa_len > 0u) ? ((static_cast<size_t>(sa_len) + 3u) & ~static_cast<size_t>(3u)) : 4u;
}

} // namespace

extern "C" {

size_t tb376fc_e2e_sanitize_line(const char *in, char *out, size_t out_cap) {
    if (!out || out_cap == 0u) return 0u;
    out[0] = '\0';
    if (!in) return 0u;
    size_t max_len = out_cap - 1u;
    if (max_len > TB376FC_E2E_LOG_MAX_PAYLOAD) {
        max_len = TB376FC_E2E_LOG_MAX_PAYLOAD;
    }
    size_t w = 0u;
    for (size_t i = 0u; in[i] != '\0' && w < max_len; ++i) {
        unsigned char c = static_cast<unsigned char>(in[i]);
        if (c == '\r' || c == '\n' || c == '\t') {
            if (w > 0u && out[w - 1u] != ' ') {
                out[w++] = ' ';
            }
        } else if (c >= 0x20u && c <= 0x7eu) {
            out[w++] = static_cast<char>(c);
        } else {
            out[w++] = '?';
        }
    }
    while (w > 0u && out[w - 1u] == ' ') {
        --w;
    }
    out[w] = '\0';
    return w;
}

int tb376fc_e2e_emit_line(const char *line, bool also_stdout) {
    char buf[TB376FC_E2E_LOG_BUF_BYTES];
    size_t len = tb376fc_e2e_sanitize_line(line, buf, sizeof(buf));
    if (len == 0u) return 0;
    if (also_stdout) {
        std::printf("[e2e] %s\n", buf);
        std::fflush(stdout);
    }
#if defined(__APPLE__)
    // Send NUL-terminated string to kernel sysctl (ENOENT when tb376fc-e2e-probe=0 -> silent no-op).
    if (sysctlbyname(TB376FC_E2E_LOG_SYSCTL, nullptr, nullptr, buf, len + 1u) != 0) {
        return -errno;
    }
#endif
    return 0;
}

int tb376fc_e2e_emitf(bool also_stdout, const char *fmt, ...) {
    char raw[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(raw, sizeof(raw), fmt, ap);
    va_end(ap);
    return tb376fc_e2e_emit_line(raw, also_stdout);
}

bool tb376fc_e2e_should_capture_camera(uint32_t cycle_idx) {
    // 30s cycles: Cycle 0 = T+30s (0 mW), Cycle 1 = T+60s (capture!), then every 20 cycles (10 min).
    if (cycle_idx == 0u) return false;
    return ((cycle_idx - 1u) % 20u) == 0u;
}

bool tb376fc_e2e_parse_ips_summary(const char *text, size_t len, Tb376fcE2eIpsSummary *out) {
    if (!text || len == 0u || !out) return false;
    std::memset(out, 0, sizeof(*out));

    // Locate first JSON object (iOS 17+/27 .ips has line-1 header JSON + body JSON)
    size_t p0 = 0u;
    skip_ws(text, len, p0);
    if (p0 >= len || text[p0] != '{') {
        return parse_legacy_crash(text, len, out);
    }
    size_t end0 = find_matching_delim(text, len, p0, '{', '}');
    if (end0 >= len) {
        return parse_legacy_crash(text, len, out);
    }

    std::string app;
    extract_obj_string(text, p0, end0 + 1u, "app_name", app);
    if (app.empty()) {
        extract_obj_string(text, p0, end0 + 1u, "name", app);
    }

    // Check if there is a second JSON object (body) after the line-1 header
    size_t p1 = end0 + 1u;
    skip_ws(text, len, p1);
    size_t body_s = p0, body_e = end0 + 1u;
    if (p1 < len && text[p1] == '{') {
        size_t end1 = find_matching_delim(text, len, p1, '{', '}');
        if (end1 < len) {
            body_s = p1;
            body_e = end1 + 1u;
        }
    }

    if (app.empty()) {
        extract_obj_string(text, body_s, body_e, "procName", app);
    }

    std::string exc_type, exc_sub, term_ind, term_reason;
    size_t ex_s = 0u, ex_e = 0u;
    if (extract_obj_block(text, body_s, body_e, "exception", '{', '}', ex_s, ex_e)) {
        extract_obj_string(text, ex_s, ex_e, "type", exc_type);
        extract_obj_string(text, ex_s, ex_e, "subtype", exc_sub);
        if (exc_sub.empty()) {
            extract_obj_string(text, ex_s, ex_e, "signal", exc_sub);
        }
    }
    size_t tm_s = 0u, tm_e = 0u;
    if (extract_obj_block(text, body_s, body_e, "termination", '{', '}', tm_s, tm_e)) {
        extract_obj_string(text, tm_s, tm_e, "indicator", term_ind);
        size_t rs_s = 0u, rs_e = 0u;
        if (extract_obj_block(text, tm_s, tm_e, "reasons", '[', ']', rs_s, rs_e)) {
            size_t rp = rs_s + 1u;
            parse_json_string(text, rs_e, rp, term_reason);
        }
    }
    if (exc_type.empty() && !term_ind.empty()) {
        exc_type = term_ind;
    }

    // Extract ASI / ObjC exception message if present ("asi": {"CoreFoundation":["*** Terminating..."]})
    std::string asi;
    size_t asi_s = 0u, asi_e = 0u;
    if (extract_obj_block(text, body_s, body_e, "asi", '{', '}', asi_s, asi_e)) {
        // Grab first string inside any array value of asi
        size_t br = asi_s;
        while (br < asi_e && text[br] != '[') ++br;
        if (br < asi_e) {
            ++br;
            std::string first_msg;
            if (parse_json_string(text, asi_e, br, first_msg)) {
                asi = first_msg;
            }
        }
    }
    if (asi.empty()) {
        if (!term_reason.empty()) {
            asi = term_ind.empty() ? term_reason : (term_ind + ": " + term_reason);
        } else if (!term_ind.empty() && term_ind != exc_type) {
            asi = term_ind;
        }
    }

    // Collect usedImages names for frame resolution
    std::vector<std::string> images;
    size_t ui_s = 0u, ui_e = 0u;
    if (extract_obj_block(text, body_s, body_e, "usedImages", '[', ']', ui_s, ui_e)) {
        size_t cur = ui_s + 1u;
        while (cur < ui_e && images.size() < 512u) {
            skip_ws(text, ui_e, cur);
            if (cur >= ui_e || text[cur] == ']') break;
            if (text[cur] == ',') { ++cur; continue; }
            if (text[cur] != '{') break;
            size_t obj_e = find_matching_delim(text, ui_e, cur, '{', '}');
            if (obj_e >= ui_e) break;
            std::string nm;
            if (!extract_obj_string(text, cur, obj_e + 1u, "name", nm) || nm.empty()) {
                extract_obj_string(text, cur, obj_e + 1u, "path", nm);
            }
            images.push_back(nm.empty() ? "?" : short_basename(nm));
            cur = obj_e + 1u;
        }
    }

    // Helper to extract top N frames from a JSON frames array [ {...}, {...} ]
    auto extract_frames = [&](size_t arr_s, size_t arr_e, size_t max_frames) -> std::string {
        std::string res;
        size_t cur = arr_s + 1u;
        size_t count = 0u;
        while (cur < arr_e && count < max_frames) {
            skip_ws(text, arr_e, cur);
            if (cur >= arr_e || text[cur] == ']') break;
            if (text[cur] == ',') { ++cur; continue; }
            if (text[cur] != '{') break;
            size_t obj_e = find_matching_delim(text, arr_e, cur, '{', '}');
            if (obj_e >= arr_e) break;
            uint64_t img_idx = 0u, img_off = 0u;
            bool has_idx = extract_obj_uint64(text, cur, obj_e + 1u, "imageIndex", img_idx);
            bool has_off = extract_obj_uint64(text, cur, obj_e + 1u, "imageOffset", img_off);
            std::string sym;
            extract_obj_string(text, cur, obj_e + 1u, "symbol", sym);
            if (has_idx) {
                if (!res.empty()) res.push_back(' ');
                std::string iname = (img_idx < images.size()) ? images[static_cast<size_t>(img_idx)] : ("#" + std::to_string(img_idx));
                char fbuf[96];
                if (!sym.empty()) {
                    if (sym.size() > 44u) sym.resize(44u);
                    std::snprintf(fbuf, sizeof(fbuf), "%s:%s", iname.c_str(), sym.c_str());
                } else if (has_off) {
                    std::snprintf(fbuf, sizeof(fbuf), "%s+0x%llx", iname.c_str(), static_cast<unsigned long long>(img_off));
                } else {
                    std::snprintf(fbuf, sizeof(fbuf), "%s", iname.c_str());
                }
                res += fbuf;
                ++count;
            }
            cur = obj_e + 1u;
        }
        return res;
    };

    // Prefer lastExceptionBacktrace if present (direct ObjC throw site!), else faultingThread frames
    std::string frames;
    size_t leb_s = 0u, leb_e = 0u;
    if (extract_obj_block(text, body_s, body_e, "lastExceptionBacktrace", '[', ']', leb_s, leb_e)) {
        frames = extract_frames(leb_s, leb_e, 4u);
    }
    if (frames.empty()) {
        uint64_t fthr = 0u;
        extract_obj_uint64(text, body_s, body_e, "faultingThread", fthr);
        size_t th_s = 0u, th_e = 0u;
        if (extract_obj_block(text, body_s, body_e, "threads", '[', ']', th_s, th_e)) {
            size_t cur = th_s + 1u;
            uint64_t tidx = 0u;
            while (cur < th_e) {
                skip_ws(text, th_e, cur);
                if (cur >= th_e || text[cur] == ']') break;
                if (text[cur] == ',') { ++cur; continue; }
                if (text[cur] != '{') break;
                size_t obj_e = find_matching_delim(text, th_e, cur, '{', '}');
                if (obj_e >= th_e) break;
                if (tidx == fthr) {
                    size_t fr_s = 0u, fr_e = 0u;
                    if (extract_obj_block(text, cur, obj_e + 1u, "frames", '[', ']', fr_s, fr_e)) {
                        frames = extract_frames(fr_s, fr_e, 4u);
                    }
                    break;
                }
                ++tidx;
                cur = obj_e + 1u;
            }
        }
    }

    if (app.empty() && exc_type.empty() && frames.empty()) {
        return false;
    }

    copy_str_trunc(out->app_name, sizeof(out->app_name), app.empty() ? "?" : app);
    copy_str_trunc(out->exc_type, sizeof(out->exc_type), exc_type.empty() ? "?" : exc_type);
    copy_str_trunc(out->exc_subtype, sizeof(out->exc_subtype), exc_sub);
    copy_str_trunc(out->asi_reason, sizeof(out->asi_reason), asi);
    copy_str_trunc(out->top_frames, sizeof(out->top_frames), frames.empty() ? "none" : frames);
    out->valid = true;
    return true;
}

bool tb376fc_e2e_parse_rt_default_gw(const uint8_t *buf,
                                     size_t len,
                                     char *out_gw,
                                     size_t gw_cap,
                                     uint32_t *out_ifindex) {
    if (!buf || len < sizeof(DarwinRtMsgHdrWire) || !out_gw || gw_cap < 16u) {
        return false;
    }
    out_gw[0] = '\0';
    if (out_ifindex) *out_ifindex = 0u;

    // Prefer unscoped default route; keep scoped default as fallback.
    bool found_scoped = false;
    char scoped_gw[32] = {0};
    uint32_t scoped_idx = 0u;

    size_t off = 0u;
    while (off + sizeof(DarwinRtMsgHdrWire) <= len) {
        DarwinRtMsgHdrWire rtm{};
        std::memcpy(&rtm, buf + off, sizeof(rtm));
        if (rtm.rtm_msglen < sizeof(DarwinRtMsgHdrWire) || off + rtm.rtm_msglen > len) {
            break;
        }
        const size_t msg_end = off + rtm.rtm_msglen;
        if ((rtm.rtm_flags & (kDarwinRtfUp | kDarwinRtfGw)) == (kDarwinRtfUp | kDarwinRtfGw) &&
            (rtm.rtm_addrs & (kDarwinRtaDst | kDarwinRtaGw)) == (kDarwinRtaDst | kDarwinRtaGw)) {
            size_t pos = off + sizeof(DarwinRtMsgHdrWire);
            bool dst_zero = false;
            bool mask_zero = ((rtm.rtm_addrs & kDarwinRtaMask) == 0);
            bool has_gw = false;
            uint8_t gw_ip[4] = {0, 0, 0, 0};

            for (int bit = 0; bit < 8 && pos + 2u <= msg_end; ++bit) {
                const int32_t flag = (1 << bit);
                if ((rtm.rtm_addrs & flag) == 0) continue;
                const uint8_t sa_len = buf[pos];
                const uint8_t sa_fam = buf[pos + 1u];
                const size_t step = darwin_sa_roundup(sa_len);
                if (pos + step > msg_end) break;

                if (flag == kDarwinRtaDst) {
                    if (sa_fam == kDarwinAfInet && sa_len >= 8u) {
                        dst_zero = (buf[pos + 4u] == 0u && buf[pos + 5u] == 0u &&
                                    buf[pos + 6u] == 0u && buf[pos + 7u] == 0u);
                    }
                } else if (flag == kDarwinRtaGw) {
                    if (sa_fam == kDarwinAfInet && sa_len >= 8u) {
                        std::memcpy(gw_ip, buf + pos + 4u, 4u);
                        has_gw = (gw_ip[0] != 0u || gw_ip[1] != 0u || gw_ip[2] != 0u || gw_ip[3] != 0u);
                    }
                } else if (flag == kDarwinRtaMask) {
                    // On BSD, a 0.0.0.0 netmask may be encoded as sa_len == 0 or AF_INET with 0.0.0.0
                    if (sa_len == 0u) {
                        mask_zero = true;
                    } else if (sa_len < 8u) {
                        bool all_z = true;
                        for (size_t k = 4u; k < sa_len; ++k) {
                            if (buf[pos + k] != 0u) all_z = false;
                        }
                        mask_zero = all_z;
                    } else {
                        mask_zero = (buf[pos + 4u] == 0u && buf[pos + 5u] == 0u &&
                                     buf[pos + 6u] == 0u && buf[pos + 7u] == 0u);
                    }
                }
                pos += step;
            }

            if (dst_zero && mask_zero && has_gw) {
                char ipbuf[32];
                std::snprintf(ipbuf, sizeof(ipbuf), "%u.%u.%u.%u",
                              gw_ip[0], gw_ip[1], gw_ip[2], gw_ip[3]);
                if ((rtm.rtm_flags & kDarwinRtfIfScope) == 0) {
                    copy_str_trunc(out_gw, gw_cap, ipbuf);
                    if (out_ifindex) *out_ifindex = rtm.rtm_index;
                    return true;
                } else if (!found_scoped) {
                    std::snprintf(scoped_gw, sizeof(scoped_gw), "%s", ipbuf);
                    scoped_idx = rtm.rtm_index;
                    found_scoped = true;
                }
            }
        }
        off = msg_end;
    }

    if (found_scoped) {
        copy_str_trunc(out_gw, gw_cap, scoped_gw);
        if (out_ifindex) *out_ifindex = scoped_idx;
        return true;
    }
    return false;
}

bool tb376fc_e2e_find_first_reg_file_ro(const char *root_dir,
                                        int max_depth,
                                        char *out_path,
                                        size_t out_cap,
                                        int *out_root_ents,
                                        int *out_found_depth) {
    if (out_path && out_cap > 0u) out_path[0] = '\0';
    if (out_root_ents) *out_root_ents = -1;
    if (out_found_depth) *out_found_depth = -1;
    if (!root_dir || root_dir[0] == '\0' || !out_path || out_cap < 2u) {
        return false;
    }
    if (max_depth < 0) max_depth = 0;
    if (max_depth > 4) max_depth = 4;

    struct DirNode {
        std::string path;
        int depth;
    };

    static constexpr size_t kMaxDirsVisited = 48u;
    static constexpr size_t kMaxEntsStatPerDir = 64u;
    static constexpr size_t kMaxSubdirsPerDir = 16u;

    std::vector<DirNode> q;
    q.reserve(kMaxDirsVisited);
    q.push_back(DirNode{std::string(root_dir), 0});
    size_t head = 0u;

    while (head < q.size() && head < kMaxDirsVisited) {
        const std::string curPath = q[head].path;
        const int curDepth = q[head].depth;
        ++head;

        DIR *dp = opendir(curPath.c_str());
        if (!dp) {
            continue;
        }

        int nonDotCount = 0;
        std::vector<std::string> names;
        names.reserve(kMaxEntsStatPerDir);
        struct dirent *de = nullptr;
        while ((de = readdir(dp)) != nullptr) {
            const char *name = de->d_name;
            if (!name || name[0] == '.') {
                continue;
            }
            ++nonDotCount;
            if (names.size() < kMaxEntsStatPerDir) {
                names.emplace_back(name);
            }
        }
        closedir(dp);

        if (curDepth == 0 && out_root_ents) {
            *out_root_ents = nonDotCount;
        }

        // Tiny insertion sort (<= 64 entries) keeps arm64e code size lean (< 160 KiB)
        for (size_t i = 1u; i < names.size(); ++i) {
            std::string key = std::move(names[i]);
            size_t j = i;
            while (j > 0u && names[j - 1u] > key) {
                names[j] = std::move(names[j - 1u]);
                --j;
            }
            names[j] = std::move(key);
        }

        size_t queuedSubs = 0u;
        for (const std::string &name : names) {
            std::string full = curPath;
            if (!full.empty() && full.back() != '/') {
                full.push_back('/');
            }
            full += name;

            struct stat sb{};
            if (lstat(full.c_str(), &sb) != 0) {
                continue;
            }
            if (S_ISREG(sb.st_mode) && sb.st_size > 0) {
                if (full.size() < out_cap) {
                    std::memcpy(out_path, full.data(), full.size() + 1u);
                    if (out_found_depth) *out_found_depth = curDepth;
                    return true;
                }
            } else if (S_ISDIR(sb.st_mode) && curDepth < max_depth && queuedSubs < kMaxSubdirsPerDir) {
                if (q.size() < kMaxDirsVisited) {
                    q.push_back(DirNode{std::move(full), curDepth + 1});
                    ++queuedSubs;
                }
            }
        }
    }

    return false;
}

bool tb376fc_e2e_analyze_y_plane(const uint8_t *y_plane,
                                 size_t width,
                                 size_t height,
                                 size_t stride,
                                 Tb376fcE2eYMetrics *out) {
    if (!out) {
        return false;
    }
    std::memset(out, 0, sizeof(*out));
    if (!y_plane || width == 0u || height == 0u || stride < width) {
        return false;
    }

    const size_t r0 = (height >= 16u) ? (height / 8u) : 0u;
    const size_t r1 = (height >= 16u) ? ((7u * height) / 8u) : height;
    const size_t c0 = (width >= 16u) ? (width / 8u) : 0u;
    const size_t c1 = (width >= 16u) ? ((7u * width) / 8u) : width;
    const size_t rStep = (height >= 64u) ? 8u : 1u;
    const size_t cStep = (width >= 64u) ? 8u : 1u;

    uint64_t sum = 0u;
    uint64_t adjSum = 0u;
    uint32_t cnt = 0u;
    uint32_t adjCnt = 0u;
    uint32_t mn = 255u;
    uint32_t mx = 0u;
    uint32_t oor = 0u;
    uint32_t h = 2166136261u;
    for (size_t r = r0; r < r1; r += rStep) {
        const uint8_t *row = y_plane + r * stride;
        for (size_t c = c0; c < c1; c += cStep) {
            const uint32_t v = row[c];
            sum += v;
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            if (v < 16u || v > 235u) ++oor;
            h = (h ^ v) * 16777619u;
            if (c + 1u < width) {
                const uint32_t vn = row[c + 1u];
                adjSum += (v >= vn) ? (v - vn) : (vn - v);
                ++adjCnt;
            }
            ++cnt;
        }
    }
    if (cnt == 0u) {
        return false;
    }
    out->mean = static_cast<uint32_t>(sum / cnt);
    out->min_val = mn;
    out->max_val = mx;
    out->adj_diff = (adjCnt > 0u) ? static_cast<uint32_t>(adjSum / adjCnt) : 0u;
    out->oor_count = oor;
    out->hash32 = h;
    return true;
}

bool tb376fc_e2e_sample_y_plane(const uint8_t *y_plane,
                                size_t width,
                                size_t height,
                                size_t stride,
                                uint32_t *out_mean,
                                uint32_t *out_min,
                                uint32_t *out_max) {
    if (out_mean) *out_mean = 0u;
    if (out_min) *out_min = 0u;
    if (out_max) *out_max = 0u;
    Tb376fcE2eYMetrics m{};
    if (!tb376fc_e2e_analyze_y_plane(y_plane, width, height, stride, &m)) {
        return false;
    }
    if (out_mean) *out_mean = m.mean;
    if (out_min) *out_min = m.min_val;
    if (out_max) *out_max = m.max_val;
    return true;
}

} // extern "C"
