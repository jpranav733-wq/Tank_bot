#pragma once
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// Fixed frame: PING plus eight lowercase hex digits. Discard overlong lines.
class PingParser {
    char line[14]{};
    size_t used = 0;
    bool overflow = false;
public:
    bool feed(char c, char (&nonce)[9]) {
        if (c != '\n') {
            if (used < 13) line[used++] = c;
            else overflow = true;
            return false;
        }
        bool valid = !overflow && used == 13 && memcmp(line, "PING ", 5) == 0;
        for (size_t i = 5; valid && i < 13; ++i)
            valid = (line[i] >= '0' && line[i] <= '9') || (line[i] >= 'a' && line[i] <= 'f');
        if (valid) {
            memcpy(nonce, line + 5, 8);
            nonce[8] = '\0';
        }
        used = 0;
        overflow = false;
        return valid;
    }
};

enum class FrameKind {
    NONE,
    PING,
    CMD,
    STOP,
};

struct RoverFrame {
    FrameKind kind = FrameKind::NONE;
    char nonce[9]{};
    long seq = 0;
    int left_cmd = 0;
    int right_cmd = 0;
    bool conveyor = false;
    bool elevator = false;
    int actuator_cmd = 0;
    bool has_actuator = false;
};

// Bounded line parser supporting legacy PING, CMD, and STOP frames.
class CommandParser {
    char line[80]{};
    size_t used = 0;
    bool overflow = false;

    static bool parse_int(const char* token, long min_val, long max_val, long& out) {
        if (!token || *token == '\0') return false;
        char* end = nullptr;
        long v = strtol(token, &end, 10);
        if (*end != '\0' || v < min_val || v > max_val) return false;
        out = v;
        return true;
    }

public:
    bool feed(char c, RoverFrame& out) {
        if (c == '\r') return false;
        if (c != '\n') {
            if (used < sizeof(line) - 1) line[used++] = c;
            else overflow = true;
            return false;
        }
        line[used] = '\0';
        bool ok = false;
        if (!overflow && used > 0) {
            if (used == 13 && memcmp(line, "PING ", 5) == 0) {
                bool hex = true;
                for (size_t i = 5; i < 13; ++i) {
                    hex &= (line[i] >= '0' && line[i] <= '9') || (line[i] >= 'a' && line[i] <= 'f');
                }
                if (hex) {
                    out = RoverFrame{};
                    out.kind = FrameKind::PING;
                    memcpy(out.nonce, line + 5, 8);
                    out.nonce[8] = '\0';
                    ok = true;
                }
            } else if (memcmp(line, "STOP ", 5) == 0) {
                long seq = 0;
                if (parse_int(line + 5, 0, 2147483647L, seq)) {
                    out = RoverFrame{};
                    out.kind = FrameKind::STOP;
                    out.seq = seq;
                    ok = true;
                }
            } else if (memcmp(line, "CMD ", 4) == 0) {
                char buf[80];
                memcpy(buf, line + 4, used - 3);
                char* save = nullptr;
                char* t0 = strtok_r(buf, " ", &save);
                char* t1 = strtok_r(nullptr, " ", &save);
                char* t2 = strtok_r(nullptr, " ", &save);
                char* t3 = strtok_r(nullptr, " ", &save);
                char* t4 = strtok_r(nullptr, " ", &save);
                char* t5 = strtok_r(nullptr, " ", &save);
                char* extra = strtok_r(nullptr, " ", &save);
                long seq = 0, lc = 0, rc = 0, conv = 0, elev = 0, act = 0;
                if (!extra && parse_int(t0, 0, 2147483647L, seq) &&
                    parse_int(t1, -1000, 1000, lc) &&
                    parse_int(t2, -1000, 1000, rc) &&
                    parse_int(t3, 0, 1, conv) &&
                    parse_int(t4, 0, 1, elev) &&
                    (!t5 || parse_int(t5, -1000, 1000, act))) {
                    out = RoverFrame{};
                    out.kind = FrameKind::CMD;
                    out.seq = seq;
                    out.left_cmd = static_cast<int>(lc);
                    out.right_cmd = static_cast<int>(rc);
                    out.conveyor = (conv == 1);
                    out.elevator = (elev == 1);
                    out.actuator_cmd = t5 ? static_cast<int>(act) : 0;
                    out.has_actuator = (t5 != nullptr);
                    ok = true;
                }
            }
        }
        used = 0;
        overflow = false;
        return ok;
    }
};

// ============================================================================
// Caterpillar_robot ESP32-S3 Serial Protocol Parser
// Supports:
//   M,<s1>,<s2>,<s3>,<s4>        (4 drive percentages -100..100)
//   M,<seq>,<s1>,<s2>,<s3>,<s4>  (sequenced drive percentages)
//   A,<conv_pct>,<elev_pct>[,<act_pct>] (continuous aux & linear actuator -100..100)
//   H                            (heartbeat)
//   S                            (stop all motors)
//   E                            (software emergency-stop latch)
//   R                            (clear emergency-stop latch)
//   C                            (conveyor 10s pulse)
//   Z / X                        (elevator forward / reverse 2s pulse)
//   PING <8-hex>                 (nonce probe compatibility)
// ============================================================================

enum class CatKind {
    NONE,
    DRIVE,
    AUX,
    HEARTBEAT,
    STOP,
    ESTOP,
    RESET_ESTOP,
    CONVEYOR_PULSE,
    ELEVATOR_FWD_PULSE,
    ELEVATOR_REV_PULSE,
    PING,
    ERROR,
};

struct CatFrame {
    CatKind kind = CatKind::NONE;
    long seq = -1;
    int speeds[4]{0, 0, 0, 0};
    int conveyor_pct = 0;
    int elevator_pct = 0;
    int actuator_pct = 0;
    bool has_actuator = false;
    char nonce[9]{};
    const char* err_code = nullptr;
};

class CaterpillarParser {
    char line[96]{};
    size_t used = 0;
    bool overflow = false;

    static bool parse_long(const char* s, long& out) {
        if (!s || *s == '\0') return false;
        char* end = nullptr;
        long v = strtol(s, &end, 10);
        if (end == s || *end != '\0') return false;
        out = v;
        return true;
    }

    static int clamp_pct(long v) {
        if (v < -100) return -100;
        if (v > 100) return 100;
        return static_cast<int>(v);
    }

    bool decode_line(char* s, CatFrame& out) const {
        while (*s == ' ' || *s == '\t') ++s;
        if (*s == '\0') return false;
        out = CatFrame{};

        if (strstr(s, ",,") || s[strlen(s) - 1] == ',') {
            out.kind = CatKind::ERROR;
            out.err_code = "EMPTY_FIELD";
            return true;
        }
        if (strlen(s) == 13 && memcmp(s, "PING ", 5) == 0) {
            for (size_t i = 5; i < 13; ++i) {
                char ch = s[i];
                if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'))) {
                    out.kind = CatKind::ERROR;
                    out.err_code = "UNKNOWN_COMMAND";
                    return true;
                }
            }
            out.kind = CatKind::PING;
            memcpy(out.nonce, s + 5, 8);
            out.nonce[8] = '\0';
            return true;
        }

        if (s[0] == 'M' && s[1] == ',') {
            char buf[96];
            strncpy(buf, s, sizeof(buf) - 1);
            buf[sizeof(buf) - 1] = '\0';
            char* tok[7]{};
            size_t count = 0;
            char* save = nullptr;
            for (char* p = strtok_r(buf, ",", &save); p && count < 7; p = strtok_r(nullptr, ",", &save)) {
                tok[count++] = p;
            }
            if (count != 5 && count != 6) {
                out.kind = CatKind::ERROR;
                out.err_code = "M_FORMAT";
                return true;
            }
            size_t first = 1;
            if (count == 6) {
                long seq = -1;
                if (!parse_long(tok[1], seq) || seq < 0 || seq > 2147483647L) {
                    out.kind = CatKind::ERROR;
                    out.err_code = "SEQ";
                    return true;
                }
                out.seq = seq;
                first = 2;
            }
            for (size_t i = 0; i < 4; ++i) {
                long v = 0;
                if (!parse_long(tok[first + i], v) || v < -100 || v > 100) {
                    out.kind = CatKind::ERROR;
                    out.err_code = "M_VALUE";
                    return true;
                }
                out.speeds[i] = clamp_pct(v);
            }
            out.kind = CatKind::DRIVE;
            return true;
        }

        if (s[0] == 'A' && s[1] == ',') {
            char buf[96];
            strncpy(buf, s, sizeof(buf) - 1);
            buf[sizeof(buf) - 1] = '\0';
            char* tok[5]{};
            size_t count = 0;
            char* save = nullptr;
            for (char* p = strtok_r(buf, ",", &save); p && count < 5; p = strtok_r(nullptr, ",", &save)) {
                tok[count++] = p;
            }
            long conv = 0, elev = 0, act = 0;
            if ((count != 3 && count != 4) || !parse_long(tok[1], conv) || !parse_long(tok[2], elev) ||
                (count == 4 && !parse_long(tok[3], act))) {
                out.kind = CatKind::ERROR;
                out.err_code = "A_FORMAT";
                return true;
            }
            if (conv < -100 || conv > 100 || elev < -100 || elev > 100 || act < -100 || act > 100) {
                out.kind = CatKind::ERROR;
                out.err_code = "A_VALUE";
                return true;
            }
            out.kind = CatKind::AUX;
            out.conveyor_pct = clamp_pct(conv);
            out.elevator_pct = clamp_pct(elev);
            if (count == 4) {
                out.actuator_pct = clamp_pct(act);
                out.has_actuator = true;
            }
            return true;
        }

        if (strcmp(s, "H") == 0) { out.kind = CatKind::HEARTBEAT; return true; }
        if (strcmp(s, "S") == 0) { out.kind = CatKind::STOP; return true; }
        if (strcmp(s, "E") == 0) { out.kind = CatKind::ESTOP; return true; }
        if (strcmp(s, "R") == 0) { out.kind = CatKind::RESET_ESTOP; return true; }
        if (strcmp(s, "C") == 0) { out.kind = CatKind::CONVEYOR_PULSE; return true; }
        if (strcmp(s, "Z") == 0) { out.kind = CatKind::ELEVATOR_FWD_PULSE; return true; }
        if (strcmp(s, "X") == 0) { out.kind = CatKind::ELEVATOR_REV_PULSE; return true; }

        out.kind = CatKind::ERROR;
        out.err_code = "UNKNOWN_COMMAND";
        return true;
    }

public:
    bool feed(char c, CatFrame& out) {
        if (c == '\0') overflow = true;
        if (c != '\n') {
            if (used < sizeof(line) - 1) line[used++] = c;
            else overflow = true;
            return false;
        }
        bool produced = false;
        if (overflow) {
            out = CatFrame{};
            out.kind = CatKind::ERROR;
            out.err_code = "RX_OVERFLOW";
            produced = true;
        } else {
            if (used && line[used - 1] == '\r') --used;
            line[used] = '\0';
            produced = decode_line(line, out);
        }
        used = 0;
        overflow = false;
        return produced;
    }
};
