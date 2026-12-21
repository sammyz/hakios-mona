/* QMI VOICE v02: speech_events (REGISTER 0x03, TLV 0x15) defaults to off.
 * Observe it on a separate QRTR client of the server CommCenter actually uses.
 * Called under bb_lock except for replay, after the other CPUs are stopped. */
#include <stdarg.h>
#define VOICE_CODEC_PORT 0x4206u
#define VOICE_CODEC_REG_BYTES 15u
static bool voice_codec_enabled;
static struct {
    enum { idle, pending, subscribed, refused, timed_out } state;
    uint32_t node, port, sent_ms, attempts, indications;
    uint16_t txn;
    bool release;
} codec_client;

/* The original console window often contains only the second call. Keep just
 * timing, call state and audio metadata; a modem call ID can be reused on hangup. */
static struct { uint32_t ms; char text[100]; } codec_history[64];
static uint32_t codec_history_count;
static void codec_record(bool merge, const char *fmt, ...) __printflike(2, 3);
static void codec_record(bool merge, const char *fmt, ...)
{
    char text[sizeof(codec_history[0].text)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    uint32_t n = codec_history_count, capacity = sizeof(codec_history) / sizeof(codec_history[0]);
    if (merge && n && strcmp(text, codec_history[(n - 1) % capacity].text) == 0) return;
    auto &event = codec_history[n % capacity];
    event.ms = bb_now_ms();
    memcpy(event.text, text, strlen(text) + 1);
    __atomic_store_n(&codec_history_count, n + 1, __ATOMIC_RELEASE);
}

/* DEL_CLIENT is sent only for our own port, before using it with a new server.
 * After a physical transport reset the old client is already gone. Keep the txn
 * sequence across both cases so a late response cannot acknowledge a new request. */
static void codec_forget(bool link_live)
{
    if (codec_client.state != codec_client.idle) codec_record(false, "observer endpoint closed");
    codec_client.release = link_live && (codec_client.release || codec_client.state != codec_client.idle);
    codec_client.state = codec_client.idle;
    codec_client.node = codec_client.port = codec_client.attempts = 0;
}

static void codec_host_server(uint32_t node, uint32_t port)
{
    if (!voice_codec_enabled || (node == codec_client.node && port == codec_client.port)) return;
    codec_forget(true);
    codec_client.node = node;
    codec_client.port = port;
}

static unsigned codec_poll(bool active, uint8_t *packet, uint32_t *node, uint32_t *port, bool *release)
{
    *release = false;
    if (!voice_codec_enabled) return 0;
    if (!active && codec_client.state != codec_client.idle) codec_forget(true);
    *release = codec_client.release;
    codec_client.release = false;
    if (!active || !codec_client.port) return 0;
    uint32_t now = bb_now_ms();
    if (codec_client.state == codec_client.pending) {
        if (now - codec_client.sent_ms < 5000) return 0;
        if (codec_client.attempts >= 2) {
            codec_client.state = codec_client.timed_out;
            codec_record(false, "register timeout txn=%u", codec_client.txn);
            return 0;
        }
    } else if (codec_client.state != codec_client.idle) return 0;

    /* Disable all-call-status on this client; those indications are already
     * observed on their real destination ports. Enable speech codec events. */
    const uint8_t reg[VOICE_CODEC_REG_BYTES] = { 0,0,0, 3,0, 8,0, 0x13,1,0,0, 0x15,1,0,1 };
    memcpy(packet, reg, sizeof(reg));
    if (!++codec_client.txn) ++codec_client.txn;
    cbd_wr16(packet + 1, codec_client.txn);
    codec_client.state = codec_client.pending;
    codec_client.sent_ms = now;
    codec_client.attempts++;
    *node = codec_client.node;
    *port = codec_client.port;
    codec_record(false, "register attempt=%u txn=%u", codec_client.attempts, codec_client.txn);
    return sizeof(reg);
}

static void codec_speech(const uint8_t *p, uint32_t n, bool observer)
{
    int id = voice_scalar(p, n, 0x13, 1), network = voice_scalar(p, n, 0x10, 4);
    int codec = voice_scalar(p, n, 0x11, 4), hz = voice_scalar(p, n, 0x12, 4);
    if (voice_codec_enabled) {
        if (observer) codec_client.indications++;
        codec_record(false, "speech via=%s id=%d network=%d codec=%d encoder-Hz=%d",
            observer ? "observer" : "host", id, network, codec, hz);
    }
    if (!observer) VOICE_LOG("speech-codec call-id %d network %d codec %d encoder-Hz %d (-1 absent)\n", id, network, codec, hz);
}

static void codec_receive(uint32_t node, uint32_t port, const uint8_t *p, uint32_t n)
{
    if (!voice_codec_enabled || codec_client.state == codec_client.idle || node != codec_client.node ||
        port != codec_client.port || !cbd_sdu_ok(p, n)) return;
    uint16_t msg = cbd_rd16(p + 3);
    if (p[0] == 4 && msg == 0x53) {
        codec_speech(p, n, true);
        return;
    }
    if (p[0] != 2 || msg != 3 || cbd_rd16(p + 1) != codec_client.txn ||
        (codec_client.state != codec_client.pending && codec_client.state != codec_client.timed_out)) return;
    uint32_t len = 0;
    const uint8_t *r = cbd_find(p, n, 2, &len);
    if (!r || len != 4) return;
    uint16_t result = cbd_rd16(r), error = cbd_rd16(r + 2);
    codec_client.state = result == 0 && error == 0 ? codec_client.subscribed : codec_client.refused;
    codec_record(false, "register reply txn=%u result=%u error=%u", codec_client.txn, result, error);
}

static void codec_call_status(const uint8_t *p, uint32_t n, const uint8_t *call)
{
    if (!voice_codec_enabled) return;
    int txrx = -1;
    uint32_t len = 0;
    /* Optional 0x1b: count, then {call ID, u64 audio attributes}; bits 0/1 = TX/RX. */
    const uint8_t *a = cbd_find(p, n, 0x1b, &len);
    if (a && len && len == 1u + 9u * a[0]) {
        for (unsigned i = 1; i < len; i += 9) {
            if (a[i] == call[0]) { txrx = a[i + 1] & 3; break; }
        }
    }
    codec_record(true, "call id=%u state=%u type=%u dir=%u RAT=%u txrx=%d",
        call[0], call[1], call[2], call[3], call[4], txrx);
}

extern "C" void loader_log_putc(char c);
extern "C" void umi_voice_codec_replay(void)
{
    if (!voice_codec_enabled) return;
    static const char *const states[] = { "idle", "pending", "subscribed", "refused", "timed-out" };
    uint32_t n = __atomic_load_n(&codec_history_count, __ATOMIC_ACQUIRE);
    const uint32_t capacity = sizeof(codec_history) / sizeof(codec_history[0]);
    char line[160];
    snprintf(line, sizeof(line), "voice-codec: observer=%s indications=%u events=%u (-1 = not reported)\n",
        states[codec_client.state], codec_client.indications, n);
    for (const char *s = line; *s; s++) loader_log_putc(*s);
    for (uint32_t left = n < capacity ? n : capacity; left; left--) {
        const auto &e = codec_history[(n - left) % capacity];
        snprintf(line, sizeof(line), "voice-codec: t=%u %s\n", e.ms, e.text);
        for (const char *s = line; *s; s++) loader_log_putc(*s);
    }
}
